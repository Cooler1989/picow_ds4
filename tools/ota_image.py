#!/usr/bin/env python3
"""Make the files for updating the car over the air. The build runs this.

  ota_image.py seal --address ADDR FIRMWARE.elf OUT.slot.bin
        fill in the header of a firmware built for a slot (in the .elf too)
  ota_image.py info FILE
        show what is in a file

See ota/image.h for the format.
"""

import argparse
import struct
import subprocess
import sys
import zlib
from pathlib import Path

FLASH = 0x10000000
HEADER_SIZE = 256
IMAGE_MAGIC = 0x49345344
IMAGE_FORMAT = 1
BOARD = b"picow_ds4"
IMAGE_HEADER = struct.Struct("<5I16s32s")


class Error(Exception):
    pass


def git_version():
    """Date and hash of the commit, e.g. '2026-12-30 d30b22d-dirty'."""
    here = Path(__file__).resolve().parent

    def git(*args):
        return subprocess.run(["git", "-C", here, *args], check=True,
                              capture_output=True, text=True).stdout.strip()
    try:
        version = git("log", "-1", "--format=%cs %h", "--abbrev=7")
        if git("status", "--porcelain", "--untracked-files=no"):
            version += "-dirty"
        return version
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def flash_segments(elf):
    """(flash address, file offset, size) of what an ELF file puts in flash."""
    if elf[:6] != b"\x7fELF\x01\x01":
        raise Error("not a 32 bit little endian ELF file")
    phoff, = struct.unpack_from("<I", elf, 28)
    phentsize, phnum = struct.unpack_from("<HH", elf, 42)
    segments = []
    for i in range(phnum):
        kind, offset, _, paddr, filesz = struct.unpack_from("<5I", elf, phoff + i * phentsize)
        if kind == 1 and filesz and FLASH <= paddr < FLASH + 0x1000000:
            segments.append((paddr, offset, filesz))
    return sorted(segments)


def image_header(address, program, version):
    head = IMAGE_HEADER.pack(IMAGE_MAGIC, IMAGE_FORMAT, address - FLASH, len(program),
                             zlib.crc32(program), BOARD, version.encode()[:31])
    head += struct.pack("<I", zlib.crc32(head))
    return head.ljust(HEADER_SIZE, b"\xff")


def seal(args):
    elf = bytearray(args.elf.read_bytes())
    image = b""
    header_at = None
    for start, offset, size in flash_segments(elf):
        if start + size <= args.address:
            continue  # the bootloader
        # A gap would be flashed as something else than what the CRC is for
        if start != args.address + len(image):
            raise Error(f"unexpected gap before {start:#x}")
        if header_at is None:
            header_at = offset
        image += elf[offset:offset + size]
    if header_at is None or image[:HEADER_SIZE].strip(b"\xff") and \
            image[:4] != struct.pack("<I", IMAGE_MAGIC):
        raise Error("no place for the header")

    program = image[HEADER_SIZE:]
    header = image_header(args.address, program, args.version or git_version())
    elf[header_at:header_at + HEADER_SIZE] = header
    args.elf.write_bytes(elf)
    args.out.write_bytes(header + program)


def parse_image(data):
    if len(data) < HEADER_SIZE:
        raise Error("too short")
    magic, fmt, offset, size, crc, board, version = IMAGE_HEADER.unpack_from(data)
    if magic != IMAGE_MAGIC or fmt != IMAGE_FORMAT:
        raise Error("not a firmware image")
    if zlib.crc32(data[:IMAGE_HEADER.size]) != struct.unpack_from("<I", data, IMAGE_HEADER.size)[0]:
        raise Error("damaged header")
    program = data[HEADER_SIZE:HEADER_SIZE + size]
    return {"offset": offset, "size": size, "board": board.rstrip(b"\0").decode(),
            "version": version.rstrip(b"\0").decode(),
            "ok": len(program) == size and zlib.crc32(program) == crc}


def show_image(image):
    print(f"for flash offset {image['offset']:#08x}: {image['board']}, {image['version']}, "
          f"{image['size']} bytes, {'ok' if image['ok'] else 'DAMAGED'}")


def info(args):
    show_image(parse_image(args.file.read_bytes()))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(required=True)

    sub = commands.add_parser("seal")
    sub.add_argument("--address", type=lambda x: int(x, 0), required=True)
    sub.add_argument("--version", help="default: from git")
    sub.add_argument("elf", type=Path)
    sub.add_argument("out", type=Path)
    sub.set_defaults(run=seal)

    sub = commands.add_parser("info")
    sub.add_argument("file", type=Path)
    sub.set_defaults(run=info)

    args = parser.parse_args()
    try:
        args.run(args)
    except (Error, OSError) as error:
        sys.exit(f"error: {error}")


if __name__ == "__main__":
    main()
