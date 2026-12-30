#!/usr/bin/env python3
"""Make the files for updating the car over the air. The build runs this.

  ota_image.py seal --address ADDR FIRMWARE.elf OUT.slot.bin
        fill in the header of a firmware built for a slot (in the .elf too)
  ota_image.py pack OUT.ota A.slot.bin B.slot.bin
        make an update file of the same firmware built for both slots
  ota_image.py info FILE
        show and check what is in a .slot.bin or .ota file

See ota/image.h and ota/writer.h for the formats.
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
FILE_MAGIC = b"DS4OTA1\0"
FILE_HEADER = struct.Struct("<8s16sI4I")
SLOT_OFFSETS = (0x00A000, 0x104000)  # ota/layout.h
SLOT_SIZE = 0x0FA000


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


def pack(args):
    images = [args.slot_a.read_bytes(), args.slot_b.read_bytes()]
    infos = [parse_image(image) for image in images]
    for info, offset, image in zip(infos, SLOT_OFFSETS, images):
        if not info["ok"] or info["offset"] != offset or len(image) > SLOT_SIZE:
            raise Error("damaged image, or not for this slot")
    if infos[0]["version"] != infos[1]["version"]:
        raise Error("the images are different versions")

    body = b""
    places = []
    for image in images:
        places += [HEADER_SIZE + len(body), len(image)]
        body += image + b"\xff" * (-len(image) % HEADER_SIZE)
    head = FILE_HEADER.pack(FILE_MAGIC, BOARD, HEADER_SIZE + len(body), *places)
    head += struct.pack("<I", zlib.crc32(head))
    args.out.write_bytes(head.ljust(HEADER_SIZE, b"\xff") + body)


def parse_file(data):
    """The two images in an update file."""
    if data[:len(FILE_MAGIC)] != FILE_MAGIC or len(data) < HEADER_SIZE:
        raise Error("not an update file")
    if zlib.crc32(data[:FILE_HEADER.size]) != struct.unpack_from("<I", data, FILE_HEADER.size)[0]:
        raise Error("damaged header")
    _, _, size, *places = FILE_HEADER.unpack_from(data)
    if size != len(data):
        raise Error(f"incomplete: {len(data)} of {size} bytes")
    return [parse_image(data[start:start + length])
            for start, length in zip(places[::2], places[1::2])]


def info(args):
    data = args.file.read_bytes()
    images = parse_file(data) if data.startswith(FILE_MAGIC) else [parse_image(data)]
    for image in images:
        show_image(image)
    if not all(image["ok"] for image in images):
        raise Error("damaged")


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

    sub = commands.add_parser("pack")
    sub.add_argument("out", type=Path)
    sub.add_argument("slot_a", type=Path)
    sub.add_argument("slot_b", type=Path)
    sub.set_defaults(run=pack)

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
