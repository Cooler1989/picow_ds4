#!/usr/bin/env bash
# Flash the Pico W through an EGS probe, keeping the Bluetooth pairing safe.
#
#   scripts/egs-flash.sh --backup-only <probe address>
#   scripts/egs-flash.sh <probe address> [file.elf]    (default: the test firmware)
#
# Lift the wheels, and do not drive: this stops the processor, also for the backup.
#
# Before writing anything it checks that nobody uses the probe, that an RP2040
# is connected to it, and that the image stays clear of the pairing. It saves
# the whole flash to backups/ and compares the pairing afterwards.
#
# The file contains the bootloader too (docs/ota-update.md): the car then starts
# this firmware, whatever was installed over Wi-Fi before.
#
# Environment: EGS = the egs command (default: from PATH or ~/projects).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
EGS="${EGS:-$(command -v egs || echo "$HOME/projects/embedded_gdb_server/host/target/release/egs")}"
PAIRING=0x101FE000

die() { echo "error: $*" >&2; exit 1; }

backup_only=0
if [[ "${1:-}" == --backup-only ]]; then
	backup_only=1
	shift
fi
[[ $# -ge 1 && $# -le 2 ]] || { sed -n '2,17s/^# \{0,1\}//p' "$0"; exit 2; }
PROBE="$1"
ELF="${2:-$ROOT/build-test/src/picow_ds4.elf}"
[[ -x "$EGS" ]] || die "egs not found, set EGS=/path/to/egs"

target() { "$EGS" "$@" --probe "$PROBE" --chip RP2040; }

# dump <address> <length> <file>: target memory as a binary file. Only reads.
dump() {
	target read "$1" "$2" --width 32 | python3 -c '
import re, sys
start, length = int(sys.argv[1], 0), int(sys.argv[2], 0)
data = bytearray()
for line in sys.stdin:
    m = re.match(r"([0-9a-f]{8}): ((?:[0-9a-f]{8} ?)+)", line)
    if m:
        if int(m[1], 16) != start + len(data):
            sys.exit("gap in the dump at " + m[1])
        for word in m[2].split():
            data += int(word, 16).to_bytes(4, "little")
if len(data) != length:
    sys.exit(f"got {len(data)} of {length} bytes")
open(sys.argv[3], "xb").write(data)
' "$1" "$2" "$3"
}

if [[ "$backup_only" == 0 ]]; then
	[[ -f "$ELF" ]] || die "$ELF not found (build it: scripts/build-test.sh)"
	end=$((16#$(arm-none-eabi-nm "$ELF" | sed -n 's/ . __flash_binary_end$//p')))
	arm-none-eabi-objdump -h "$ELF" | grep -qE ' (\.ota_bootloader|\.boot2) ' ||
		die "$ELF has no bootloader, take picow_ds4.elf"
	((end > 0x10000000 && end <= PAIRING)) || die "$ELF would overwrite the Bluetooth pairing"
fi

state="$("$EGS" list --net "$PROBE/32")"
grep -qF "$PROBE" <<<"$state" || die "no probe answers at $PROBE"
grep -F "$PROBE" <<<"$state" | grep -q 'in use' && die "somebody is using the probe at $PROBE"

# SYSINFO CHIP_ID, without the revision
echo "== checking what is connected to $PROBE"
id="$(target read 0x40000000 4 --width 32 | sed -n 's/^40000000: \([0-9a-f]*\).*/\1/p')" || true
[[ "$id" =~ ^.0002927$ ]] || die "no RP2040 there (chip ID '${id:-none}'), nothing was changed"

# The first 256 bytes of an RP2040's flash end with their own checksum. While the
# chip is stopped in its boot ROM the flash reads as something else entirely, and
# the backup would be worthless. `egs info` causes that: it resets an RP2040 into
# its rescue state.
boot2_ok() {
	python3 -c '
import sys
data = open(sys.argv[1], "rb").read(256)
crc = 0xFFFFFFFF
for byte in data[:252]:
    crc ^= byte << 24
    for _ in range(8):
        crc = (crc << 1 ^ (0x04C11DB7 if crc >> 31 else 0)) & 0xFFFFFFFF
sys.exit(len(data) != 256 or crc != int.from_bytes(data[252:], "little"))
' "$1"
}
head256="$(mktemp -u)"
dump 0x10000000 256 "$head256"
if ! boot2_ok "$head256"; then
	rm -f "$head256"
	die "the flash cannot be read, nothing was changed. If the car's program is stopped,
       restart it: egs reset --chip RP2040 --probe $PROBE"
fi
rm -f "$head256"

mkdir -p "$ROOT/backups"
backup="$ROOT/backups/picow-$(date +%Y%m%d-%H%M%S).bin"
echo "== saving the whole flash, this takes a while"
dump 0x10000000 0x200000 "$backup"
if ! tail -c 8192 "$backup" | grep -qa BTstack; then
	echo "warning: no Bluetooth pairing found in the flash" >&2
fi
echo "== saved: $backup"
[[ "$backup_only" == 0 ]] || exit 0

echo "== flashing $ELF"
target flash "$ELF" --verify

after="$(mktemp -u)"
trap 'rm -f "$after"' EXIT
dump "$PAIRING" 8192 "$after"
if cmp -s "$after" <(tail -c 8192 "$backup"); then
	echo "== the Bluetooth pairing is unchanged"
else
	echo "warning: the pairing storage differs from the backup. That is normal if the" >&2
	echo "controller has just paired again; if it no longer connects, see docs/drive-test.md" >&2
fi

# The probe serves many projects, its UART can have been left at another rate
"$EGS" cmd uart-baud 115200 --probe "$PROBE"
echo "== OK. Next: tools/drive_test.py log --egs $PROBE"
