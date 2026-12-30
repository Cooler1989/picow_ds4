#!/usr/bin/env bash
# Save the Pico's whole flash (firmware + Bluetooth pairing) through the debug
# probe. It only reads. Usage: scripts/backup-flash.sh [file.bin]
#
# The Pico is halted for a few seconds and rebooted afterwards. While halted
# the PWM keeps repeating the last pulse, so do this with the ESC off.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$(realpath -m "${1:-$ROOT/backups/picow-$(date +%Y%m%d-%H%M%S).bin}")"
[[ ! -e "$OUT" ]] || { echo "error: $OUT already exists" >&2; exit 1; }
mkdir -p "$(dirname "$OUT")"

"$ROOT/openocd.sh" -c "init; halt; dump_image {$OUT} 0x10000000 0x200000; reset run; exit"

size="$(stat -c %s "$OUT")"
[[ "$size" == 2097152 ]] || { echo "error: got $size bytes instead of 2097152" >&2; exit 1; }
if tail -c 8192 "$OUT" | grep -qa BTstack; then
	echo "== OK, includes Bluetooth pairing storage: $OUT"
else
	echo "warning: no Bluetooth pairing storage found in $OUT" >&2
	exit 1
fi
echo "== restore with: ./openocd.sh -c 'program {$OUT} 0x10000000 verify reset exit'"
