#!/usr/bin/env bash
# Clean, from-scratch build check (also what CI runs).
#
# Builds each type in BUILD_TYPES, plus the bench test firmware, in a fresh
# temporary directory with -Wall -Wextra -Werror on the project's own sources,
# then checks the outputs exist and the image fits in flash.
#
# Environment:
#   PICO_SDK_PATH  see scripts/build.sh
#   BUILD_TYPES    default: "Debug RelWithDebInfo"
#   KEEP=1         keep the temporary build directories
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_TYPES="${BUILD_TYPES:-Debug RelWithDebInfo}"
# Pico W: 2 MiB QSPI flash, the last 8 KiB hold the Bluetooth pairing
FLASH_BYTES=$((2 * 1024 * 1024 - 8192))

TMP="$(mktemp -d -t picow_ds4-check.XXXXXX)"
if [[ "${KEEP:-0}" != 1 ]]; then
	trap 'rm -rf "$TMP"' EXIT
fi

fail=0
for name in $BUILD_TYPES drive-test; do
	type="$name"
	args=(-DPICOW_DS4_WERROR=ON)
	if [[ "$name" == drive-test ]]; then
		type=RelWithDebInfo
		args+=(-DPICOW_DS4_TEST=ON)
	fi
	dir="$TMP/$name"
	log="$TMP/$name.log"
	echo "==== $name"
	if ! BUILD_DIR="$dir" BUILD_TYPE="$type" "$ROOT/scripts/build.sh" "${args[@]}" >"$log" 2>&1; then
		echo "FAIL: $name build failed, last lines of $log:"
		tail -n 40 "$log"
		fail=1
		continue
	fi
	read -r text data _ < <(arm-none-eabi-size "$dir/src/picow_ds4.elf" | tail -n 1)
	used=$((text + data))
	printf '  flash: %d / %d bytes (%d%%)\n' "$used" "$FLASH_BYTES" $((used * 100 / FLASH_BYTES))
	if [[ "$used" -gt "$FLASH_BYTES" ]]; then
		echo "FAIL: $name image does not fit in flash"
		fail=1
		continue
	fi
	echo "  OK"
done

[[ "${KEEP:-0}" == 1 ]] && echo "build dirs kept in $TMP"
exit "$fail"
