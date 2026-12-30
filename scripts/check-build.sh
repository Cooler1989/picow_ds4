#!/usr/bin/env bash
# Clean, from-scratch build check (also what CI runs).
#
# Builds each type in BUILD_TYPES, plus the bench test firmware, in a fresh
# temporary directory with -Wall -Wextra -Werror on the project's own sources,
# then checks that the update file is valid and how much of a slot it fills.
#
# Environment:
#   PICO_SDK_PATH  see scripts/build.sh
#   BUILD_TYPES    default: "Debug RelWithDebInfo"
#   KEEP=1         keep the temporary build directories
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_TYPES="${BUILD_TYPES:-Debug RelWithDebInfo}"
# See ota/layout.h. The linker already refuses more.
SLOT_BYTES=$((0x0FA000))

TMP="$(mktemp -d -t picow_ds4-check.XXXXXX)"
if [[ "${KEEP:-0}" != 1 ]]; then
	trap 'rm -rf "$TMP"' EXIT
fi

names=($BUILD_TYPES drive-test)
cores="$(nproc 2>/dev/null || echo 4)"
export JOBS="${JOBS:-$((cores / ${#names[@]} + 1))}"

check() {
	local name="$1" type="$1" dir="$TMP/$1" log="$TMP/$1.log" file used
	local args=(-DPICOW_DS4_WERROR=ON)
	if [[ "$name" == drive-test ]]; then
		type=RelWithDebInfo
		args+=(-DPICOW_DS4_TEST=ON)
	fi
	if ! BUILD_DIR="$dir" BUILD_TYPE="$type" "$ROOT/scripts/build.sh" "${args[@]}" >"$log" 2>&1; then
		echo "FAIL: $name build failed, last lines of $log:"
		tail -n 40 "$log"
		return 1
	fi
	if ! python3 "$ROOT/tools/ota_image.py" info "$dir/src/picow_ds4.ota" >"$log.info"; then
		echo "FAIL: $name made no valid update file"
		return 1
	fi
	for file in picow_ds4 picow_ds4_b; do
		used="$(stat -c %s "$dir/src/$file.slot.bin")"
		printf '%s: %s uses %d of %d bytes (%d%%)\n' "$name" "$file" "$used" "$SLOT_BYTES" $((used * 100 / SLOT_BYTES))
	done
}

# Side by side. The first one alone until it has made ota-wifi.conf.
pids=()
for name in "${names[@]}"; do
	check "$name" &
	pids+=($!)
	for ((i = 0; i < 100; i++)); do
		[[ ! -f "$ROOT/ota-wifi.conf" ]] || break
		sleep 0.1
	done
done
fail=0
for pid in "${pids[@]}"; do
	wait "$pid" || fail=1
done
[[ "$fail" == 0 ]] && echo "== OK" || echo "== FAILED"

[[ "${KEEP:-0}" == 1 ]] && echo "build dirs kept in $TMP"
exit "$fail"
