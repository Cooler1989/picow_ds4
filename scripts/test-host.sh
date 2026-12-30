#!/usr/bin/env bash
# Tests of the OTA update code that run on this computer. Needs gcc and Python.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TMP="$(mktemp -d -t picow_ds4-host.XXXXXX)"
trap 'rm -rf "$TMP"' EXIT
CC="${CC:-gcc}"
FLAGS=(-std=gnu11 -g -O1 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all)

# name: sources
tests=(
	"test_boot: test/host/test_boot.c test/host/sim_flash.c ota/crc32.c ota/image.c ota/select.c ota/state.c"
	"test_writer: test/host/test_writer.c test/host/sim_flash.c ota/crc32.c ota/image.c ota/select.c ota/state.c ota/writer.c"
)

cd "$ROOT"
pids=()
for test in "${tests[@]}"; do
	read -ra sources <<<"${test#*:}"
	("$CC" "${FLAGS[@]}" "${sources[@]}" -o "$TMP/${test%%:*}" && "$TMP/${test%%:*}") &
	pids+=($!)
done
fail=0
for pid in "${pids[@]}"; do
	wait "$pid" || fail=1
done

# The file made by the Python tool must be the same as the C code's idea of it
if "$TMP/test_writer" "$TMP" &&
	tools/ota_image.py pack "$TMP/packed.ota" "$TMP/a.slot.bin" "$TMP/b.slot.bin" &&
	cmp "$TMP/packed.ota" "$TMP/expected.ota" && tools/ota_image.py info "$TMP/packed.ota" >/dev/null; then
	echo "ota_image.py: ok"
else
	fail=1
fi

[[ "$fail" == 0 ]] && echo "== OK" || echo "== FAILED"
exit "$fail"
