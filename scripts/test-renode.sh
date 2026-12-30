#!/usr/bin/env bash
# Run the OTA update's boot and flash tests in an emulated RP2040 (Renode, in
# Docker). The first run builds the container, which downloads about 1 GB.
#
# Usage: scripts/test-renode.sh [suite...]     e.g. bootloader (default: all)
#
# Environment:
#   PICO_SDK_PATH  pico-sdk checkout (default: ../pico-sdk next to this repo)
#   BUILD_DIR      build directory (default: <repo>/build-renode)
#   IMAGE          container image (default: picow-ds4-renode)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$ROOT/build-renode}"
IMAGE="${IMAGE:-picow-ds4-renode}"
export PICO_SDK_PATH="${PICO_SDK_PATH:-$ROOT/../pico-sdk}"

die() { echo "error: $*" >&2; exit 1; }

[[ -f "$PICO_SDK_PATH/pico_sdk_init.cmake" ]] || die "PICO_SDK_PATH=$PICO_SDK_PATH is not a pico-sdk checkout"
if [[ "$(cmake --version | sed -n 's/^cmake version \([0-9]*\).*/\1/p')" -ge 4 ]]; then
	export CMAKE_POLICY_VERSION_MINIMUM="${CMAKE_POLICY_VERSION_MINIMUM:-3.5}"
fi

suites=("$@")
if [[ $# == 0 ]]; then
	for file in "$ROOT"/test/renode/*.robot; do
		suites+=("$(basename "$file" .robot)")
	done
fi
for suite in "${suites[@]}"; do
	[[ -f "$ROOT/test/renode/$suite.robot" ]] || die "no such suite: $suite"
done

echo "== building the test programs"
mkdir -p "$BUILD_DIR"
LOG="$BUILD_DIR/build.log"
cmake -S "$ROOT/test/renode/firmware" -B "$BUILD_DIR" -DPICO_BOARD=pico \
	-DCMAKE_BUILD_TYPE=RelWithDebInfo >"$LOG" 2>&1 &&
	cmake --build "$BUILD_DIR" -j "$(nproc)" >>"$LOG" 2>&1 ||
	{ tail -n 40 "$LOG"; die "build failed, see $LOG"; }

# The car's firmware, but restarted sooner when it hangs: emulating 8 s is slow.
# It starts Bluetooth after 1 s
BUILD_DIR="$BUILD_DIR/car" "$ROOT/scripts/build.sh" -DOTA_TRIAL_WATCHDOG_MS=1200 >"$LOG" 2>&1 ||
	{ tail -n 40 "$LOG"; die "firmware build failed, see $LOG"; }
# A state record, see ota/state.c
python3 -c '
import struct, sys, zlib
record = struct.pack("<IIBBBB", 0x53345344, 1, 1, 0, 3, 0)
sys.stdout.buffer.write(record + struct.pack("<I", zlib.crc32(record)))' >"$BUILD_DIR/trial_b.bin"
[[ -f "$BUILD_DIR/erased.bin" ]] || head -c 2M /dev/zero | tr '\0' '\377' >"$BUILD_DIR/erased.bin"

echo "== container"
docker build -q -t "$IMAGE" "$ROOT/test/renode" 2>&1 | grep -v -e DEPRECATED -e buildx -e BuildKit -e "^$"

# The suites don't depend on each other: one container each, side by side
declare -A pid
for suite in "${suites[@]}"; do
	out="$BUILD_DIR/results/$suite"
	mkdir -p "$out"
	docker run --rm --network none -u "$(id -u):$(id -g)" -e HOME=/tmp \
		-e OTA_TEST_BUILD=/build -v "$BUILD_DIR:/build:ro" -v "$out:/results" \
		-v "$ROOT/test/renode:/tests:ro" -w /results "$IMAGE" \
		renode-test "/tests/$suite.robot" >"$out/output.txt" 2>&1 &
	pid[$suite]=$!
done
fail=0
for suite in "${suites[@]}"; do
	if wait "${pid[$suite]}"; then
		echo "ok    $suite ($(grep -c 'Finished test.*OK' "$BUILD_DIR/results/$suite/output.txt" || true) passed)"
	else
		echo "FAIL  $suite, see $BUILD_DIR/results/$suite/output.txt"
		grep -vE '^\s*$' "$BUILD_DIR/results/$suite/output.txt" | tail -n 40
		fail=1
	fi
done
exit "$fail"
