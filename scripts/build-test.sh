#!/usr/bin/env bash
# Build the bench test firmware (docs/drive-test.md) into build-test/.
# Uses the controller address of the normal build, so that the test firmware
# talks to the same controller.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export BUILD_DIR="${BUILD_DIR:-$ROOT/build-test}"

mac_arg=()
if [[ -f "$ROOT/build/CMakeCache.txt" ]]; then
	mac="$(sed -n 's/^DS4_MAC:STRING=//p' "$ROOT/build/CMakeCache.txt")"
	[[ -n "$mac" ]] && mac_arg=("-DDS4_MAC=$mac")
fi

"$ROOT/scripts/build.sh" "${mac_arg[@]}" -DPICOW_DS4_TEST=ON "$@"

echo "== controller address: $(sed -n 's/^DS4_MAC:STRING=//p' "$BUILD_DIR/CMakeCache.txt")"

# The Bluetooth pairing lives in the last two flash sectors
end=$((16#$(arm-none-eabi-nm "$BUILD_DIR/src/picow_ds4.elf" | sed -n 's/ . __flash_binary_end$//p')))
if ((end > 0x101FE000)); then
	echo "error: image overlaps the Bluetooth pairing storage, don't flash it" >&2
	exit 1
fi
printf '== image ends at 0x%08x, pairing storage at 0x101fe000 is not touched\n' "$end"
echo "== flash with: scripts/egs-flash.sh <probe address>, or ./flash.sh $BUILD_DIR/src/picow_ds4.elf"
