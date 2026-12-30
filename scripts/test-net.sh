#!/usr/bin/env bash
# Test the update mode's web and address (DHCP) server on this computer, with
# the network code of the car (lwIP) and a virtual network card. In Docker,
# because that needs root; it has no access to the real network.
#
# Environment:
#   PICO_SDK_PATH  pico-sdk checkout (default: ../pico-sdk next to this repo)
#   IMAGE          container image (default: picow-ds4-net)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ "${1:-}" != --build ]]; then
	IMAGE="${IMAGE:-picow-ds4-net}"
	LWIP="$(cd "${PICO_SDK_PATH:-$ROOT/../pico-sdk}/lib/lwip" && pwd)"
	OUT="$(mktemp -d -t picow_ds4-net.XXXXXX)"
	trap 'rm -rf "$OUT"' EXIT
	docker build -q -t "$IMAGE" "$ROOT/test/net" >/dev/null 2>&1 || docker build -t "$IMAGE" "$ROOT/test/net"
	in_container() {
		docker run --rm --network none -v "$ROOT:/repo:ro" -v "$LWIP:/lwip:ro" -v "$OUT:/out" "$@"
	}
	in_container -u "$(id -u):$(id -g)" "$IMAGE" /repo/scripts/test-net.sh --build

	# Each test has a car and a network of its own, so they run side by side
	pids=()
	for name in $(sed -n 's/^def test_\([a-z_]*\).*/\1/p' "$ROOT/test/net/run.py"); do
		in_container --cap-add NET_ADMIN --device /dev/net/tun "$IMAGE" \
			python3 /repo/test/net/run.py /out/server /out/test.ota "$name" &
		pids+=($!)
	done
	fail=0
	for pid in "${pids[@]}"; do
		wait "$pid" || fail=1
	done
	[[ "$fail" == 0 ]] && echo "== OK" || echo "== FAILED"
	exit "$fail"
fi

# In the container
TMP="$(mktemp -d)"
python3 "$ROOT/tools/embed_file.py" "$ROOT/ota/net/page.html" "$TMP/page.h" ota_page
include=(-I "$ROOT/ota/net" -I "$TMP" -I "$ROOT/test/net/stub" -I /lwip/src/include
	-I /lwip/contrib/ports/unix/port/include)
# A shorter timeout than in the car, so that waiting for it takes less time
flags=(-std=gnu11 -g -O1 -fsanitize=address -DCONNECTION_TIMEOUT_S=4)
mkdir "$TMP/o"
pids=()
for file in /lwip/src/core/*.c /lwip/src/core/ipv4/*.c /lwip/src/netif/ethernet.c \
	/lwip/contrib/ports/unix/port/sys_arch.c /lwip/contrib/ports/unix/port/netif/tapif.c \
	"$ROOT/ota/net/dhcpserver.c"; do
	gcc "${flags[@]}" -w "${include[@]}" -c "$file" -o "$TMP/o/$(basename "$file").o" &
	pids+=($!)
done
for file in test/net/main.c test/host/sim_flash.c ota/net/{http,server}.c \
	ota/{crc32,image,select,state,writer}.c; do
	gcc "${flags[@]}" -Wall -Wextra -Werror -fsanitize=undefined -fno-sanitize-recover=all \
		"${include[@]}" -c "$ROOT/$file" -o "$TMP/o/$(basename "$file").o" &
	pids+=($!)
done
for pid in "${pids[@]}"; do
	wait "$pid"
done
gcc -fsanitize=address,undefined "$TMP"/o/*.o -o /out/server
/out/server make "$TMP"
python3 "$ROOT/tools/ota_image.py" pack /out/test.ota "$TMP/a.slot.bin" "$TMP/b.slot.bin"
