#!/usr/bin/env bash
# Update the car over its own Wi-Fi.
#
#   scripts/ota.sh [file.ota]      (default: build/src/picow_ds4.ota)
#
# Then hold Share and Options on the controller for 3 seconds, with the triggers
# released. This script joins the car's Wi-Fi, installs the file, and goes back
# to the Wi-Fi from before. Without NetworkManager (nmcli), join the Wi-Fi
# yourself first; or do all of it on a phone: http://192.168.4.1
#
# Environment:
#   OTA_WIFI_DEVICE  Wi-Fi card to use (default: the first one)
#   OTA_HOST         the car's address (default: 192.168.4.1)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FILE="${1:-$ROOT/build/src/picow_ds4.ota}"
HOST="${OTA_HOST:-192.168.4.1}"
CONF="$ROOT/ota-wifi.conf"
CONNECTION=picow-ds4-update
WAIT_S=300

die() { echo "error: $*" >&2; exit 1; }

[[ $# -le 1 && "${1:-}" != -* ]] || { sed -n '2,/^set/s/^# \{0,1\}//p' "$0"; exit 2; }
[[ -f "$FILE" ]] || die "$FILE not found (build it: scripts/build.sh)"
python3 "$ROOT/tools/ota_image.py" info "$FILE" || exit 1

status() { curl -sf -m 3 "http://$HOST/status" 2>/dev/null | grep '"board":"picow_ds4"'; }

wifi_device="${OTA_WIFI_DEVICE:-}"
previous=
passwords=
joined=0

leave() {
	[[ -n "$passwords" ]] && rm -f "$passwords"
	if [[ "$joined" == 1 ]]; then
		nmcli connection delete id "$CONNECTION" >/dev/null 2>&1 || true
		if [[ -n "$previous" ]]; then
			echo "== back to '$previous'"
			nmcli connection up id "$previous" ifname "$wifi_device" >/dev/null ||
				echo "warning: could not reconnect, please do it yourself" >&2
		fi
	fi
}

join() {
	command -v nmcli >/dev/null || die "no answer from $HOST. Join the car's Wi-Fi first."
	[[ -f "$CONF" ]] || die "$CONF not found, it is made by scripts/build.sh"
	local ssid password
	ssid="$(sed -n 's/^SSID=//p' "$CONF")"
	password="$(sed -n 's/^PASSWORD=//p' "$CONF")"
	[[ -n "$ssid" && -n "$password" ]] || die "no SSID= and PASSWORD= in $CONF"
	if [[ -z "$wifi_device" ]]; then
		wifi_device="$(nmcli -t -f DEVICE,TYPE device | sed -n 's/:wifi$//p' | head -n 1)"
		[[ -n "$wifi_device" ]] || die "no Wi-Fi card found"
	fi

	# Otherwise the scan below fails without the car ever showing up
	local action
	for action in wifi.scan network-control settings.modify.system; do
		nmcli -t general permissions | grep -xF "org.freedesktop.NetworkManager.$action:yes" >/dev/null ||
			die "this login may not change the Wi-Fi, which is usual over SSH. Run:  sudo $0 $FILE"
	done

	echo "== waiting for the car's Wi-Fi '$ssid'"
	echo "   Hold Share + Options on the controller for 3 s, with the triggers released."
	local end=$((SECONDS + WAIT_S))
	until nmcli -t -f SSID device wifi list ifname "$wifi_device" --rescan yes 2>/dev/null | grep -xF "$ssid" >/dev/null; do
		((SECONDS < end)) || die "the Wi-Fi did not appear"
		sleep 2
	done

	previous="$(nmcli -g GENERAL.CONNECTION device show "$wifi_device")"
	trap leave EXIT
	trap 'exit 130' INT TERM
	joined=1
	# Not on the command line, where other users could see it
	passwords="$(mktemp)"
	printf '802-11-wireless-security.psk:%s\n' "$password" >"$passwords"
	nmcli connection delete id "$CONNECTION" >/dev/null 2>&1 || true
	# Everything but the car stays on the other connections
	nmcli connection add type wifi con-name "$CONNECTION" ifname "$wifi_device" ssid "$ssid" \
		autoconnect no wifi-sec.key-mgmt wpa-psk ipv4.never-default yes ipv4.ignore-auto-dns yes \
		ipv6.method disabled >/dev/null
	echo "== joining it"
	nmcli --wait 40 connection up id "$CONNECTION" passwd-file "$passwords" >/dev/null ||
		die "could not join. Is the firmware in the car from another build ($CONF)?"
	for _ in 1 2 3 4 5; do
		status >/dev/null && return
		sleep 1
	done
	die "no answer from the car"
}

installed="$(status)" || { join; installed="$(status)"; }
echo "== the car has: $(sed 's/.*"version":"\([^"]*\)".*/\1/' <<<"$installed")"
echo "== installing"
answer="$(curl -sS -m 180 -X POST -H 'X-OTA: 1' -H 'Expect:' -T "$FILE" "http://$HOST/update")" ||
	die "the connection was lost, the car keeps its version. Try again."
[[ "$answer" == *'"ok"'* ]] || die "the car refused it: $(sed 's/.*"error":"\([^"]*\)".*/\1/' <<<"$answer")"
echo "== Installed, the car restarts. Press PS on the controller: the new version is"
echo "   kept once the controller connects. If it cannot, the old one returns after"
echo "   three starts."
