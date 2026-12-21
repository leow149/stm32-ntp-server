#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Network firmware update over SMP/UDP (MCUboot direct-XIP with revert).
# Erases the slot that is NOT running, uploads the image built for it (resuming after lost
# packets), marks it for test and resets. Flash erase stalls the whole MCU (single-bank flash),
# so the erase is done in one go up front; NTP answers are delayed for a few seconds then.
# The new image confirms itself after 2 min if it is healthy (all threads alive, IPv4 up);
# if it crashes, hangs or never confirms, MCUboot boots the previous image again.
#   ./build.sh && ./ota.sh HOST     (or set NTP_NUCLEO_HOST)
set -euo pipefail
APP=$(cd "$(dirname "$0")" && pwd)
ZP=$(cd "$APP/../../zephyrproject" && pwd)
HOST=${1:-${NTP_NUCLEO_HOST:?usage: ota.sh HOST (or set NTP_NUCLEO_HOST)}}
SMP=("$ZP/.venv/bin/smpmgr" --ip "$HOST" --timeout 20 --mtu 1024)

active_slot() {
	"${SMP[@]}" image state-read 2>/dev/null |
		awk '/slot=/{gsub(/[^0-9]/,"",$0); s=$0} /active=True/ && !d {print s; d=1}'
}
state() { "${SMP[@]}" image state-read 2>/dev/null | grep -E "slot=|version=|confirmed=|active=" | paste -sd' ' | sed 's/  */ /g'; }

slot=$(active_slot)
[ -n "$slot" ] || { echo "no answer from $HOST (SMP/UDP 1337)" >&2; exit 1; }
if [ "$slot" = 0 ]; then
	img=$APP/build/ntp_server_slot1_variant/zephyr/zephyr.signed.bin
else
	img=$APP/build/ntp_server/zephyr/zephyr.signed.bin
fi
ver=$(cat "$APP/version.conf")
echo "running from slot $slot; uploading $(basename "$(dirname "$(dirname "$img")")") (${ver#*=})"
target=$((1 - slot))
echo "erasing slot $target..."
"${SMP[@]}" --timeout 40 image erase "$target" >/dev/null
for try in 1 2 3 4 5; do
	if "${SMP[@]}" image upload "$img" >/dev/null 2>&1; then
		break
	fi
	[ "$try" = 5 ] && { echo "upload failed 5 times" >&2; exit 1; }
	echo "upload interrupted, resuming ($try)..."
	sleep 3
done
echo "uploaded; marking for test and resetting"
for try in 1 2 3; do   # image already complete: only marks it for test and resets
	if out=$("${SMP[@]}" upgrade "$img" 2>&1); then
		break
	fi
	[ "$try" = 3 ] && { echo "marking/reset failed:" >&2; echo "$out" | grep -E "ERROR|rc=" | head -5 >&2; exit 1; }
	echo "mark/reset attempt $try failed, retrying..."
	sleep 5
done

echo "device resets; waiting for the new image to confirm itself (about 2.5 min)..."
sleep 30
for _ in $(seq 1 30); do
	s=$(state || true)
	if echo "$s" | grep -q "active=True" && [ "$(active_slot || true)" != "$slot" ] &&
	   "${SMP[@]}" image state-read 2>/dev/null | awk '/slot=/{c=0} /confirmed=True/{c=1} /active=True/ && c {print "yes"}' | grep -q yes; then
		echo "OK: new image active and confirmed"
		curl -s -m 5 "http://$HOST/log" | grep -E "image:|mcuboot:" | tail -3
		exit 0
	fi
	sleep 10
done
echo "new image not confirmed within ~5.5 min; current state:" >&2
state >&2
curl -s -m 5 "http://$HOST/log" | grep -E "image:|mcuboot:" | tail -5 >&2
exit 1
