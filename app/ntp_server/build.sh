#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Build MCUboot + the app (sysbuild). The image version is 1.0.0+<unix time>, so every build
# ranks higher than the running one (direct-XIP boots the higher version).
#   ./build.sh            incremental build
#   ./build.sh pristine   clean build
# Signing key (NOT in the repo): $NTP_NUCLEO_KEY or ~/.config/ntp-nucleo/mcuboot-ec-p256.pem
set -euo pipefail
APP=$(cd "$(dirname "$0")" && pwd)
ZP=$(cd "$APP/../../zephyrproject" && pwd)
KEY=${NTP_NUCLEO_KEY:-$HOME/.config/ntp-nucleo/mcuboot-ec-p256.pem}
[ -r "$KEY" ] || { echo "signing key $KEY not readable" >&2; exit 1; }
printf 'CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION="1.0.0+%s"\n' "$(date +%s)" > "$APP/version.conf"
# shellcheck disable=SC1091
source "$ZP/.venv/bin/activate"
export ZEPHYR_SDK_INSTALL_DIR=$ZP/../zephyr-sdk-1.0.1
cd "$ZP"
P=()
[ "${1:-}" = pristine ] && P=(-p always)
west build "${P[@]}" --sysbuild -b nucleo_h723zg -d "$APP/build" "$APP" -- \
	-DSB_CONFIG_BOOT_SIGNATURE_KEY_FILE="\"$KEY\""
echo "version: $(cat "$APP/version.conf")"
