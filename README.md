# stm32-ntp-server

GPS-disciplined stratum-1 NTP server on a NUCLEO-H723ZG (Zephyr), with MAC hardware timestamps.
Serves the home LAN as 192.0.2.6 / 2001:db8:0::c89 since 2026-12-19 (replaced the Raspberry Pi "old-server").

| Path | What |
|---|---|
| `app/ntp_server/` | **The firmware.** PPS servo, NTP server (basic + interleaved/xleave), NTP fallback, leap handling, watchdog, mDNS, HTTP dashboard + Prometheus `/metrics`. Details and test results: its README |
| `app/h723_bringup/`, `app/gps_pps_test/`, `app/ptp_gps/` | Earlier bring-up and measurement apps |
| `cutover/` | Router cutover/rollback scripts and the runbook (`CUTOVER.md`) |
| `CHECKOUT.md`, `checkout.py`, `hse.py`, `ratio.py`, `vcp.py`, `fwinfo.py` | Board check-out over SWD (pyocd) and its results |

## Hardware

NUCLEO-H723ZG (ST-LINK V3, MCO = HSE/3 = 8.333 MHz as clock input), u-blox NEO-F10T (gnss.store ELT0183,
5 V, UART1 115200 baud): F10T TX -> D0 (PB7, LPUART1 RX), TIMEPULSE -> A0 (PA3, TIM2_CH4). The Nucleo TX (D1, PB6)
is connected to the F10T RX (since 2026-12-19): the firmware configures the module (RAM layer only).
TIMEPULSE is tied to SAFEBOOT_N: never pull it low while the module powers up; keep the Nucleo powered whenever the F10T is connected.

## Build and flash

Zephyr comes from the fork **github.com/leow149/zephyr, branch `ntp-board`** (v4.5.1 + a hook that lets the app
keep the RFC 7217 IPv6 secret in flash).

```sh
west init -m https://github.com/leow149/zephyr --mr ntp-board zephyrproject
cd zephyrproject
west config manifest.project-filter -- '-.*,+cmsis,+cmsis_6,+hal_stm32,+mbedtls,+picolibc,+tf-psa-crypto'
west update
python3 -m venv .venv && . .venv/bin/activate && pip install west pyocd && pip install -r zephyr/scripts/requirements.txt
# Zephyr SDK 1.0.1 (ARM toolchain) in ../zephyr-sdk-1.0.1
export ZEPHYR_SDK_INSTALL_DIR=$PWD/../zephyr-sdk-1.0.1
west build -b nucleo_h723zg -d ../app/ntp_server/build ../app/ntp_server
pyocd flash -t stm32h723zgtx -f 8000000 ../app/ntp_server/build/zephyr/zephyr.hex   # needs the Keil STM32H7xx_DFP pack
```

The board has no pyocd west runner, so flash with pyocd directly. Flashing erases only the sectors it writes;
sector 7 (0x080E0000) holds the IPv6 secret and survives.

## Operations

- Dashboard `http://192.0.2.6/` (also `ntp-nucleo.local`), metrics `/metrics` (prefix `ntpnucleo_`), `/status.json`, `/history.json`
- Prometheus job `ntp-nucleo` on monitoring-host; health check `ntp-nucleo-check` (monitoring-host, every 2 min, uptime monitor push `PUSH_TOKEN`)
- Console: ST-LINK VCP 115200 baud (status line every 60 s)
