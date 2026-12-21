# stm32-ntp-server

A GPS-disciplined stratum-1 NTP server on an ST **NUCLEO-H723ZG** with a u-blox **NEO-F10T** timing
receiver, written for [Zephyr](https://zephyrproject.org/). The firmware steers the Ethernet MAC's PTP
clock to the GPS pulse-per-second and answers NTP with **MAC hardware timestamps** on receive and
transmit, so an off-the-shelf development board serves time to a LAN with sub-microsecond
timestamps.

It has run as the stratum-1 server of a home network since December 2026.

## Features

- **PPS servo:** TIMEPULSE captured by a 275 MHz timer, PI loop on the PTP clock (4 ns steps), qErr
  (quantisation error) correction from UBX TIM-TP. A pulse is used only while the receiver itself
  reports valid UTC with an accuracy below 100 us; a step needs 3 consistent seconds.
- **NTP server** on IPv4 and IPv6 (port 123): hardware RX timestamps, transmit timestamps written right
  before the frame goes to the MAC (driver hook, ~0.2 us RMS against the MAC's own TX timestamp),
  **interleaved mode** (RFC 9769, chrony `xleave`) with the exact hardware transmit timestamp, per-client
  rate limit, replies from the address the request was sent to.
- **Holdover:** a quadratic frequency-over-temperature model of the board's crystal (die temperature
  sensor, exponentially weighted, saved in flash) keeps the server at stratum 1 while the estimated error
  stays under 200 us; then an **NTP fallback** (upstream servers, learnt path bias subtracted) at
  stratum 2-3; finally "unsynchronised".
- **Leap seconds** from the receiver (UBX NAV-TIMELS), else from a majority of the upstream servers.
- **Receiver handling** (NEO-F10T, configured in its RAM layer at every boot): survey-in, then a fixed
  position stored in the board's flash; automatic baud-rate recovery; backup and restore of the
  receiver's navigation database (UBX-MGA-DBD) for faster starts; Galileo **OSNMA** key and trusted-time
  aiding (spoofing detection, monitor only).
- **Web dashboard** (status, PPS error, frequency and temperature model, sky plot, satellites, upstream
  servers, clients), Prometheus `/metrics`, JSON endpoints, a `/log` console ring that survives soft
  resets, thread dumps.
- **Network firmware updates:** MCUboot direct-XIP with revert, ECDSA P-256 signed images, SMP over UDP.
  A new image confirms itself only after 2 minutes of healthy operation, otherwise the previous image
  boots again.
- **GPS UART over the network** (TCP 2217, HMAC challenge-response login), so u-blox tools
  (u-center, `ubxfwupdate`, pyubx2) work without unplugging anything.
- **Robustness:** watchdog fed only while every thread is alive (also covers a dead network), power-fail
  safe flash storage (journalled compaction, tested by a host simulation that cuts power at every step),
  RFC 7217 stable IPv6 addresses.

## Hardware

| Part | Notes |
|---|---|
| NUCLEO-H723ZG | STM32H723 (Cortex-M7, 550 MHz), Ethernet with IEEE 1588 timestamping. HSE: the ST-LINK's MCO (8.333 MHz), the board default |
| u-blox NEO-F10T | Tested on a gnss.store ELT0183 breakout (5 V), firmware TIM 3.01 and 3.02 |
| Active L1/L5 GNSS antenna | The better the sky view, the better the holdover and receiver accuracy |

Wiring:

| NEO-F10T | NUCLEO-H723ZG |
|---|---|
| TX (UART1) | D0 / PB7 (LPUART1 RX) |
| RX (UART1) | D1 / PB6 (LPUART1 TX) |
| TIMEPULSE | A0 / PA3 (TIM2_CH4) |
| GND, VCC | GND, 5 V (check your breakout) |

> **Caution:** on some breakouts (the ELT0183 among them) TIMEPULSE is tied to SAFEBOOT_N. If it is held
> low while the module powers up, the module enters safeboot. The firmware never drives that pin; keep
> the Nucleo powered whenever the receiver is connected.

UART1 runs at 115200 baud. If the module answers at another rate (e.g. the 38400 factory default after a
receiver firmware update), the firmware finds it and switches it back to 115200 in RAM.

## Building

Zephyr comes from the fork [`leow149/zephyr`, branch `ntp-board`](https://github.com/leow149/zephyr/tree/ntp-board):
Zephyr v4.5.1 plus three small changes the firmware needs: a hook to persist the RFC 7217 IPv6 secret, an
Ethernet TX-frame hook for late transmit timestamps, and STM32 RX buffers sized by the frame instead of the
MTU.

The scripts expect `zephyrproject/` and `zephyr-sdk-1.0.1/` next to `app/`:

```sh
west init -m https://github.com/leow149/zephyr --mr ntp-board zephyrproject
cd zephyrproject
west config manifest.project-filter -- '-.*,+cmsis,+cmsis_6,+hal_stm32,+mbedtls,+picolibc,+tf-psa-crypto,+mcuboot,+zcbor'
west update
python3 -m venv .venv && . .venv/bin/activate
pip install west pyocd smpmgr && pip install -r zephyr/scripts/requirements.txt
# Zephyr SDK 1.0.1 (ARM toolchain) unpacked to ../zephyr-sdk-1.0.1
```

Keys and site settings live **outside the repository**:

```sh
mkdir -p ~/.config/ntp-nucleo
# image signing key (required; keep a backup: without it only SWD can update the board)
python bootloader/mcuboot/scripts/imgtool.py keygen -k ~/.config/ntp-nucleo/mcuboot-ec-p256.pem -t ecdsa-p256
# GPS UART bridge key (optional: without the file the bridge is not built)
head -c 32 /dev/urandom > ~/.config/ntp-nucleo/uart-bridge.key
# site settings (optional): fixed service address, fixed DNS server
cp app/ntp_server/local.conf.example app/ntp_server/local.conf
```

`NTP_NUCLEO_KEY` overrides the signing key path. Then:

```sh
cd app/ntp_server
./build.sh            # MCUboot + the app for both slots (sysbuild); ./build.sh pristine for a clean build
```

Each build gets the version `1.0.0+<unix time>`, so a new image always ranks above the running one.

## Flashing and updates

First installation over SWD (the ST-LINK on the board; pyocd needs the `STM32H7xx_DFP` pack):

```sh
pyocd flash -t stm32h723zgtx build/mcuboot/zephyr/zephyr.hex
pyocd flash -t stm32h723zgtx build/ntp_server/zephyr/zephyr.signed.confirmed.hex
```

After that, over the network:

```sh
./build.sh && ./ota.sh <board address>      # or set NTP_NUCLEO_HOST
```

`ota.sh` erases the idle slot, uploads the matching image, marks it for test and resets the board. The
new image confirms itself after 2 minutes if all threads are alive, it has an IPv4 address, it has sent
NTP replies and the update port is open; a crash, hang or reset before that boots the previous image.
Erasing flash stalls the MCU for a few seconds (single-bank flash), so NTP answers are delayed during an
update.

## Using it

The board takes its address by DHCP (hostname `ntp-nucleo`, mDNS `ntp-nucleo.local`, DNS-SD
`_ntp._udp`) and SLAAC. Point clients at it, for chrony with interleaved mode:

```
server ntp-nucleo.local iburst xleave
```

| Endpoint | |
|---|---|
| `http://<board>/` | dashboard |
| `/metrics` | Prometheus, prefix `ntpnucleo_` |
| `/status.json`, `/history.json`, `/sky.json` | state, 24 h history, sky map |
| `/log` | console ring (16 KiB, survives soft resets) |
| `/threads` | thread dump |
| `POST /survey/restart` | forget the position and survey again (dashboard button "Antenna moved"; needs the header `X-Ntp-Dashboard: 1`) |

The status LEDs: green steady = stratum 1 from GPS, green blinking = holdover or NTP fallback,
red = unsynchronised.

`app/ntp_server/tools/uart_bridge.py` opens the GPS UART as a local pty (for `ubxfwupdate`, pyubx2) or a
local TCP port (`--tcp 2101`, for u-center). While a session runs the firmware keeps timing but sends
nothing to the module, and configures it again afterwards.

## Security

The firmware is meant for a trusted LAN:

- NTP, HTTP and the update port (SMP, UDP 1337) have no access control. Anyone on the LAN can upload
  an image or reset the board, but only images signed with your key boot.
- The GPS UART bridge needs the key, but after login its traffic is not encrypted.
- No NTS.

Do not expose the board to the internet.

## Measured

On the author's board, with the antenna at a window (4-11 satellites, C/N0 mostly 10-30 dB-Hz):

- PPS error in the loop: ~15-30 ns RMS.
- Hardware RX and TX timestamps on 100 % of NTP packets; basic-mode transmit timestamps 0.1-0.25 us RMS
  from the MAC's TX timestamp.
- A chrony client (the LAN router) sees the server within about +/-70 us, the network path dominating.

## Known limits

- **NEO-F10T with TIM 3.02 (originally shipped with TIM 3.01):** after the receiver firmware update the
  author's module tracked only GPS and SBAS for about 8 hours, although it reported Galileo and BeiDou as
  enabled. Galileo then came back without any configuration change; BeiDou is still missing (open with
  u-blox). Expect a long cold start after the update. Timing is unaffected (the PPS comes from GPS); OSNMA
  needs Galileo. TIM 3.02 also moves the timepulse to the Galileo time grid by default; the firmware sets
  it back to GPS.
- History graphs live in RAM and start empty after every reboot.
- The die temperature is only a proxy for the crystal's temperature (same board, different part).

## Repository

| Path | |
|---|---|
| `app/ntp_server/` | the firmware; design notes in its [README](app/ntp_server/README.md) |
| `app/ntp_server/tools/` | UART bridge client, receiver update helpers, an RX-buffer stress test |
| `app/ntp_server/tests/` | host tests: storage power-cut simulation, PPS-gate replay |
| `docs/history.md` | development notes and incidents, with what was learnt from them |

## License

Apache License 2.0, see [LICENSE](LICENSE). Zephyr, MCUboot and the other modules keep their own licenses.

Galileo OSNMA public data (Merkle tree root, public key) compiled into the firmware comes from the
European GNSS Service Centre. u-blox, NUCLEO and STM32 are trademarks of their owners; this project is
not affiliated with them.
