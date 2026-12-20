# ntp_server: GPS stratum-1 NTP on NUCLEO-H723ZG

Threads: main.c (IWDG 16 s, fed only while servo/ntp/upstream heartbeats advance; reset cause
printed at boot; mDNS ntp-nucleo.local + DNS-SD _ntp._udp), servo.c (F10T PPS on A0 -> TIM2 capture; PI loop on ETH PTP clock, UTC),
ntp.c (UDP 123, IPv4+IPv6), main.c (status every 60 s on the ST-LINK VCP, 115200).

- RX timestamp: MAC hardware timestamp (TSENALL + SO_TIMESTAMPING cmsg)
- TX timestamp: PTP read before send + tx_corr_ns, auto-calibrated from the MAC's
  hardware TX timestamp of each reply (stats line: "tx_corr", "residual rms")
- Stratum 1 / refid GPS / precision 2^-25 while locked; holdover up to 1000 s with
  root dispersion 1 us + 1 us/s; then LI=3, stratum 16
- upstream.c: NTP client to ptbtime1/2/3.ptb.de + de.pool.ntp.org (2 addrs), poll 64 s,
  HW RX timestamps, min-delay of 8 samples per server, median across servers.
  PPS present: monitor only. PPS missing > 30 s: steers the PTP clock (PI over ~8 polls,
  step > 128 ms), serves stratum = best upstream + 1, refid = its IPv4. PPS back: servo takes over.
- Leap seconds: LI forwarded when a majority of upstream servers announce it; clock stepped
  at 00:00:00 UTC after 30 Jun / 31 Dec. (No leap scheduled; list valid to 2027-06-28.)
- Router NOTE: OpenWrt Force-NTP-to-Pi DNATs all LAN UDP/123 to old-server; the Nucleo's MAC
  needs the same src_mac exemption as old-server for independent upstream queries.
- No KoD/rate limiting, no NTS, no access control
- Network: DHCPv4 + SLAAC, hostname ntp-nucleo, MAC 02:00:00:00:00:01

Build: west build -d ../app/ntp_server/build ../app/ntp_server   (from zephyrproject, venv active)
Flash: pyocd flash -t stm32h723zgtx ../app/ntp_server/build/zephyr/zephyr.hex

## Status 2026-12-18
Fallback/leap code (upstream.c) builds and runs; untested without network (DNS fails as expected).
Servo verified on the board (13.5-15.6 ns rms in-loop). NTP path compiled and running
(listening on both sockets) but UNTESTED: no Ethernet cable yet.
First test: `chronyd -Q 'server <ip> iburst maxsamples 8'` or `ntpdate -q <ip>` from a LAN host;
check "rx ts hw" counts and the tx residual in the 60 s stats line.

Watchdog + mDNS build verified booting (one boot, no spurious resets in 3 min); the stall->reset path
and mDNS answering are untested (no network; no fault injection yet).

## IPv6 addressing (decided 2026-12-18)
SLAAC with RFC 7217 stable IIDs (CONFIG_NET_IPV6_IID_STABLE) plus the fixed service ULA
2001:db8:0::c89 (added once DHCP gives .6). The RFC 7217 secret is generated once from the
hardware RNG and kept in the last flash sector (0x080E0000, partition iid-secret, src/iid_secret.c);
pyocd flashing only erases the sectors it programs, so the key survives reflashes.
A full chip erase creates a new key, which means new SLAAC addresses.

## Zephyr fork
zephyrproject/zephyr tracks github.com/leow149/zephyr branch `ntp-board` (remote `fork`):
v4.5.1 + "net: ipv6: allow a persistent secret for stable IIDs" (weak hook
net_ipv6_iid_stable_secret_get). Refresh when worth it:
`git -C zephyrproject/zephyr fetch origin --tags && git -C zephyrproject/zephyr rebase --onto vX.Y.Z v4.5.1 ntp-board`,
`west update`, build, test, then `git push --force-with-lease fork ntp-board`.
West filter includes tf-psa-crypto (needed by PSA HMAC).

## Monitoring, dashboard, interleaved mode (2026-12-19)
src/web.c: HTTP port 80, one connection at a time.
- `/` dashboard (src/dashboard.html, gzipped into the image at build time): status, tiles, PPS error
  last hour (1 s), per-minute RMS and frequency for 24 h (rings in RAM, lost on reset), upstream servers,
  clients (last 32).
- `/metrics` Prometheus text, prefix `ntpnucleo_`; `/status.json`, `/history.json`.
- Interleaved mode (RFC 9769, chrony `xleave`) in src/ntp.c: 256 saved (rx, HW tx) pairs keyed by our
  receive timestamp + client address hash; each saved rx used once; no HW TX timestamp -> basic reply.
- IPv6 unicast address slots raised to 6 (default 2 was too few for LL + 2 SLAAC + ::c89).
Verified: builds, boots, servo locks, dashboard renders against a mock JSON server (light/dark).
Untested without a cable: HTTP on the board, metrics scrape, xleave with a real chrony client.

## Network pre-test (2026-12-19, Nucleo on dynamic lease .138, Pi offline)
Passed: link/DHCP, DNS, mDNS (ntp-nucleo.local), SLAAC with RFC 7217 addresses identical across reboots
(key in flash, magic IID1), HTTP dashboard/metrics/JSON, NTP with HW RX+TX timestamps 148/148,
basic-mode transmit timestamp error 0.67 us RMS (max 1.7 us) vs MAC TX timestamp, xleave per RFC 9769
incl. replay protection, watchdog recovering a crash loop.
Bugs found + fixed (all in the app, no Zephyr patch needed):
- system workqueue stack overflow (RFC 7217 HMAC) -> stacks raised, fatal error now reboots at once
- ZVFS_POLL_MAX=3 silently broke the socket service (DNS resolver, mDNS) -> 16
- system heap 0 -> getaddrinfo EAI_MEMORY -> HEAP_MEM_POOL_SIZE 8192
- cmsg buffers must be zeroed before recvmsg (Zephyr puts the cmsg in the first slot with
  cmsg_len 0; stack garbage -> MSG_CTRUNC -> no HW RX timestamp)
- IPv6 unicast slots 2 -> 6; router solicitation after link-up; refid INIT shown as IP
Upstream fallback cannot be tested before the cutover (router DNATs all NTP to .6).

## GNSS receiver: UBX, sky view, qErr, survey-in (2026-12-19)

The Nucleo TX (D1/PB6) is wired to the F10T RX, so the firmware configures the receiver
(`src/gnss.c`). It writes **only to the module's RAM layer** (CFG-VALSET layer 1): a power cycle
restores the module's own config, and the firmware applies its config again on every boot and
whenever TIM-TP stops for 30 s.

- Enabled outputs: TIM-TP (every epoch), NAV-SAT (2), MON-RF, SEC-SIG, TIM-SVIN (4). Receiver: `EXT TIM 3.01`.
- **qErr:** TIM-TP for the next pulse arrives in the second before the edge; matched by arrival time and
  checked against the time of week (0 mismatches). Sign checked empirically (`err_used = err_raw + qErr`):
  the shadow RMS of the other variants is printed every minute. Gain at this antenna spot is only
  0.1-0.8 ns, because the noise (about 20 ns RMS) is dominated by the weak signals (C/N0 mostly 10-27 dB-Hz),
  not by quantisation (qErr about 4.5 ns RMS).
- **Survey-in, then fixed position:** the F10T's survey "accuracy" is the spread of the single fixes
  (30-65 m at this window), not the accuracy of the mean, so a 3 m limit never completes. Limits: at least
  24 h and 50 m. When it completes, the firmware stores the ECEF position in flash (partition `gnss-pos`,
  sector 6 at 0x080C0000) and sets fixed mode; at boot it applies the stored position. The position is
  never published (not in JSON, metrics or logs). `POST /survey/restart` (dashboard button "Antenna moved")
  erases the position and the sky map and restarts the survey; it disturbs the PPS for a few seconds (clock step).
- The Pi had left the module in an 8-day survey (spread 30.8 m, probably mixing two antenna spots);
  restarted on 2026-12-19.
- Dashboard: sky plot (mean C/N0 per 10° x 10° cell since boot/antenna move + current satellites),
  satellite table, receiver panel (time mode, RF, jamming/spoofing, qErr, UBX counters), 24 h charts of
  satellites used and mean C/N0. New endpoint `/sky.json`, new `ntpnucleo_gnss_*` / `ntpnucleo_pps_qerr_*` metrics.

## Network firmware update (MCUboot) and temperature-compensated holdover (2026-12-19)

### Flash layout (8 x 128 KiB sectors)

| Sector | Address | Partition |
|---|---|---|
| 0 | 0x08000000 | MCUboot (28 KB) |
| 1-3 | 0x08020000 | slot 0 (384 KB) |
| 4-6 | 0x08080000 | slot 1 (384 KB) |
| 7 | 0x080E0000 | storage: RFC 7217 secret at offset 0 (unchanged since 2026-12-18), then an append-only log of 32-byte records (surveyed position, temperature model). Erased only when full, then compacted |

### Updates

MCUboot in **direct-XIP with revert** mode, images signed with ECDSA P-256. The app runs from
slot 0 or slot 1; `./build.sh` builds both variants, `./ota.sh` uploads the one for the idle slot over
SMP/UDP (port 1337, `smpmgr` in the venv), marks it for test and resets. The new image confirms itself
after 2 min if all threads are alive and it has an IPv4 address; if it crashes, hangs (watchdog) or
is reset before that, MCUboot boots the previous image again (tested). Each build is version
`1.0.0+<unix time>` (`version.conf`, gitignored), so a new build always ranks higher.

- **Signing key: `~/.config/ntp-nucleo/mcuboot-ec-p256.pem` on the admin laptop, not in the repo.
  Without it no update can be installed over the network** (only over SWD). Back it up.
- Anyone on the LAN can talk SMP (upload, reset); only images signed with the key are booted.
- Flash erase stalls the whole MCU (single-bank flash, all code runs from flash): `ota.sh` erases the
  idle slot in one command up front, then uploads (resuming after lost packets). NTP answers are
  delayed during the erase; NMEA labels arrive late during the upload, and the servo drops those
  seconds as outliers instead of stepping (a step/phase jump needs 3 consistent seconds).
- Fallback if the network path is broken: SWD (`pyocd flash ... build/mcuboot/zephyr/zephyr.hex` and
  `build/ntp_server/zephyr/zephyr.signed.confirmed.hex`).
- `/log`: copy of the console in a 16 KiB RAM ring that survives soft resets (watchdog, fatal
  error), so the text before a crash is readable after it. Minimal logging (errors) is on, so fault
  dumps land there too.

### Temperature model and holdover

`src/tempco.c`: digital die temperature sensor (DTS) once per second; every minute with at least 45
locked PPS (and more than 5 min of continuous lock) adds a sample (mean temperature, mean servo
frequency). Model: quadratic in (T - 40 C), exponentially weighted least squares (3-day time constant,
follows crystal aging) with a ridge towards the model saved in flash (hourly, record STORAGE_TEMPCO).
The prediction error is tracked on data the model has not seen.

- Without PPS the servo steers the frequency from the model. The server stays stratum 1 ("GPS"
  holdover, root dispersion = estimate) while |last phase error| + sigma x time < 200 us, where
  sigma = 2 x prediction RMS (minimum 5 ppb; 200 ppb until 60 samples). Untrained that is ~17 min;
  with a good model hours.
- Only then the NTP fallback steers, and it now subtracts the learnt upstream bias (median upstream
  offset vs GPS while locked, ~6 h average; about +0.3 to +0.7 ms here from DSL asymmetry).
- The die sensor is in the STM32, the crystal on the ST-LINK part of the board: same PCB, so the die
  temperature is a lagging proxy. The dashboard shows frequency vs temperature with the model curve.

## Review fixes (2026-12-19)

- **Basic-mode transmit timestamp:** the PTP clock is now read in the Ethernet driver right
  before the DMA starts (`eth_stm32_tx_frame_hook`, fork commit d4b9d4f on `leow149/zephyr`
  `ntp-board`), and the UDP checksum is fixed up incrementally. Before, it was read before
  `sendto()`; at a normal request rate the network stack runs cold from flash and its latency
  was 100-300 us with as much jitter. Measured: hook to MAC TX timestamp a steady ~4 us,
  residual 0.14-0.24 us RMS (was 150-270 us). The residual must be computed against the value
  the hook wrote: the net_pkt still holds the early estimate.
- **Leap seconds:** `leap.c` takes the announcement from the receiver (UBX-NAV-TIMELS), else
  from the upstream majority; LI is set only during the last day; the step is exact
  (`timebase_step`). While the PPS labels disagree with the clock the server answers
  unsynchronised.
- **Shared state:** the servo and the fallback each own their state and publish a copy
  (`servo_get`, `upstream_get_state`); nobody writes another module's state. All clock steps go
  through `timebase_step` (hardware add/subtract below 1 s, read-add-write with interrupts off
  above). The NTP fallback steers properly when GPS never locked (it used to step every poll).
- **Robustness:** HTTP connections are limited to 5 s in total (a slow client used to block the
  web thread until the watchdog reset the board); the survey reset needs the header
  `X-Ntp-Dashboard: 1` (cross-site pages cannot send it); unreadable storage records are
  skipped instead of disabling storage; per-client NTP rate limit (burst 32, 2/s); watchdog
  also covers the GNSS RX and tempco threads; interleaved entries from before a clock step are
  void; NTP era pivot (2036).
- **RAM:** history packed and keyed on the clock, `/log` streamed from the ring: 270 -> 234 KB.
  `CONFIG_NET_MAX_CONN` counts all bound sockets (UDP too): 10 was too few, keep 24.
- **LTO** (`CONFIG_LTO`): flash 244 -> 225 KB, same RAM. Costs: a longer build (~4.5 min),
  less useful stack traces, and a weak function can in principle be replaced by its default
  under LTO; the app's driver hook is checked live by the `late` counter in the NTP statistics
  (`/log`, status.json) which must follow `tx`.

## Second review fixes (2026-12-19)

- NTP fallback steers on each upstream sample only once (RFC 5905 clock-filter rule); with no new
  sample the rate holds at the integrator. Before, the min-delay sample of the last 8 polls was
  re-applied for up to 8 polls.
- Watchdog covers the network: the NTP heartbeat stops after 15 min without any request and
  without any upstream reply (the STM32 Ethernet driver cannot recover from DMA errors).
- ARP table 2 -> 16 entries.
- Up to 4 basic-mode replies can wait for their late TX timestamp (one could be held by ARP/ND).
- Interleaved mode state per client slot (last receive/transmit pair) instead of a 256-entry
  global ring with a linear scan: O(1), 6 KB less RAM.
- Hardware FPU on (`CONFIG_FPU`, `CONFIG_FPU_SHARING`); the temperature-model fit runs outside the
  spinlock; timestamp thread stack 2048.
- Self-confirm of a new image also needs NTP replies sent and the SMP port bound.
- Root delay announced while on the NTP fallback (upstream root delay + path delay).
- Holdover sigma adds half of the model's predicted frequency change since the last PPS (all of it
  outside the temperatures seen since boot): die self-heating and extrapolation.
- Temperature model saved every 4 h instead of hourly (fewer storage compactions).
- `/log`: 16 KiB ring (not DTCM: the SoC init zeroes DTCM at boot); upstream details only hourly, on changes and while the fallback
  steers.
- `/history.json` before the clock is set: empty arrays (was an out-of-bounds read).
- Clock steps under 4 s (leap seconds) use the hardware add/subtract in steps < 1 s.
- Unused NMEA sentences (GSV, GSA, GLL, VTG) off: 21 -> ~2.5 lines/s.
- Torn reads fixed (rate, RMC epoch, upstream table under a mutex, DNS resolves into a copy).
- `/metrics`: `ntpnucleo_thread_stack_unused_bytes` / `_size_bytes` per thread.

Not done: hardware TX timestamps for the upstream client's own requests (its ~100-300 us send
bias is absorbed by the learnt upstream bias); smaller `NET_MAX_CONTEXTS` (it also sizes the TCP
slab, but too few contexts broke HTTP before); per-client metric labels kept (32 at most).

### Incident 2026-12-19 ~13:52 UTC: fallback served a wrong date for ~8 min

After an update the GPS had no fix, so the NTP fallback set the clock (correctly), but on the
next poll it stepped again by +1.8e9 s, and again on every poll: after a step, `n` was reset to 0
but not the ring index, and the min-delay search scanned slots `0..n-1`, so a pre-step sample
(offset = whole epoch) looked fresh. Old bug, hidden while GPS always set the clock first. The
board answered stratum 2 with a 2004/2083 date; chrony on the router, a VM host and a NAS
rejected it (no selectable sources), monitoring-host unaffected. Fixed: the search covers the `n`
newest ring slots, the index resets with `n`, and after the clock was set from NTP once a further
step over 1000 s is refused (fallback goes inactive, the server announces unsynchronised).

## 2026-12-20: IPv6 replies from the wrong source address

After the 7a70061 update the router's chrony showed `Reach 0` for `::c89` for 23 h. The board
answered IPv6 requests from its SLAAC address instead of `::c89` (Zephyr source-address
selection, once SLAAC had added a second ULA address). Connected sockets (chrony) and the
router's Force-NTP NAT drop such replies; IPv4 and unconnected test clients were unaffected,
and the check right after the update ran before SLAAC had added its address. Fix: the NTP
socket sets `IPV6_RECVPKTINFO` (`CONFIG_NET_CONTEXT_RECV_PKTINFO`) and replies with
`zsock_sendmsg` carrying that address as `IPV6_PKTINFO`; `no_dst` counts IPv6 requests
without it. Check after updates: router capture shows replies from `::c89`.

## 2026-12-20: full-size frames dropped; receiver tAcc

The router advertises MTU 1492 in IPv6 RAs; Zephyr applies it to the interface, and the STM32
driver sized RX buffers by MTU + header, so every frame over 1506 bytes (normal 1500-byte IPv4
broadcasts from the LAN, big pings) was dropped with "Failed to append RX buffer to context
buffer". Fixed in the fork (RX buffer sized by the received frame). Test: `ping -s 1472 -M do`
must be answered. Also new: UBX NAV-TIMEUTC at 1 Hz, the receiver's own time accuracy
estimate (`tacc_ns` in status.json, `ntpnucleo_gnss_time_accuracy_seconds`, dashboard row).
