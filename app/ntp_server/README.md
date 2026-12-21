# ntp_server: design notes

Building, flashing and using the firmware: see the [top-level README](../../README.md). This file
explains how it works and why. Development notes and incidents: [docs/history.md](../../docs/history.md).

## Structure

`main.c` starts the modules and runs a 1 s supervision loop (health -> update confirmation -> network
configuration -> leap second -> status LEDs). Each module owns its state; others read a consistent
snapshot (`servo_get`, `upstream_get_state`, ...), nobody writes another module's state.

| Module | |
|---|---|
| `timebase` | PTP clock access, all clock steps (`timebase_step`, counted), NTP time conversion incl. the 2036 era |
| `pps`, `servo` | TIMEPULSE capture (TIM2_CH4, 275 MHz) and the PI loop on the PTP clock |
| `nmea`, `gnss`, `gnss_cfg` | receiver input (RMC/GGA labels, UBX decoding) and configuration |
| `gnss_dbd`, `gnss_osnma` | navigation database backup/restore, OSNMA key and trusted-time aiding |
| `tempco` | temperature model for holdover |
| `upstream` | NTP client: fallback reference and upstream bias |
| `reference`, `leap` | stratum, refid, root delay/dispersion; leap-second handling |
| `ntp` | the server, incl. the late TX timestamp hook and interleaved mode |
| `web`, `webbuf`, `metrics`, `status`, `history` | HTTP: dashboard, Prometheus, JSON |
| `uart_bridge` | GPS UART over TCP |
| `health` | watchdog and stall dumps |
| `fwupdate` | MCUboot image state, self-confirmation |
| `netcfg`, `netlog`, `storage`, `iid_secret`, `statusled` | network helpers, `/log` ring, flash records, RFC 7217 secret, LEDs |

The build uses LTO (saves ~19 KB of flash, longer build, less exact crash backtraces) and the hardware
FPU. About 242 KB of the 384 KB slot and 297 KB of the 320 KB RAM are used.

## Time path

- **PPS:** TIMEPULSE edges are captured against the 275 MHz timer and converted to PTP time. NMEA RMC only
  labels which second a pulse belongs to. A pulse is used (to set, step or steer the clock) only while UBX
  NAV-TIMEUTC reports valid UTC (validTOW and validUTC, at most 2.5 s old) with tAcc below 100 us: a
  receiver without GNSS time, for example right after a power cycle with aided time, can emit pulses
  hundreds of milliseconds off. Rejected seconds are counted (`rx_invalid`) and holdover keeps steering.
- **Servo:** a PI loop on the MAC's addend register; qErr from TIM-TP (the pulse quantisation error,
  matched to its pulse by arrival time and time of week) is applied to each edge. Once the clock is set,
  an offset above the slew limit needs 3 seconds agreeing within 1 ms before it steps; single mislabelled
  seconds are dropped as outliers and the server announces itself unsynchronised while a step is pending.
  Steps under 4 s use the MAC's exact hardware add/subtract (leap seconds), larger ones read-add-write
  with interrupts off.
- **NTP receive:** every request gets the MAC hardware RX timestamp (`SO_TIMESTAMPING` cmsg; the cmsg
  buffer must be zeroed before `recvmsg`).
- **NTP transmit (basic mode):** at low request rates the network stack runs cold from flash, so a
  timestamp taken while building the reply is 100-300 us early. The fork's Ethernet driver calls
  `eth_stm32_tx_frame_hook` right before the DMA starts; the firmware writes the transmit timestamp there
  (plus a learnt ~4 us to the wire) and fixes the UDP checksum incrementally. The MAC's own TX timestamp
  of each reply calibrates that offset (`tx_corr`) and shows the residual (0.1-0.25 us RMS). Up to 4
  replies can wait for the hook (one may be held by ARP/ND). The `late` counter must grow with the
  basic-mode replies; if it stays 0 the hook is not linked in.
- **Interleaved mode** (RFC 9769): per client slot the last receive/transmit pair; the client gets the
  exact hardware transmit timestamp of the previous reply. Entries from before a clock step are void.
- **IPv6 source address:** replies leave from the address the request was sent to (`IPV6_RECVPKTINFO` in,
  `IPV6_PKTINFO` out). Without that, source selection may pick a SLAAC address and connected clients
  (chrony) or a NAT drop the reply.

## References and holdover

Order: GPS PPS (stratum 1, refid `GPS`) -> holdover (still stratum 1, growing root dispersion) -> NTP
fallback (stratum of the best upstream + 1, refid its address) -> unsynchronised (stratum 16, LI 3).

- **Temperature model** (`tempco.c`): the STM32's die temperature sensor once a second; every minute with
  at least 45 locked PPS (after 5 min of continuous lock) one sample (mean temperature, mean servo
  frequency). Quadratic in (T - 40 C), exponentially weighted least squares (3-day time constant, follows
  aging) with a ridge towards the model saved in flash every 4 h. The prediction error is measured on
  samples the model has not seen yet.
- **Holdover estimate:** |last phase error| plus sigma integrated over the time since the last PPS (it
  never decreases). Sigma = 2 x prediction RMS (at least 5 ppb; 200 ppb until 60 samples, i.e. ~17 min of
  holdover when untrained) plus half of the frequency change the model predicts since the last PPS (all of
  it outside the temperatures seen since boot): the die also warms with CPU load, the crystal does not.
  Stratum 1 while the estimate is under 200 us.
- **NTP fallback** (`upstream.c`): polls `ptbtime1/2/3.ptb.de` and `de.pool.ntp.org` (2 addresses) every
  64 s with hardware RX timestamps, keeps the minimum-delay sample of the last 8 per server and combines the
  servers by median. Each sample is used once (RFC 5905 clock-filter rule). While GPS is locked it only
  learns the upstream bias (path asymmetry, ~6 h average), which it subtracts when it steers. It sets the
  clock once if GPS never did, then steers the frequency and steps only above 128 ms; once the clock was
  set, a step over 1000 s needs at least 3 servers agreeing within 1 s. Samples measured before a clock
  step, and queries during which the clock was stepped, are dropped. When holdover ends the servers are
  polled at once.
- **Leap seconds:** from NAV-TIMELS (polled every 60 s); otherwise the majority LI of the upstream
  servers, accepted only on the last day of June or December. LI is announced during the last day; the
  firmware steps the clock at the second.

## Receiver (NEO-F10T)

- **Configuration in the module's RAM layer only**, at every boot, after a UART bridge session and when
  TIM-TP stops for 30 s: baud rate (searched if needed), time grid GPS (`TP_TIMEGRID_TP1=1`, TIM 3.02
  defaults to Galileo), cable delay 0, message outputs (TIM-TP, NAV-SAT, NAV-TIMEUTC, NAV-TIMELS,
  NAV-TIMETRUSTED, TIM-SVIN, MON-RF, SEC-SIG, SEC-OSNMA), unused NMEA sentences off, `GAL_USE_OSNMA=1`.
  It never writes the module's BBR or flash, never touches signal or constellation keys and never
  reconfigures the timepulse pin (SAFEBOOT_N, see the top-level README).
- **Survey-in, then fixed position:** at least 24 h and a 50 m limit (the F10T reports the spread of the
  single fixes, often tens of metres at a window, so a tight limit never completes). The result is stored
  in the board's flash and applied at boot, so timing works with a single satellite. The position is never
  published (not in JSON, metrics or logs).
- **Navigation database backup:** 20 min after lock and then every 4 h the firmware dumps UBX-MGA-DBD
  (~45 entries, ~3 KB) with its time into a scratch area. When the module runs without valid time and the
  board's clock is set, it sends the time (MGA-INI-TIME_UTC, +/-100 ms), the position and the entries,
  each acknowledged. Dumps older than 7 days or from the future are not used. Dumps are tied to the
  receiver firmware version (TIM 3.02 rejects 3.01 entries). TIM 3.01 sends no end marker after a dump;
  it ends after 3 s without entries.
- **OSNMA:** the receiver has no built-in keys and loses aided ones on a power cut, so the firmware sends
  the Merkle tree root and current public key whenever SEC-OSNMA reports them missing (every 5 min).
  OSNMA's time synchronisation check needs a trusted time from outside GNSS: the firmware sends its clock
  corrected by the median offset of at least 2 internet NTP servers (claimed accuracy 1 s), so a spoofed
  GNSS time the board has followed does not become the trusted time. Monitor only: the served time does
  not depend on it. The message layouts come from the u-blox X20 HPG 2.11 interface description (the F10
  documents lack them). When the GSC publishes a new Merkle tree (announced years ahead), update the
  constants in `gnss_osnma.c`; public key renewals arrive over the air.
- **UART bridge** (`uart_bridge.c`, TCP 2217): HMAC-SHA256 challenge-response with a 32-byte key compiled
  in from outside the repository; one session at a time; 5 failed logins lock it for 60 s. During a
  session the firmware keeps decoding the module's output but sends nothing itself.

## Flash

8 x 128 KiB sectors (single bank):

| Sector | Address | |
|---|---|---|
| 0 | 0x08000000 | MCUboot |
| 1-3 | 0x08020000 | slot 0 (384 KiB) |
| 4-6 | 0x08080000 | slot 1 (384 KiB) |
| 7 | 0x080E0000 | storage: RFC 7217 secret at offset 0, then an append-only log of 32-byte records (position, temperature model) |

The last sector of the **idle** slot holds a scratch area (ending before the MCUboot trailer): the
navigation database dump and the compaction journal. It is used only while the running image is confirmed
and the other slot's image ends well before it; an update erases it with the slot.

When the record log is full it is compacted power-fail safe: the live records are first written as a
journal (with a generation number) to the scratch area, then sector 7 is erased and rewritten, and a
"done" record closes the generation. At boot a journal newer than the last "done" record is replayed. If
the scratch area is unusable, compaction is postponed (forced only when the log is completely full).
Damaged records are skipped; a damaged RFC 7217 secret is regenerated (new IPv6 addresses).

## Watchdog and diagnostics

- IWDG 16 s, fed only while the servo, NTP, upstream, web, GNSS configuration, GNSS receive and
  temperature threads all report progress. The NTP heartbeat also stops after 15 min with neither an NTP
  request nor an upstream reply: the STM32 Ethernet driver cannot recover from DMA errors by itself.
- When a thread stalls, `/log` gets one dump of every thread: state, PC/LR, the object it waits for and
  that mutex's owner, and up to 10 code addresses from its stack (resolve with
  `addr2line -fipe build/ntp_server[_slot1_variant]/zephyr/zephyr.elf`, matching the running slot).
  Fatal errors log thread, PC and LR, then reboot.
- `/log` is a 16 KiB RAM ring outside DTCM (the STM32H7 startup zeroes DTCM), so it survives soft resets.
- HTTP serves one connection at a time and gives each client 5 s for its whole request. This needs
  `CONFIG_NET_CONTEXT_RCVTIMEO`/`SNDTIMEO`: without them Zephyr's socket timeouts silently do nothing.

## Configuration notes (`prj.conf`)

- `CONFIG_NET_MAX_CONN` counts all bound sockets, UDP included.
- `CONFIG_ZVFS_POLL_MAX` must cover the socket service (DNS resolver, mDNS); 3 silently broke both.
- RX pools of 64 packets / 256 buffers: a router's mDNS responder can send ~100 frames within 100 ms,
  which overflowed 32/128.
- IPv6 unicast address slots: 6 (link-local, SLAAC addresses, the optional service address).
- The system heap is needed by `getaddrinfo` (8 KiB).

## Tests

- `tests/storage_powercut/run.sh`: `storage.c` on a simulated STM32H7 flash, with a power cut at every
  flash step of compaction, migration and scratch writes. Expect `TOTAL BAD: 0`.
- `tests/pps_gate/replay.py`: replays a recorded power-cycle PPS sequence through the servo's step rule
  without and with the receiver-validity gate (2 bogus steps without, 0 with):
  `./replay.py log_powercycle2.txt tacc_incident.txt 1797836373`.
- `tools/rx_exhaust_repro.py`: mDNS-like bursts plus dashboard load against a board, for RX pool
  exhaustion.
