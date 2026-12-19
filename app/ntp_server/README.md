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
