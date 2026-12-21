# Development notes and incidents

What went wrong on the way and what was learnt from it, newest first. The fixes are in the code; this
file keeps the reasons.

## Receiver firmware TIM 3.02 (December 2026)

- **No PPS for 16 minutes after the update:** TIM 3.02 defaults the timepulse to the Galileo time grid.
  With only GPS tracked there is no pulse at all. The firmware now sets `TP_TIMEGRID_TP1=1` (GPS).
- **Update procedure:** `ubxfwupdate` (u-blox, Linux build) through the UART bridge pty. After the
  safeboot command the ROM loader answers at 9600 baud, not at the configured rate. The update needs
  `--no-fis 1`: the receiver rejects the flash description from u-center's `flash.xml` ("FIS not accepted
  by receiver", then erase retries); others have reported the same. After the update the module's flash
  settings are at factory defaults (UART1 38400; the firmware recovers the baud rate) and the stored
  navigation database is incompatible.
- **Galileo and BeiDou gone, then Galileo back:** after updating a module shipped with TIM 3.01, it
  tracked only GPS and SBAS. Configuration (all keys at defaults), RF front end (MON-SPAN, IF settings)
  and missing almanac (a Galileo almanac injected with MGA-GAL-ALM is accepted but never shows up in
  NAV-ORB) were ruled out. About 8 hours after the cold start Galileo appeared and was used (receiver time
  accuracy 66 ns instead of about 4.4 us with GPS only); a hardware reset (CFG-RST 0x0000) two hours
  earlier may or may not have helped. BeiDou is still missing; open with u-blox. Lesson: give the receiver
  a day after a firmware update before calling a constellation broken.

## Wrong time after a receiver power cycle (December 2026)

The board restored the receiver's navigation database including the time (+/-100 ms). Before the receiver
had GNSS time it emitted pulses up to +/-0.5 s off. The step rule ("3 consistent seconds") was fooled
twice (-171.8 ms, +117.9 ms), and the NTP fallback, combining samples measured before the first step,
stepped by -290.8 ms. For about 2 minutes the served time was off by up to ~0.3 s, and the LAN router
followed.

Fixes: a pulse is used only while the receiver reports valid UTC with tAcc below 100 us; upstream samples
from before a clock step are dropped, and a query during which the clock was stepped is discarded.
`tests/pps_gate/replay.py` replays the recorded sequence: 2 steps without the gate, 0 with it.

## Web thread hang (December 2026)

Once the web thread hung for 71 s and the watchdog reset the board. Cause: the socket timeouts were
compiled out (`CONFIG_NET_CONTEXT_RCVTIMEO`/`SNDTIMEO` off; `setsockopt` failed silently), so `recv()`
waited forever on a connection that never sent its request. A dropped frame during an mDNS storm was
enough, and so was any LAN host opening an idle connection. Now each client gets 5 s for its whole request,
the receive waits through `poll()`, and the listening sockets are non-blocking.

## RX buffer exhaustion (December 2026)

Bursts of "Failed to obtain RX buffer": the LAN router's mDNS responder sent about 90 frames within
100 ms every ~10 s, and the board, an mDNS responder itself, receives them all. 32 RX packets / 128
buffers overflowed; now 64/256, with pool levels in the metrics.

Same period: the router advertised MTU 1492 in IPv6 router advertisements, Zephyr applied it to the whole
interface, and the STM32 driver sized RX buffers by the MTU, so every 1500-byte IPv4 frame was dropped.
The fork's driver now sizes RX buffers by the received frame. Test: `ping -s 1472 -M do <board>` must
answer.

## IPv6 replies from the wrong address (December 2026)

For about a day the board answered IPv6 NTP requests to its service address from a SLAAC address (Zephyr's
source-address selection, once SLAAC had added a second address). Connected sockets (chrony) and NAT drop
such replies; IPv4 and unconnected test clients were fine, and the check right after the update ran
before SLAAC had added its address. Fix: `IPV6_RECVPKTINFO` in, `IPV6_PKTINFO` out; the counter `no_dst`
must stay 0.

## NTP fallback served a wrong date (December 2026)

After an update the GPS had no fix, so the NTP fallback set the clock (correctly), then stepped it again
by +1.8e9 s on every poll. After a step the sample count was reset but not the ring index, so the
minimum-delay search saw a pre-step sample (offset = a whole epoch) as fresh. The bug was old, hidden
while GPS always set the clock first. For about 8 minutes the board answered stratum 2 with dates in 2004
and 2083; the chrony clients that were checked rejected it. Fix: the search covers only the newest
samples, the index resets with the count, and once the clock has been set a further step over 1000 s
needs 3 upstream servers agreeing within 1 s.

## Reviews

Three independent code reviews found, among other things:

- **Basic-mode transmit timestamps 150-270 us early:** the PTP clock was read before `sendto()`, and the
  network stack runs cold from flash at low request rates. Now stamped in the Ethernet driver right before
  the DMA (~0.2 us RMS).
- Leap seconds taken from the receiver (NAV-TIMELS) instead of only the upstream majority, with an exact
  hardware step.
- The NTP fallback re-applied the same minimum-delay sample for up to 8 polls; now each sample is used once.
- The watchdog did not cover a dead network; the STM32 Ethernet driver cannot recover from DMA errors.
- Per-client NTP rate limit, per-client interleaved state (O(1), 6 KB less RAM), ARP table 2 -> 16,
  HTTP time limit, a header check on the one state-changing request, NTP era handling for 2036.

## Bring-up (December 2026)

- System workqueue stack overflow from the RFC 7217 HMAC; fatal errors now reboot at once.
- `CONFIG_ZVFS_POLL_MAX=3` silently broke the socket service (DNS resolver, mDNS).
- No system heap made `getaddrinfo` fail with `EAI_MEMORY`.
- cmsg buffers must be zeroed before `recvmsg`: Zephyr puts the cmsg in the first slot with
  `cmsg_len` 0, stack garbage there gave `MSG_CTRUNC` and no hardware RX timestamp.
- Two IPv6 unicast address slots are too few (link-local, SLAAC, service address).
- `/log` first lived in DTCM, which the STM32H7 startup zeroes at every boot.
- The receiver had been left in an 8-day survey by its previous host (spread 30 m, probably two antenna
  spots mixed); survey limits are now 24 h and 50 m.
- qErr correction gains under 1 ns at a window: weak signals dominate the ~20 ns RMS noise, not
  quantisation.
