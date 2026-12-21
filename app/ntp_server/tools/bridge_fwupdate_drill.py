#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Drill for a receiver firmware update over the network UART bridge, without updating.

Runs everything a firmware update tool needs from the link, and nothing that writes the
module's flash:
  1. log in via uart_bridge.py (pty), poll MON-VER at 115200
  2. switch module (CFG-VALSET, RAM layer only) and pty (tcsetattr, as ubxfwupdate does)
     to the high baud rate, poll MON-VER again
  3. bulk transfer: N read-only CFG-VALGET polls with 64 keys each (~270 B to the module,
     ~540 B back), a few in flight, every answer checked (checksum, content)
  4. back to 115200 (RAM), MON-VER, end the session; the firmware reconfigures the module

Standard library only.
"""
import argparse
import os
import select
import struct
import subprocess
import sys
import termios
import time

HERE = os.path.dirname(os.path.abspath(__file__))
K_BAUD = 0x40520001  # CFG-UART1-BAUDRATE


def ubx(cls, mid, payload=b""):
    body = bytes([cls, mid]) + struct.pack("<H", len(payload)) + payload
    a = b = 0
    for c in body:
        a = (a + c) & 0xFF
        b = (b + a) & 0xFF
    return b"\xb5\x62" + body + bytes([a, b])


class Rx:
    """UBX frame parser over a non-blocking fd; skips NMEA and noise, counts bad checksums."""

    def __init__(self, fd):
        self.fd, self.buf, self.bad, self.bytes = fd, bytearray(), 0, 0

    def frames(self, timeout):
        r, _, _ = select.select([self.fd], [], [], timeout)
        if r:
            try:
                d = os.read(self.fd, 65536)
            except BlockingIOError:
                d = b""
            self.bytes += len(d)
            self.buf += d
        out = []
        while True:
            i = self.buf.find(b"\xb5\x62")
            if i < 0:
                del self.buf[:-1]
                break
            del self.buf[:i]
            if len(self.buf) < 6:
                break
            n = struct.unpack_from("<H", self.buf, 4)[0]
            if n > 4096:
                del self.buf[:2]
                continue
            if len(self.buf) < 8 + n:
                break
            f = bytes(self.buf[: 8 + n])
            a = b = 0
            for c in f[2:-2]:
                a = (a + c) & 0xFF
                b = (b + a) & 0xFF
            if f[-2:] == bytes([a, b]):
                out.append((f[2], f[3], f[6:-2]))
                del self.buf[: 8 + n]
            else:
                self.bad += 1
                del self.buf[:2]
        return out


def wait_for(rx, cls, mid, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        for c, m, p in rx.frames(0.05):
            if (c, m) == (cls, mid):
                return p
    return None


def mon_ver(fd, rx, tries=3):
    for _ in range(tries):
        os.write(fd, ubx(0x0A, 0x04))
        p = wait_for(rx, 0x0A, 0x04, 1.5)
        if p:
            return p[:30].split(b"\0")[0].decode(), [
                p[40 + 30 * i: 70 + 30 * i].split(b"\0")[0].decode() for i in range((len(p) - 40) // 30)]
    return None


def set_speed(fd, baud):
    a = termios.tcgetattr(fd)
    sp = getattr(termios, f"B{baud}")
    a[4] = a[5] = sp
    termios.tcsetattr(fd, termios.TCSANOW, a)


def valset_baud(fd, baud):
    os.write(fd, ubx(0x06, 0x8A, struct.pack("<BBH", 0, 0x01, 0) + struct.pack("<II", K_BAUD, baud)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--polls", type=int, default=2000)
    ap.add_argument("--window", type=int, default=3)
    args = ap.parse_args()

    link = os.path.join(os.environ.get("XDG_RUNTIME_DIR", "/tmp"), "ntp-nucleo-gnss-drill")
    if os.path.islink(link):
        os.unlink(link)  # stale link of an earlier run
    br = subprocess.Popen([sys.executable, os.path.join(HERE, "uart_bridge.py"), "--link", link],
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    ok = True
    try:
        for _ in range(100):
            if os.path.exists(link):
                break
            time.sleep(0.1)
        else:
            print("bridge client did not come up:", br.stdout.read() if br.poll() is not None else "")
            return 1
        fd = os.open(link, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        a = termios.tcgetattr(fd)
        a[3] &= ~(termios.ICANON | termios.ECHO | termios.ISIG)
        a[0] = a[1] = 0
        termios.tcsetattr(fd, termios.TCSANOW, a)
        set_speed(fd, 115200)
        rx = Rx(fd)

        t = time.monotonic()
        v = mon_ver(fd, rx)
        print(f"1. 115200: MON-VER {v} ({time.monotonic() - t:.2f} s)")
        if not v:
            return 1

        valset_baud(fd, args.baud)
        time.sleep(0.2)
        set_speed(fd, args.baud)
        time.sleep(0.3)
        rx.frames(0.1)
        v = mon_ver(fd, rx, 5)
        print(f"2. {args.baud}: MON-VER {v}")
        if not v:
            ok = False
            raise SystemExit

        keys = struct.pack("<BBH", 0, 0, 0) + struct.pack("<I", K_BAUD) * 64
        req = ubx(0x06, 0x8B, keys)
        good = lost = wrong = 0
        sent = inflight = 0
        rx.bad = 0
        b0 = rx.bytes
        t0 = time.monotonic()
        last = t0
        while (sent < args.polls or inflight) and time.monotonic() - last < 3:
            while inflight < args.window and sent < args.polls:
                os.write(fd, req)
                sent += 1
                inflight += 1
            for c, m, p in rx.frames(0.2):
                if (c, m) == (0x06, 0x8B):
                    inflight -= 1
                    last = time.monotonic()
                    exp = struct.pack("<II", K_BAUD, args.baud)
                    if len(p) == 4 + 64 * 8 and p[4:] == exp * 64:
                        good += 1
                    else:
                        wrong += 1
                elif (c, m) == (0x05, 0x00):  # NAK
                    inflight -= 1
                    wrong += 1
        lost = sent - good - wrong
        dt = time.monotonic() - t0
        to_mod = sent * len(req)
        from_mod = rx.bytes - b0
        print(f"3. bulk: {sent} polls, {good} correct, {wrong} wrong/NAK, {lost} unanswered, "
              f"{rx.bad} bad checksums; {to_mod / 1024:.0f} KiB to the module, "
              f"{from_mod / 1024:.0f} KiB back in {dt:.1f} s "
              f"({(to_mod + from_mod) / dt / 1024:.1f} KiB/s total)")
        ok = good == sent and rx.bad == 0

        valset_baud(fd, 115200)
        time.sleep(0.2)
        set_speed(fd, 115200)
        time.sleep(0.3)
        rx.frames(0.1)
        v = mon_ver(fd, rx, 5)
        print(f"4. back at 115200: MON-VER {v}")
        os.close(fd)
    finally:
        br.terminate()
        try:
            out = br.communicate(timeout=10)[0]
        except subprocess.TimeoutExpired:
            br.kill()
            out = br.communicate()[0]
        print("bridge client:", " | ".join(l for l in out.splitlines() if l.strip())[-600:])
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
