#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Client for the ntp-nucleo network UART bridge (src/uart_bridge.c, TCP 2217).

Logs in with the shared key (HMAC-SHA256 challenge-response) and then offers the GPS
module's UART locally, as either:
  * a pseudo-terminal, linked at --link (default $XDG_RUNTIME_DIR/ntp-nucleo-gnss), for tools
    that want a serial port (ubxfwupdate, pyubx2, gpsd, minicom). Baud rate changes a tool
    makes on the pty (tcsetattr) are applied to the Nucleo's UART.
  * or --tcp PORT: a TCP listener on 127.0.0.1 (u-center "network connection", pyubx2 over
    socket); the baud rate stays as it is.

    ./uart_bridge.py                       # pty, prints its path
    ./uart_bridge.py --tcp 2101            # tcp://127.0.0.1:2101
    ./uart_bridge.py --baud 38400          # set the Nucleo's UART rate after login

Key: ~/.config/ntp-nucleo/uart-bridge.key (32 bytes, the one the firmware was built with).
Only one session at a time; while it runs, the firmware leaves the module alone, and after
it the module is configured again (115200 baud, outputs, fixed position).
"""
import argparse, hashlib, hmac, os, select, socket, struct, sys, termios, time, tty

CTX = b"ntp-nucleo uart-bridge v1"
SPEEDS = {getattr(termios, n): int(n[1:]) for n in dir(termios)
          if n.startswith("B") and n[1:].isdigit()}


def login(host, port, key):
    s = socket.create_connection((host, port), timeout=10)
    f = s.makefile("rb")
    hello = f.readline().decode(errors="replace").split()
    if len(hello) != 3 or hello[0] != "NTPN-UART" or hello[1] != "1":
        sys.exit(f"unexpected greeting: {' '.join(hello)!r}")
    mac = hmac.new(key, CTX + bytes.fromhex(hello[2]), hashlib.sha256).hexdigest()
    s.sendall(f"AUTH {mac}\n".encode())
    ans = f.readline().decode(errors="replace").strip()
    if not ans.startswith("OK "):
        sys.exit(f"login refused: {ans or 'connection closed'}")
    s.settimeout(None)
    return s, int(ans.split()[1])


class Link:
    """Escaping: 0xFF doubled; FF 01 <be32> sets the baud rate, FF 02 <be32> answers it."""

    def __init__(self, sock):
        self.s = sock
        self.st = 0
        self.arg = b""
        self.arg_ff = False
        self.baud_reply = None

    def send_data(self, data):
        self.s.sendall(data.replace(b"\xff", b"\xff\xff"))

    def set_baud(self, baud):
        self.s.sendall(b"\xff\x01" + struct.pack(">I", baud).replace(b"\xff", b"\xff\xff"))

    def feed(self, data):
        out = bytearray()
        for c in data:
            if self.st == 0:
                if c == 0xFF:
                    self.st = 1
                else:
                    out.append(c)
            elif self.st == 1:
                if c == 0xFF:
                    out.append(0xFF)
                    self.st = 0
                elif c == 0x02:
                    self.st, self.arg, self.arg_ff = 2, b"", False
                else:
                    self.st = 0
            else:
                if c == 0xFF and not self.arg_ff:
                    self.arg_ff = True
                    continue
                self.arg_ff = False
                self.arg += bytes([c])
                if len(self.arg) == 4:
                    self.baud_reply = struct.unpack(">I", self.arg)[0]
                    print(f"bridge: UART now {self.baud_reply or 'UNCHANGED (rate refused)'}",
                          file=sys.stderr)
                    self.st = 0
        return bytes(out)


def run_pty(link, baud, path):
    master, slave = os.openpty()
    os.set_blocking(master, False)  # nobody reading the pty must not stall the link
    tty.setraw(slave)
    attrs = termios.tcgetattr(slave)
    sp = next((k for k, v in SPEEDS.items() if v == baud), termios.B115200)
    attrs[4] = attrs[5] = sp
    termios.tcsetattr(slave, termios.TCSANOW, attrs)
    name = os.ttyname(slave)
    if path:
        try:
            os.unlink(path)
        except FileNotFoundError:
            pass
        os.symlink(name, path)
    print(f"bridge: {name}" + (f" (also {path})" if path else "") + f", {baud} baud", file=sys.stderr)
    last = baud
    try:
        while True:
            r, _, _ = select.select([master, link.s], [], [], 0.1)
            if link.s in r:
                d = link.s.recv(4096)
                if not d:
                    print("bridge: connection closed by the Nucleo", file=sys.stderr)
                    return
                d = link.feed(d)
                try:
                    os.write(master, d)
                except BlockingIOError:
                    pass  # pty buffer full (no tool reading): drop, like a real UART
            if master in r:
                try:
                    d = os.read(master, 4096)
                except (BlockingIOError, OSError):
                    d = b""
                if d:
                    link.send_data(d)
            cur = SPEEDS.get(termios.tcgetattr(slave)[5], last)
            if cur != last and cur > 0:  # a tool changed the rate on the pty
                link.set_baud(cur)
                last = cur
    finally:
        if path and os.path.islink(path):
            os.unlink(path)


def run_tcp(link, port):
    ls = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    ls.bind(("127.0.0.1", port))
    ls.listen(1)
    print(f"bridge: tcp://127.0.0.1:{port}", file=sys.stderr)
    c = None
    while True:
        rl = [ls, link.s] + ([c] if c else [])
        r, _, _ = select.select(rl, [], [])
        if ls in r:
            n, _ = ls.accept()
            if c:
                n.close()  # one local client
            else:
                c = n
                print("bridge: local client connected", file=sys.stderr)
        if link.s in r:
            d = link.s.recv(4096)
            if not d:
                print("bridge: connection closed by the Nucleo", file=sys.stderr)
                return
            d = link.feed(d)
            if c and d:
                try:
                    c.sendall(d)
                except OSError:
                    c.close()
                    c = None
        if c and c in r:
            d = c.recv(4096)
            if d:
                link.send_data(d)
            else:
                c.close()
                c = None
                print("bridge: local client gone", file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=os.environ.get("NTP_NUCLEO_HOST", "ntp-nucleo.local"))
    ap.add_argument("--port", type=int, default=2217)
    ap.add_argument("--key", default=os.path.expanduser("~/.config/ntp-nucleo/uart-bridge.key"))
    ap.add_argument("--tcp", type=int, metavar="PORT", help="local TCP port instead of a pty")
    ap.add_argument("--link", default=os.path.join(os.environ.get("XDG_RUNTIME_DIR", "/tmp"),
                                                    "ntp-nucleo-gnss"))
    ap.add_argument("--baud", type=int, help="set the Nucleo's UART rate after login")
    a = ap.parse_args()
    key = open(a.key, "rb").read()
    if len(key) != 32:
        sys.exit(f"{a.key}: expected 32 bytes")
    sock, baud = login(a.host, a.port, key)
    link = Link(sock)
    print(f"bridge: logged in to {a.host}:{a.port}, UART at {baud} baud", file=sys.stderr)
    if a.baud and a.baud != baud:
        link.set_baud(a.baud)
        baud = a.baud
    try:
        if a.tcp:
            run_tcp(link, a.tcp)
        else:
            run_pty(link, baud, a.link)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()


if __name__ == "__main__":
    main()
