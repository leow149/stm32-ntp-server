#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Run a u-blox host tool (e.g. ubxfwupdate -p STDIO) against the GPS module, read-only.

The tool's stdin/stdout are connected to the module via the network UART bridge
(uart_bridge.py, pty), through a gate:
  * module -> tool: everything passes.
  * tool -> module: only whitelisted UBX frames pass (by default the MON-VER poll, exact
    bytes). Everything else (other UBX frames, raw bytes such as training sequences or
    autobaud patterns) is dropped and logged. Nothing can change the module's state.

    ./ubx_readonly_gate.py --log gate.log --listen 2102 -- ./ubxfwupdate_64 -p 127.0.0.1:2102 ...

With --listen the tool talks to the gate over TCP on 127.0.0.1 (ubxfwupdate's STDIO mode
buffers its output and stalls); without it, over the tool's stdin/stdout.
"""
import argparse
import os
import select
import socket
import subprocess
import sys
import termios
import time

HERE = os.path.dirname(os.path.abspath(__file__))
# exact frames allowed towards the module
ALLOW = {
    bytes.fromhex("b5620a0400000e34"): "MON-VER poll",
    bytes.fromhex("b5620a36000040ca"): "MON-COMMS poll",
}
# --allow-rom-crc: ubxfwupdate's "ROM CRC Poll" (UBX 09 25, empty payload: a poll)
ROM_CRC_POLL = bytes.fromhex("b562092500002e93")


def ubx_name(f):
    return f"UBX {f[2]:02x} {f[3]:02x} len {len(f) - 8}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", required=True)
    ap.add_argument("--timeout", type=float, default=120)
    ap.add_argument("--listen", type=int, help="TCP port on 127.0.0.1 for the tool")
    ap.add_argument("--allow-rom-crc", action="store_true",
                    help="also pass the ROM CRC poll (UBX 09 25, empty payload)")
    ap.add_argument("--pty", action="store_true",
                    help="give the tool a pty of the gate's own ({PTY} in the command)")
    ap.add_argument("cmd", nargs=argparse.REMAINDER)
    a = ap.parse_args()
    cmd = a.cmd[1:] if a.cmd[:1] == ["--"] else a.cmd
    if a.allow_rom_crc:
        ALLOW[ROM_CRC_POLL] = "ROM CRC poll"
    log = open(a.log, "w")
    t0 = time.monotonic()

    def L(msg):
        log.write(f"{time.monotonic() - t0:8.3f} {msg}\n")
        log.flush()

    link = os.path.join(os.environ.get("XDG_RUNTIME_DIR", "/tmp"), "ntp-nucleo-gnss-gate")
    if os.path.islink(link):
        os.unlink(link)  # stale link of an earlier run
    br = subprocess.Popen([sys.executable, os.path.join(HERE, "uart_bridge.py"), "--link", link],
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    tool = None
    try:
        for _ in range(100):
            if os.path.exists(link):
                break
            time.sleep(0.1)
        else:
            print("bridge did not come up")
            return 1
        fd = os.open(link, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        t = termios.tcgetattr(fd)
        t[0] = t[1] = 0
        t[3] &= ~(termios.ICANON | termios.ECHO | termios.ISIG)
        t[4] = t[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, t)
        L("gate up, module at 115200; running: " + " ".join(cmd))
        if a.pty:
            m, sl = os.openpty()
            name = os.ttyname(sl)
            tt = termios.tcgetattr(sl)
            tt[0] = tt[1] = 0
            tt[3] &= ~(termios.ICANON | termios.ECHO | termios.ISIG)
            termios.tcsetattr(sl, termios.TCSANOW, tt)
            cmd = [c.replace("{PTY}", name) for c in cmd]
            os.set_blocking(m, False)
            tool = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, bufsize=0)
            terr = tool.stdout.fileno()
            os.set_blocking(terr, False)
            tin = tout = m
            L(f"tool port: {name}")
        elif a.listen:
            ls = socket.socket()
            ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            ls.bind(("127.0.0.1", a.listen))
            ls.listen(1)
            tool = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, bufsize=0)
            terr = tool.stdout.fileno()
            os.set_blocking(terr, False)
            ls.settimeout(20)
            conn, _ = ls.accept()
            ls.close()
            conn.setblocking(False)
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            tin = tout = conn.fileno()
            L("tool connected over TCP")
        else:
            tool = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE, bufsize=0)
            tin, tout, terr = tool.stdin.fileno(), tool.stdout.fileno(), tool.stderr.fileno()
            os.set_blocking(tout, False)
            os.set_blocking(terr, False)
        buf = bytearray()
        dropped = passed = 0
        to_tool = 0
        open_fds = {tout, terr}
        exited = None
        while time.monotonic() - t0 < a.timeout and open_fds:
            if tool.poll() is not None:
                exited = exited or time.monotonic()
                if time.monotonic() - exited > 1.0:
                    break
            r, _, _ = select.select([fd] + list(open_fds), [], [], 0.2)
            if fd in r:
                try:
                    d = os.read(fd, 65536)
                except BlockingIOError:
                    d = b""
                if d:
                    to_tool += len(d)
                    try:
                        os.write(tin, d)
                    except (BrokenPipeError, BlockingIOError, ConnectionResetError):
                        pass
            if terr in r:
                try:
                    d = os.read(terr, 65536)
                except BlockingIOError:
                    d = None
                if d is None:
                    pass
                elif not d:
                    open_fds.discard(terr)
                else:
                    for line in d.decode(errors="replace").splitlines():
                        L("tool stderr: " + line)
            if tout in r and tout != terr:
                try:
                    d = os.read(tout, 65536)
                except BlockingIOError:
                    continue
                if not d:
                    open_fds.discard(tout)
                    continue
                buf += d
                # split into UBX frames; anything else is raw and dropped
                while buf:
                    i = buf.find(b"\xb5\x62")
                    if i != 0:
                        raw = bytes(buf if i < 0 else buf[:i])
                        if i < 0 and buf[-1:] == b"\xb5":
                            raw = bytes(buf[:-1])
                            del buf[:-1]
                        else:
                            del buf[: len(raw)]
                        if raw:
                            dropped += 1
                            L(f"DROPPED raw {len(raw)} bytes: {raw[:48].hex()}")
                        if i < 0:
                            break
                        continue
                    if len(buf) < 6:
                        break
                    n = buf[4] | buf[5] << 8
                    if len(buf) < 8 + n:
                        break
                    f = bytes(buf[: 8 + n])
                    del buf[: 8 + n]
                    if f in ALLOW:
                        os.write(fd, f)
                        passed += 1
                        L(f"passed {ALLOW[f]}")
                    else:
                        dropped += 1
                        L(f"DROPPED {ubx_name(f)}: {f[:48].hex()}")
        rc = tool.poll()
        L(f"end: tool exit {rc}, {passed} frames passed, {dropped} dropped, "
          f"{to_tool} bytes module->tool")
        print(f"tool exit {rc}; {passed} frames passed to the module, {dropped} dropped; log {a.log}")
    finally:
        if tool and tool.poll() is None:
            tool.kill()
        br.terminate()
        try:
            br.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            br.kill()
    return 0


if __name__ == "__main__":
    sys.exit(main())
