#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Reproduce RX pool exhaustion on the board: unicast mDNS-like bursts to BOARD:5353
(only the board receives them) while 3 threads fetch HTTP like the dashboard.
Usage: rx_exhaust_repro.py BOARD_IP ROUNDS BURST GAP_S"""
import socket, struct, sys, threading, time, urllib.request
B = sys.argv[1]
rounds, burst, gap = int(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4])

def query():
    """Questions for the board's own records: it has to build and send answers (legacy
    unicast: the source port is not 5353, so the answers come back to us, not the LAN)."""
    def name(*labels):
        return b"".join(bytes([len(l)]) + l for l in labels) + b"\0"
    qs = name(b"_ntp", b"_udp", b"local") + struct.pack("!HH", 12, 0x8001)  # QU: unicast answer
    qs += name(b"ntp-nucleo", b"local") + struct.pack("!HH", 1, 0x8001)
    qs += name(b"ntp-nucleo", b"local") + struct.pack("!HH", 28, 0x8001)
    return struct.pack("!HHHHHH", 0, 0, 3, 0, 0, 0) + qs

pkt = query()
stop = False
stats = {"ok": 0, "fail": 0, "slow": 0}

def http(path):
    while not stop:
        t = time.time()
        try:
            urllib.request.urlopen(f"http://{B}{path}", timeout=10).read()
            stats["ok"] += 1
            if time.time() - t > 5:
                stats["slow"] += 1
        except Exception:
            stats["fail"] += 1
            time.sleep(0.5)
        time.sleep(0.3)

def rude():
    """Browser-like misbehaviour: idle preconnects, resets mid-response, slow readers."""
    import random
    while not stop:
        k = random.random()
        c = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        c.settimeout(10)
        try:
            if k < 0.3:
                c.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2048)
            c.connect((B, 80))
            if k < 0.3:      # slow reader: tiny window, read a little at a time
                c.sendall(b"GET /history.json HTTP/1.1\r\nHost: x\r\n\r\n")
                for _ in range(20):
                    if not c.recv(256):
                        break
                    time.sleep(0.2)
            elif k < 0.6:    # reset in the middle of a big response
                c.sendall(b"GET /metrics HTTP/1.1\r\nHost: x\r\n\r\n")
                c.recv(1000)
                c.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
            elif k < 0.8:    # idle preconnect, closed later
                time.sleep(random.uniform(0.5, 3))
            else:            # request, then reset before reading anything
                c.sendall(b"GET /history.json HTTP/1.1\r\nHost: x\r\n\r\n")
                c.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
            stats["rude"] = stats.get("rude", 0) + 1
        except Exception:
            stats["rude_fail"] = stats.get("rude_fail", 0) + 1
        finally:
            c.close()
        time.sleep(0.1)

ths = [threading.Thread(target=http, args=(p,), daemon=True) for p in ("/history.json", "/status.json", "/metrics")]
ths += [threading.Thread(target=rude, daemon=True) for _ in range(2)]
for t in ths:
    t.start()
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
s.bind(("", 5353 if "--mdnsport" in sys.argv else 0))
s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 << 20)
print(f"packet {len(pkt)} bytes, {rounds} rounds x {burst}, gap {gap} s", flush=True)
for r in range(rounds):
    for _ in range(burst):
        s.sendto(pkt, (B, 5353))
    time.sleep(gap)
    if r % 10 == 9:
        print(f"round {r+1}: http {stats}", flush=True)
stop = True
s.setblocking(False)
ans = 0
try:
    while True:
        s.recv(2000); ans += 1
except BlockingIOError:
    pass
print("mDNS answers received:", ans, flush=True)
time.sleep(1)
print("done:", stats, flush=True)
