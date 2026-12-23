#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Host test: /status.json must stay valid JSON with every counter at any size up to its maximum.
# Expect "OK". WEBBUF=file tests another version of webbuf.c.
set -eu
cd "$(dirname "$0")"
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
gcc -O1 -g -fsanitize=address,undefined -Wall -Wformat -I. -I../../src -o "$T/sim" \
	sim.c ../../src/status.c "${WEBBUF:-../../src/webbuf.c}" -lm
for v in 0 99999 100000 170000 9999999 max; do
	"$T/sim" "$v" > "$T/out.json" || { echo "$v: writer reported an error"; exit 1; }
	python3 -c '
import json, sys
s = open(sys.argv[2]).read()
try:
    d = json.loads(s)
except ValueError as e:
    sys.exit("%s: INVALID JSON: %s" % (sys.argv[1], e))
assert len(d["gnss"]["sv"]) == 48 and len(d["clients"]) == 32 and len(d["upstream"]) == 6
if sys.argv[1] == "max":
    assert d["gnss"]["rx"]["nav_timeutc"] == d["ntp"]["no_dst"] == 2**32 - 1
print("%s: valid, %d bytes" % (sys.argv[1], len(s)))' "$v" "$T/out.json"
done
echo OK
