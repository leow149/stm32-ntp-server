#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Host test: storage.c on a simulated STM32H7 flash, power cut at every flash step.
# Expect "TOTAL BAD: 0".
set -eu
cd "$(dirname "$0")"
gcc -O1 -w -I. -I../../src -o /tmp/storage_powercut_sim sim.c
/tmp/storage_powercut_sim | grep -v '^  cut at' || true
