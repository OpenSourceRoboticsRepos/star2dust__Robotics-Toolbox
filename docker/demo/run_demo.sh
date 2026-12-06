#!/bin/bash
# Headless demo: Part B = paper's algorithm (Liao Wu's code), Part C = repo wrappers.
cd /rtb
echo "[demo] Octave $(octave-cli --version | head -1)"
echo "[demo] ===== Part B: POE -> D-H (Wu, Crawford, Roberts, RA-L 2017) ====="
octave-cli --norc --eval "run('/rtb/docker/demo/wu_demo.m')" 2>&1
B=$(cat /tmp/wu_demo_status 2>/dev/null || echo 0)
echo "[demo] ===== Part C: repository wrappers (rvcdlcs dh2poe/poe2dh, rvctools) ====="
octave-cli --norc --eval "run('/rtb/docker/demo/repo_demo.m')" 2>&1
C=$(cat /tmp/repo_demo_status 2>/dev/null || echo 0)
echo "[demo] Part B (paper algorithm) status=$B ; Part C (repo wrappers) status=$C"
if [ "$B" = "1" ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
