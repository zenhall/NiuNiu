#!/usr/bin/env bash
# Native tests of the NiuNiu firmware (no board): the pure-logic sources compiled with the system C++ compiler, then the
# host tool's run-log decoder against frames the firmware's own structs wrote, then the phone page against a mock board.
#
#   bash firmware/test/run_native.sh
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FW="$(dirname "$HERE")"
ROOT="$(dirname "$FW")"
OUT="${TMPDIR:-/tmp}/niuniu_native_test"
FRAMES="${TMPDIR:-/tmp}/niuniu_frames.bin"
c++ -std=c++14 -O1 -Wall -Wextra -Wno-unused-parameter \
  -I "$FW/src" -I "$HERE" \
  "$HERE/test_main.cpp" \
  "$FW/src/niu_calib.cpp" "$FW/src/niu_policy.cpp" "$FW/src/niu_policy_data.cpp" "$FW/src/niu_control.cpp" "$FW/src/niu_sweep.cpp" \
  "$FW/src/drivers/em3.cpp" \
  -o "$OUT"
NIU_FRAMES_OUT="$FRAMES" NIU_KICK_VECTORS="$ROOT/sim/results/kick_vectors.json" "$OUT"
PY="${PYTHON:-$ROOT/.venv/bin/python}"
if [ -x "$PY" ]; then
  "$PY" "$ROOT/tools/test_niuniu_tool.py" "$FRAMES"
else
  echo "(.venv missing: host decoder test skipped)"
fi
# The phone page: its script syntax (node, if installed), and the mock board's rules incl. which /cmd lines need the
# token (standard library only).
python3 -I "$ROOT/tools/test_niuniu_web.py"
