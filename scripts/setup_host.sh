#!/usr/bin/env bash
# 建 .venv 并安装全部依赖：仿真、训练、上位机工具、固件编译（Python 3.11）。
#   bash scripts/setup_host.sh
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
PY="${PYTHON:-python3.11}"
command -v "$PY" >/dev/null || { echo "需要 Python 3.11（找不到 $PY；可用 PYTHON=/path/to/python3.11 指定）" >&2; exit 1; }
[ -x .venv/bin/python ] || "$PY" -m venv .venv
.venv/bin/python -m pip install -U pip
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -c "import mujoco, numpy, torch, serial, PIL; print('ok: mujoco', mujoco.__version__, 'torch', torch.__version__)"
