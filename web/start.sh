#!/bin/bash
set -euo pipefail

PROJ_DIR="$(cd "$(dirname "$0")/.." && pwd)"
OMNETPP_ROOT="${OMNETPP_ROOT:-$HOME/omnetpp-6.5.0}"
HOST="${HOST:-127.0.0.1}"
PORT="${PORT:-8088}"

PY="$OMNETPP_ROOT/.venv/bin/python"
if [ ! -x "$PY" ]; then
    PY="$(command -v python3)"
fi

echo "========================================================"
echo " TSN-HYD4 Lab · 四液压缸分布式同步控制仿真工作台"
echo " 前端工作台 : http://$HOST:$PORT"
echo " REST API   : http://$HOST:$PORT/docs"
echo " 独立离线页 : $PROJ_DIR/ui.html"
echo "========================================================"

cd "$PROJ_DIR/web/backend"
exec "$PY" -m uvicorn app:app --host "$HOST" --port "$PORT"
