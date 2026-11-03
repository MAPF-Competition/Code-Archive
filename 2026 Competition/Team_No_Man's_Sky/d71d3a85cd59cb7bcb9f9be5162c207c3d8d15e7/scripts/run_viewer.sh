#!/usr/bin/env bash
#
# One-shot viewer launcher.
#
# Usage:
#   scripts/run_viewer.sh <out.json> <map.map> [--port 8766] [--max-ticks N]
#
# Steps:
#   1) Precompute positions.bin + meta.json into logs/viewer_data/.
#   2) Start Range-aware HTTP server.
#   3) Open viewer_lazy.html in default browser.
#
# Stop server with Ctrl-C.

set -euo pipefail

if [ "$#" -lt 2 ]; then
  echo "usage: $0 <out.json> <map.map> [--port 8766] [--max-ticks N]" >&2
  exit 2
fi

OUT_JSON="$1"; shift
MAP_FILE="$1"; shift
PORT=8766
MAX_TICKS=10000

while [ "$#" -gt 0 ]; do
  case "$1" in
    --port) PORT="$2"; shift 2;;
    --max-ticks) MAX_TICKS="$2"; shift 2;;
    *) echo "unknown arg: $1" >&2; exit 2;;
  esac
done

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DATA_DIR="$ROOT/logs/viewer_data"
mkdir -p "$DATA_DIR"

# Symlink viewer_lazy.html if не существует.
if [ ! -e "$DATA_DIR/viewer_lazy.html" ]; then
  ln -s ../../scripts/viewer_lazy.html "$DATA_DIR/viewer_lazy.html"
fi

# Precompute positions.bin. Кэш валиден ТОЛЬКО если:
#   (a) positions.bin + meta.json существуют,
#   (b) meta.json.sourceJson == requested out.json (realpath),
#   (c) requested out.json не новее positions.bin.
ABS_OUT="$(python3 -c "import os,sys; print(os.path.realpath(sys.argv[1]))" "$OUT_JSON")"
CACHE_VALID=0
if [ -f "$DATA_DIR/positions.bin" ] && [ -f "$DATA_DIR/meta.json" ]; then
  CACHED_SRC="$(python3 -c "import json,sys; print(json.load(open(sys.argv[1])).get('sourceJson',''))" "$DATA_DIR/meta.json" 2>/dev/null || echo "")"
  if [ "$CACHED_SRC" = "$ABS_OUT" ] && [ "$OUT_JSON" -ot "$DATA_DIR/positions.bin" ]; then
    CACHE_VALID=1
  fi
fi

if [ "$CACHE_VALID" = "1" ]; then
  echo "[viewer] reusing $DATA_DIR/positions.bin ($(du -h "$DATA_DIR/positions.bin" | cut -f1)) — source matches"
else
  echo "[viewer] precomputing positions.bin from $OUT_JSON ..."
  python3 "$ROOT/scripts/precompute_positions.py" "$OUT_JSON" "$MAP_FILE" "$DATA_DIR" --max-ticks "$MAX_TICKS"
fi

# Find a free port starting from $PORT.
START_PORT="$PORT"
while lsof -nP -iTCP:"$PORT" -sTCP:LISTEN >/dev/null 2>&1; do
  PORT=$((PORT + 1))
  if [ "$PORT" -gt $((START_PORT + 50)) ]; then
    echo "[viewer] could not find free port in [$START_PORT, $((START_PORT + 50))]" >&2
    exit 1
  fi
done
if [ "$PORT" != "$START_PORT" ]; then
  echo "[viewer] port $START_PORT busy, using $PORT instead"
fi

URL="http://localhost:${PORT}/viewer_lazy.html"
echo "[viewer] serving on ${URL}"
echo "[viewer] Ctrl-C to stop."

# Open browser in background (немного задержки чтобы сервер успел подняться).
( sleep 0.6 && open "$URL" 2>/dev/null || true ) &
OPEN_PID=$!

# HTTP server in background; trap cleans up on Ctrl-C / exit.
python3 "$ROOT/scripts/serve_viewer.py" "$PORT" --directory "$DATA_DIR" &
SERVER_PID=$!

cleanup() {
  trap - INT TERM EXIT
  kill "$OPEN_PID" 2>/dev/null || true
  kill "$SERVER_PID" 2>/dev/null || true
  # Give the server up to 1s to wind down gracefully.
  for _ in 1 2 3 4 5; do
    kill -0 "$SERVER_PID" 2>/dev/null || break
    sleep 0.2
  done
  kill -9 "$SERVER_PID" 2>/dev/null || true
  echo "[viewer] stopped"
}
trap cleanup INT TERM EXIT

wait "$SERVER_PID"
