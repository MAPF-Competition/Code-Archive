#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
exec "$ROOT/build/lifelong" \
  --inputFile "$HERE/minimal_2.json" \
  -o "$HERE/minimal_out.json" \
  -s 50 \
  -l "$HERE/minimal_log.txt" \
  -d 1
