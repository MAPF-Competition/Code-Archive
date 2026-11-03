#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"

python3 scripts/check_protected_files.py --track scheduler
test -x build/lifelong

tmpdir="$(mktemp -d)"
trap 'rm -rf "${tmpdir}"' EXIT

./build/lifelong \
  --inputFile example_problems/maze.domain/maze-example_40.json \
  --simulationTime 20 \
  --outputScreen 3 \
  -o "${tmpdir}/maze_smoke.json" >/dev/null

python3 - "${tmpdir}/maze_smoke.json" <<'PY'
import json
import sys
from pathlib import Path

path = Path(sys.argv[1])
data = json.loads(path.read_text())
for key in ("numPlannerErrors", "numScheduleErrors", "numEntryTimeouts"):
    if data.get(key, 0):
        raise SystemExit(f"{key}={data.get(key)}")
if "numTaskFinished" not in data:
    raise SystemExit("missing numTaskFinished")
PY

echo "Submission validation smoke checks passed."
