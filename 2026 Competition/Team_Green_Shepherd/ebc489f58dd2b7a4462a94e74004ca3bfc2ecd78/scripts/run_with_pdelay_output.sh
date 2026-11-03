#!/usr/bin/env bash
# Run lifelong with -o derived from input path and delayConfig.pDelay:
#   <input_dir>/<input_stem>_output_<pDelay>.json
#
# Usage (from repo root, or set LIFELONG to the binary path):
#   ./scripts/run_with_pdelay_output.sh path/to/problem.json [extra lifelong flags...]
#
# Example:
#   ./scripts/run_with_pdelay_output.sh example_problems/warehouse.domain/warehouse_large_5000.json -s 2000

set -euo pipefail

usage() {
  echo "Usage: $0 <inputFile.json> [lifelong arguments...]" >&2
  exit 1
}

[[ $# -ge 1 ]] || usage
INPUT=$1
shift

if [[ ! -f "$INPUT" ]]; then
  echo "Error: input file not found: $INPUT" >&2
  exit 1
fi

PDELAY=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["delayConfig"]["pDelay"])' "$INPUT")

INPUT_DIR=$(dirname -- "$INPUT")
INPUT_BASE=$(basename -- "$INPUT")
STEM="${INPUT_BASE%.*}"
OUT_PATH="${INPUT_DIR}/${STEM}_output_${PDELAY}.json"

LIFELONG=${LIFELONG:-./build/lifelong}
if [[ ! -x "$LIFELONG" ]]; then
  echo "Error: executable not found or not executable: $LIFELONG" >&2
  echo "Set LIFELONG to your lifelong binary, or build with: cmake --build build" >&2
  exit 1
fi

OUT_PARENT=$(dirname -- "$OUT_PATH")
if [[ -n "$OUT_PARENT" && "$OUT_PARENT" != "." && ! -d "$OUT_PARENT" ]]; then
  mkdir -p -- "$OUT_PARENT"
fi

echo "input:  $INPUT"
echo "output: $OUT_PATH"
echo "pDelay: $PDELAY"
exec "$LIFELONG" -i "$INPUT" -o "$OUT_PATH" "$@"
