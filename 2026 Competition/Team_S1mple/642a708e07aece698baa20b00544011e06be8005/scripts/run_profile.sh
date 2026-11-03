#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

INPUT_FILE="${1:-./example_problems/random.domain/random_32_32_20_100.json}"
SIM_TIME="${2:-1000}"
TAG="${3:-profile_run}"
LOCAL_GPU_ID="${LORR_LOCAL_GPU_ID:-2}"

mkdir -p local/output
mkdir -p local/preprocessed
mkdir -p local/logs
mkdir -p local/profile

OUTPUT_JSON="./local/output/${TAG}.json"
PROFILE_JSON="./local/profile/${TAG}.profile.json"
LOG_FILE="./local/logs/${TAG}.stdout"

echo "Input: ${INPUT_FILE}"
echo "Simulation time: ${SIM_TIME}"
echo "Output JSON: ${OUTPUT_JSON}"
echo "Profile JSON: ${PROFILE_JSON}"
echo "Log file: ${LOG_FILE}"
if [[ -z "${CUDA_VISIBLE_DEVICES:-}" ]]; then
    export CUDA_VISIBLE_DEVICES="${LOCAL_GPU_ID}"
fi
echo "CUDA_VISIBLE_DEVICES: ${CUDA_VISIBLE_DEVICES}"
echo "Note: run this in a clean evaluation-like environment. On this host,"
echo "the protected starter-kit logger may crash before planning starts."

/usr/bin/time -f 'WALL_SEC=%e\nMAXRSS_KB=%M' bash -lc "
    export LORR_PROFILE_OUTPUT='${PROFILE_JSON}'
    ./build/lifelong \
      --inputFile '${INPUT_FILE}' \
      --output '${OUTPUT_JSON}' \
      --prettyPrintJson true \
      --outputScreen 3 \
      --fileStoragePath ./local/preprocessed \
      --simulationTime '${SIM_TIME}' \
      > '${LOG_FILE}' 2>&1
"

echo "Profile complete."
