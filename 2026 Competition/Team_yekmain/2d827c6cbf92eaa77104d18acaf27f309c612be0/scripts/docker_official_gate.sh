#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE_IMAGE="${LORR_DOCKER_BASE_IMAGE:-pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel}"
IMAGE_TAG="${LORR_DOCKER_IMAGE_TAG:-lorr_official_gate}"
RESULTS_DIR_REL="${1:-benchmarks/results_official_gate_docker}"
FILE_STORAGE_REL="${2:-}"

RESULTS_DIR_ABS="${ROOT_DIR}/${RESULTS_DIR_REL}"
mkdir -p "${RESULTS_DIR_ABS}"

DOCKERFILE_PATH="$(mktemp)"
cleanup() {
    rm -f "${DOCKERFILE_PATH}"
}
trap cleanup EXIT

cat > "${DOCKERFILE_PATH}" <<EOF
FROM ${BASE_IMAGE}
RUN apt-get update
RUN xargs -a apt.txt apt-get install --yes --no-install-recommends
WORKDIR /MAPF/codes
COPY . .
RUN python3 -m pip install --upgrade --no-cache-dir pip setuptools wheel
RUN python3 -m pip install -r pip.txt
RUN rm -rf build
RUN chmod u+x compile.sh
RUN ./compile.sh
EOF

echo "Building parity image ${IMAGE_TAG} with base image ${BASE_IMAGE}"
docker build --no-cache -f "${DOCKERFILE_PATH}" -t "${IMAGE_TAG}" "${ROOT_DIR}"

run_args=(
    --rm
    -v "${RESULTS_DIR_ABS}:/MAPF/results"
)

gate_args=(
    python3
    scripts/official_gate.py
    --binary
    ./build/lifelong
    --results-dir
    /MAPF/results
)

if [[ -n "${FILE_STORAGE_REL}" ]]; then
    FILE_STORAGE_ABS="${ROOT_DIR}/${FILE_STORAGE_REL}"
    run_args+=(-v "${FILE_STORAGE_ABS}:/MAPF/assets:ro")
    gate_args+=(--file-storage-path /MAPF/assets)
fi

echo "Running official 5-map gate inside Docker"
docker run "${run_args[@]}" "${IMAGE_TAG}" "${gate_args[@]}"
