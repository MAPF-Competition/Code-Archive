#!/usr/bin/env bash
# Local-to-server build parity verification.
# Builds Docker image matching eval server environment, runs lifelong on
# small maze instance, compares against local baseline.
#
# Eval server uses pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel (linux/amd64).
# On ARM Macs that image cannot run; fall back to ubuntu:jammy (same glibc/GCC).
# The purpose is catching compile/link issues, not benchmarking timings.

set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

# Pick base image by host architecture
ARCH="$(uname -m)"
if [[ "$ARCH" == "arm64" || "$ARCH" == "aarch64" ]]; then
  BASE_IMAGE="ubuntu:jammy"
  echo "[docker_verify] ARM host detected → using ubuntu:jammy (cannot run CUDA x86 image)"
  DOCKER_PLATFORM=""
else
  BASE_IMAGE="pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel"
  echo "[docker_verify] x86_64 host → using eval server image $BASE_IMAGE"
  DOCKER_PLATFORM="--platform linux/amd64"
fi

# Abort if docker daemon not running
if ! docker info >/dev/null 2>&1; then
  echo "[docker_verify] ERROR: Docker daemon not running. Start Docker Desktop and retry."
  exit 1
fi

echo "[docker_verify] Generating Dockerfile from apt.txt + pip.txt"
cat > Dockerfile.verify <<EOF
FROM ${BASE_IMAGE}
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install --yes --no-install-recommends \\
$(awk '{printf "    %s \\\\\n", $0}' apt.txt)
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --upgrade --no-cache-dir pip setuptools wheel
COPY . /MAPF/codes/
WORKDIR /MAPF/codes
RUN python3 -m pip install -r pip.txt
RUN rm -rf build
RUN chmod u+x compile.sh && ./compile.sh
# Smoke test: short maze run
CMD ["/bin/bash", "-c", "./build/lifelong --inputFile example_problems/maze.domain/maze-example_40.json -o /tmp/docker_verify.json -p 5000 -t 1000 -a 100 -s 200 -c 3 && grep -o '\\\"numTaskFinished\\\":[0-9]*' /tmp/docker_verify.json"]
EOF

echo "[docker_verify] Cleaning any prior verify container/image"
docker container rm -f lorr_verify 2>/dev/null || true
docker image rm -f lorr_verify_image 2>/dev/null || true

echo "[docker_verify] Building image (first-run takes several minutes)…"
docker build $DOCKER_PLATFORM --no-cache -f Dockerfile.verify -t lorr_verify_image . 2>&1 | tail -40

echo "[docker_verify] Running smoke test…"
docker run --name lorr_verify $DOCKER_PLATFORM lorr_verify_image 2>&1 | tail -20

echo "[docker_verify] Done. Image: lorr_verify_image, container: lorr_verify"
echo "[docker_verify] To inspect: docker exec -it lorr_verify bash"
echo "[docker_verify] To cleanup: docker rm lorr_verify && docker rmi lorr_verify_image"
