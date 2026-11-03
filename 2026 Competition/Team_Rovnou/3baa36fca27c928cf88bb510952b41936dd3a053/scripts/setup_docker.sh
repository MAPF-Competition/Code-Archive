#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
IMAGE_NAME="lorr26_base"

if [ $# -eq 0 ]; then
    BASE_IMAGE="pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel"
else
    BASE_IMAGE="$1"
fi

APT_PACKAGES=""
while IFS= read -r line; do
    [ -z "$line" ] && continue
    APT_PACKAGES="$APT_PACKAGES $line"
done < "$PROJECT_DIR/apt.txt"

cat > "$PROJECT_DIR/Dockerfile.base" <<EOF
FROM ${BASE_IMAGE}

RUN apt-get update && apt-get install --yes --no-install-recommends \
    build-essential cmake libboost-all-dev ${APT_PACKAGES} \
    && rm -rf /var/lib/apt/lists/*

COPY pip.txt /tmp/pip.txt
RUN python3 -m pip install --upgrade --no-cache-dir pip setuptools wheel \
    && python3 -m pip install --no-cache-dir -r /tmp/pip.txt

RUN mkdir -p /MAPF/codes /MAPF/results
WORKDIR /MAPF/codes
EOF

docker build -f "$PROJECT_DIR/Dockerfile.base" -t "$IMAGE_NAME" "$PROJECT_DIR"

echo "Built Docker image: $IMAGE_NAME"
