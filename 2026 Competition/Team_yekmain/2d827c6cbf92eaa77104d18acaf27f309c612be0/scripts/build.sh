#!/bin/bash
# Build the project inside WSL or native Linux
# Usage: bash scripts/build.sh [debug|release]

set -e

BUILD_TYPE="${1:-Release}"
PROJECT_DIR="$(cd "$(dirname "$0")/.." && pwd)"

echo "=== Building LoRR-MAPF (${BUILD_TYPE}) ==="
cd "$PROJECT_DIR"

cmake -B build ./ -DPYTHON=false -DCMAKE_BUILD_TYPE="$BUILD_TYPE"
make -C build -j$(nproc)

echo "=== Build complete ==="
echo "Binary: ${PROJECT_DIR}/build/lifelong"
