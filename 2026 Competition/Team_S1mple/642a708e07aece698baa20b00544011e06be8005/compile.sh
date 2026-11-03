#!/bin/bash

set -euo pipefail

# The evaluator may reuse a source checkout between submissions. Avoid carrying
# a stale CMake cache from a previous container/path into the current build.
rm -rf build
mkdir -p build

cuda_arch="${LORR_CUDA_ARCHITECTURES:-}"
if [[ -z "${cuda_arch}" ]] && command -v nvidia-smi >/dev/null 2>&1; then
    detected_cap="$(nvidia-smi --query-gpu=compute_cap --format=csv,noheader 2>/dev/null | head -n 1 | tr -d '.' || true)"
    if [[ "${detected_cap}" =~ ^[0-9]+$ ]]; then
        cuda_arch="${detected_cap}"
    fi
fi

if [[ -z "${cuda_arch}" ]]; then
    cuda_arch="86"
fi

echo "Using CUDA architectures: ${cuda_arch}"

cmake_args=(
    -B build ./
    -DENABLE_CUDA_ACCEL=ON
    -DLORR_CUDA_ARCHITECTURES="${cuda_arch}"
    -DCMAKE_BUILD_TYPE=Release
)

if [[ -n "${LORR_BOOST_ROOT:-}" ]]; then
    cmake_args+=(-DLORR_BOOST_ROOT="${LORR_BOOST_ROOT}")
fi

cmake "${cmake_args[@]}"
make -C build -j

# Runtime Python component selection via CLI flags:
#   ./build/lifelong -i <input.json>                           # all C++ default
#   ./build/lifelong -i <input.json> --plannerPython true      # Python planner only
#   ./build/lifelong -i <input.json> --schedulerPython true    # Python scheduler only
#   ./build/lifelong -i <input.json> --executorPython true     # Python executor only
#   ./build/lifelong -i <input.json> --plannerPython true --schedulerPython true --executorPython true  # all Python
