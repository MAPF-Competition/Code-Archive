#!/bin/bash

mkdir -p build

# Detect LibTorch from Python's PyTorch installation
TORCH_CMAKE_PREFIX=$(python3 -c "import torch; print(torch.utils.cmake_prefix_path)" 2>/dev/null)

if [ -n "$TORCH_CMAKE_PREFIX" ]; then
    echo "Found LibTorch at: $TORCH_CMAKE_PREFIX"
    cmake -B build ./ -DPYTHON=false -DEXECUTOR_USE_RL=ON \
        -DCMAKE_PREFIX_PATH="$TORCH_CMAKE_PREFIX" \
        -DCMAKE_BUILD_TYPE=Release
else
    echo "WARNING: PyTorch not found, building without RL executor"
    cmake -B build ./ -DPYTHON=false -DCMAKE_BUILD_TYPE=Release
fi

make -C build -j
