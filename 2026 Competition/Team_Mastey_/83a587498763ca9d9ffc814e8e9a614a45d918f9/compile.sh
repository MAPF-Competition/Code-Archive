#!/bin/bash

set -e

rm -rf build

# build exec for cpp

cmake_args=(-B build ./ -DPYTHON=false -DBUILD_TESTS=OFF -DCMAKE_BUILD_TYPE=Release)
pybind11_cmake_dir=""

if command -v python >/dev/null 2>&1; then
    pybind11_cmake_dir=$(python -m pybind11 --cmakedir 2>/dev/null || true)
fi

if [ -z "$pybind11_cmake_dir" ] && command -v python3 >/dev/null 2>&1; then
    pybind11_cmake_dir=$(python3 -m pybind11 --cmakedir 2>/dev/null || true)
fi

if [ -n "$pybind11_cmake_dir" ]; then
    echo "Using pybind11_DIR=$pybind11_cmake_dir"
    cmake_args+=("-Dpybind11_DIR=$pybind11_cmake_dir")
else
    echo "pybind11 cmake dir not found via python; falling back to CMake search path"
fi

cmake "${cmake_args[@]}"
make -C build lifelong -j1

# Runtime Python component selection via CLI flags:
#   ./build/lifelong -i <input.json>                           # all C++ default
#   ./build/lifelong -i <input.json> --plannerPython true      # Python planner only
#   ./build/lifelong -i <input.json> --schedulerPython true    # Python scheduler only
#   ./build/lifelong -i <input.json> --executorPython true     # Python executor only
#   ./build/lifelong -i <input.json> --plannerPython true --schedulerPython true --executorPython true  # all Python
