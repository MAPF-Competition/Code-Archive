#!/bin/bash

mkdir -p build

CONDA_ENV="${CONDA_ENV:-vllm}"
PYBIND11_DIR="$(
    conda run -n "${CONDA_ENV}" python -m pybind11 --cmakedir 2>/dev/null ||
    python3 -m pybind11 --cmakedir 2>/dev/null ||
    python -m pybind11 --cmakedir 2>/dev/null ||
    true
)"

if [[ -n "${PYBIND11_DIR}" ]]; then
    cmake -B build ./ -DCMAKE_BUILD_TYPE=Release -Dpybind11_DIR="${PYBIND11_DIR}"
else
    cmake -B build ./ -DCMAKE_BUILD_TYPE=Release
fi
make -C build -j

# Runtime Python component selection via CLI flags:
#   ./build/lifelong -i <input.json>                           # all C++ default
#   ./build/lifelong -i <input.json> --plannerPython true      # Python planner only
#   ./build/lifelong -i <input.json> --schedulerPython true    # Python scheduler only
#   ./build/lifelong -i <input.json> --executorPython true     # Python executor only
#   ./build/lifelong -i <input.json> --plannerPython true --schedulerPython true --executorPython true  # all Python
