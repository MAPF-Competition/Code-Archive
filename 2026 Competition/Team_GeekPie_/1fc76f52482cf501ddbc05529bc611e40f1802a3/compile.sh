#!/bin/bash

mkdir -p build

# Hardcoded for now due to environment issues
PYBIND11_DIR="/Users/henryli/Personal/Coding Projects/RobotRunners/venv/lib/python3.12/site-packages/pybind11/share/cmake/pybind11"
cmake -B build ./ -DCMAKE_BUILD_TYPE=Release -Dpybind11_DIR="$PYBIND11_DIR"
make -C build -j

# Runtime Python component selection via CLI flags:
#   ./build/lifelong -i <input.json>                           # all C++ default
#   ./build/lifelong -i <input.json> --plannerPython true      # Python planner only
#   ./build/lifelong -i <input.json> --schedulerPython true    # Python scheduler only
#   ./build/lifelong -i <input.json> --executorPython true     # Python executor only
#   ./build/lifelong -i <input.json> --plannerPython true --schedulerPython true --executorPython true  # all Python
