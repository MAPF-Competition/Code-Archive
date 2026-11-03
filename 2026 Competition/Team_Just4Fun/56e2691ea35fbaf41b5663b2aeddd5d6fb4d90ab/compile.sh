#!/bin/bash

mkdir -p build

if command -v brew &>/dev/null; then
    PYTHON_BIN="$(brew --prefix python@3.14)/bin/python3.14"
    PYTHON_ARGS=(
        -DPython_EXECUTABLE="${PYTHON_BIN}"
        -DPython3_EXECUTABLE="${PYTHON_BIN}"
        -DPYTHON_EXECUTABLE="${PYTHON_BIN}"
    )
else
    PYTHON_BIN="$(which python3)"
    PYTHON_ARGS=(
        -DPython_EXECUTABLE="${PYTHON_BIN}"
        -DPython3_EXECUTABLE="${PYTHON_BIN}"
        -DPYTHON_EXECUTABLE="${PYTHON_BIN}"
    )
fi

cmake -B build ./ -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    "${PYTHON_ARGS[@]}"

ln -sf build/compile_commands.json compile_commands.json
make -C build -j

# Runtime Python component selection via CLI flags:
#   ./build/lifelong -i <input.json>                           # all C++ default
#   ./build/lifelong -i <input.json> --plannerPython true      # Python planner only
#   ./build/lifelong -i <input.json> --schedulerPython true    # Python scheduler only
#   ./build/lifelong -i <input.json> --executorPython true     # Python executor only
#   ./build/lifelong -i <input.json> --plannerPython true --schedulerPython true --executorPython true  # all Python
