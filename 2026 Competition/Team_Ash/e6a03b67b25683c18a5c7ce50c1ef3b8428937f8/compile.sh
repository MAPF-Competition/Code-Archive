#!/bin/bash

mkdir -p build


# build exec for cpp
cmake -B build ./ -DPYTHON=false -DCMAKE_BUILD_TYPE=Release -DENABLE_CAIRO_DRAWING=Off -DBUILD_EXAMPLES=Off -DBUILD_BENCHMARKS=Off -DBUILD_TOOLS=Off -DBUILD_TESTS=Off -DENABLE_INSTRUMENTALIZATION=Off
make -C build -j

# Runtime Python component selection via CLI flags:
#   ./build/lifelong -i <input.json>                           # all C++ default
#   ./build/lifelong -i <input.json> --plannerPython true      # Python planner only
#   ./build/lifelong -i <input.json> --schedulerPython true    # Python scheduler only
#   ./build/lifelong -i <input.json> --executorPython true     # Python executor only
#   ./build/lifelong -i <input.json> --plannerPython true --schedulerPython true --executorPython true  # all Python
