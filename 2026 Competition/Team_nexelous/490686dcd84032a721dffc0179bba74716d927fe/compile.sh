#!/bin/bash

mkdir -p build

cmake -B build ./ -DCMAKE_BUILD_TYPE=Release

# Limit parallel compilation jobs to avoid OOM.
# Each C++ job with Boost/pybind11 templates can spike to ~2GB in Release mode.
# With 31GB RAM, safely use at most 6 concurrent jobs.
NCORES=$(nproc)
JOBS=$(( NCORES > 6 ? 6 : NCORES ))
echo "Building with $JOBS parallel jobs (detected $NCORES cores, 31GB RAM)"
make -C build -j$JOBS

# Runtime Python component selection via CLI flags:
#   ./build/lifelong -i <input.json>                           # all C++ default
#   ./build/lifelong -i <input.json> --plannerPython true      # Python planner only
#   ./build/lifelong -i <input.json> --schedulerPython true    # Python scheduler only
#   ./build/lifelong -i <input.json> --executorPython true     # Python executor only
#   ./build/lifelong -i <input.json> --plannerPython true --schedulerPython true --executorPython true  # all Python
