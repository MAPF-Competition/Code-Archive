#!/bin/bash

mkdir -p build

cmake -B build ./ -DCMAKE_BUILD_TYPE=Release

# Memory-aware build parallelism: cc1plus peaks ~0.5-1GB/job; unbounded -j
# OOM-killed builds on a 19GB host (eval's 64-128GiB box still gets full
# parallelism from the formula).
JOBS=$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 4)
if [ -r /proc/meminfo ]; then
    MEM_GB=$(( $(grep MemAvailable /proc/meminfo | awk '{print $2}') / 1048576 ))
    MEM_JOBS=$(( MEM_GB > 1 ? MEM_GB : 1 ))
    [ "$MEM_JOBS" -lt "$JOBS" ] && JOBS=$MEM_JOBS
fi
make -C build -j"$JOBS"

# Runtime Python component selection via CLI flags:
#   ./build/lifelong -i <input.json>                           # all C++ default
#   ./build/lifelong -i <input.json> --plannerPython true      # Python planner only
#   ./build/lifelong -i <input.json> --schedulerPython true    # Python scheduler only
#   ./build/lifelong -i <input.json> --executorPython true     # Python executor only
#   ./build/lifelong -i <input.json> --plannerPython true --schedulerPython true --executorPython true  # all Python
