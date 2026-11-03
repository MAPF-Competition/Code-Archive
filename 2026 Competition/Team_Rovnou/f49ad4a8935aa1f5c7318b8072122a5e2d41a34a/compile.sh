#!/bin/bash

mkdir -p build

# build exec for cpp

# On macOS with Homebrew, help CMake find Boost
if [ "$(uname)" = "Darwin" ]; then
    BOOST_ROOT=$(brew --prefix boost 2>/dev/null || true)
    if [ -n "$BOOST_ROOT" ] && [ -d "$BOOST_ROOT" ]; then
        export BOOST_ROOT
        CMAKE_EXTRA="-DBOOST_ROOT=${BOOST_ROOT} -DBoost_NO_WARN_NEW_VERSIONS=ON"
    fi
fi

cmake -B build ./ -DPYTHON=false -DCMAKE_BUILD_TYPE=Release ${CMAKE_EXTRA:-}

# Limit parallel jobs to avoid OOM on low-memory machines.
# Use half the cores or 2, whichever is larger.
NCPU=$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 2)
JOBS=$(( NCPU / 2 ))
if [ "$JOBS" -lt 1 ]; then JOBS=1; fi
echo "Building with -j${JOBS} (${NCPU} cores detected)"
make -C build -j"${JOBS}"


# build exec for python

# cmake -B build ./ -DPYTHON=true -DCMAKE_BUILD_TYPE=Release
# make -C build -j
