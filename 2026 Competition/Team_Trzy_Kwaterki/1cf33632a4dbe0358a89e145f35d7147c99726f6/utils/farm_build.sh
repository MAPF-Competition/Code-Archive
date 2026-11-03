#!/usr/bin/env bash
# Build a farm binary from the CURRENT working tree and ship it to the run host.
#
# Usage: utils/farm_build.sh <binary-name e.g. lifelong_v6f> [files...]
#   files... = changed files to sync (default: the usual suspects)
#
# Node-parameterised via env (rr/buildcache.py sets these from nodes.toml):
#   RR_BUILD_HOST  ssh alias to compile on          (default: polimi)
#   RR_RUN_HOST    ssh alias the binary must land on (default: polimi-gpu)
#   RR_WORKDIR     workdir on both hosts             (default: lorr_bench)
#   RR_GXX         compiler (gpp mode only)          (default: g++-7)
#   RR_BUILD_MODE  gpp | cmake                       (default: gpp)
#
# Two build modes:
#   gpp   (polimi): cmake bypassed, single g++-7 invocation, static boost,
#         sed HUGE->HUGE_MAP after sync (glibc macro). Older start-kit, no pybind.
#   cmake (mevspace): the repo's own CMake build (eval-faithful, pybind11 driver),
#         then copy build/lifelong -> $BIN. make stays incremental across syncs.
#
# Single-box farm (mevspace): RR_BUILD_HOST == RR_RUN_HOST -> compile in place,
# skip the /tmp ship hop. Two-box farm (polimi -> polimi-gpu): build on polimi,
# ship the binary across.
set -euo pipefail
BIN=$1; shift
FILES=${*:-"src/MAPFPlanner.cpp my_planner/my_scheduler.cpp my_planner/my_scheduler.h my_planner/geo_pibt.cpp my_planner/geo_pibt.h my_planner/block_oracle.cpp my_planner/block_oracle.h src/Executor.cpp"}

BUILD_HOST=${RR_BUILD_HOST:-polimi}
RUN_HOST=${RR_RUN_HOST:-polimi-gpu}
WORKDIR=${RR_WORKDIR:-lorr_bench}
GXX=${RR_GXX:-g++-7}
BUILD_MODE=${RR_BUILD_MODE:-gpp}

CM="-o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm/%r@%h:%p -o ControlPersist=600"

# Sync changed files to the build host (full tree is rsynced once at farm setup).
for f in $FILES; do
  [ -f "$f" ] && scp $CM "$f" "$BUILD_HOST:$WORKDIR/$f"
done

# Ship the per-map lever config. The binary loads config/maps/<map>.json at runtime
# RELATIVE to its cwd, which is $WORKDIR on the run host (farm.py: `cd $WORKDIR && ./bin`).
# Sync to the build host (build cwd) AND the run host so load() always finds it. If it
# is ever missing the binary falls back to config/maps/default.json -> the baseline.
if [ -d config/maps ]; then
  ssh $CM "$BUILD_HOST" "mkdir -p $WORKDIR/config/maps"
  scp $CM config/maps/*.json "$BUILD_HOST:$WORKDIR/config/maps/"
fi

if [ "$BUILD_MODE" = cmake ]; then
  # Re-glob (cheap) to catch new files, then incremental make; copy to the binary.
  ssh $CM "$BUILD_HOST" "cd $WORKDIR && cmake -B build ./ -DCMAKE_BUILD_TYPE=Release >/dev/null 2>&1 && (make -C build -j 2>&1 | grep -E ': error|Error ' && exit 1; cp build/lifelong $BIN && echo BUILD_OK)"
else
  B=/usr/lib/x86_64-linux-gnu
  ssh $CM "$BUILD_HOST" "cd $WORKDIR && sed -i 's/\bHUGE\b/HUGE_MAP/g' src/MAPFPlanner.cpp && $GXX -std=c++17 -O3 -DNDEBUG -fopenmp -Iinc -Idefault_planner -Imy_planner src/*.cpp default_planner/*.cpp my_planner/*.cpp -o $BIN -pthread $B/libboost_log_setup.a $B/libboost_log.a $B/libboost_filesystem.a $B/libboost_thread.a $B/libboost_regex.a $B/libboost_date_time.a $B/libboost_chrono.a $B/libboost_atomic.a $B/libboost_system.a $B/libboost_program_options.a -lstdc++fs -lrt 2>&1 | grep -E 'error' && exit 1 || echo BUILD_OK"
fi

if [ "$BUILD_HOST" != "$RUN_HOST" ]; then
  scp $CM "$BUILD_HOST:$WORKDIR/$BIN" "/tmp/$BIN"
  scp $CM "/tmp/$BIN" "$RUN_HOST:$WORKDIR/$BIN"
  if [ -d config/maps ]; then
    ssh $CM "$RUN_HOST" "mkdir -p $WORKDIR/config/maps"
    scp $CM config/maps/*.json "$RUN_HOST:$WORKDIR/config/maps/"
  fi
fi
ssh $CM "$RUN_HOST" "chmod +x $WORKDIR/$BIN && echo SHIPPED $BIN"
