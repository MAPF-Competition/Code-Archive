#!/usr/bin/env bash
# Build a farm binary from the CURRENT working tree and ship it to polimi-gpu.
#
# Usage: utils/farm_build.sh <binary-name e.g. lifelong_v6f> [files...]
#   files... = changed files to sync (default: the usual suspects)
#
# Codifies the farm protocol (EXPERIMENTS.md "Benchmark farm"):
# - build on polimi (g++-7 + static boost; cmake bypassed)
# - sed HUGE -> HUGE_MAP in src/MAPFPlanner.cpp after EVERY sync (glibc macro)
# - ship polimi -> /tmp -> polimi-gpu (binary built on polimi only)
set -euo pipefail
BIN=$1; shift
FILES=${*:-"src/MAPFPlanner.cpp my_planner/my_scheduler.cpp my_planner/my_scheduler.h my_planner/geo_pibt.cpp my_planner/geo_pibt.h my_planner/block_oracle.cpp my_planner/block_oracle.h src/Executor.cpp"}
CM="-o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm/%r@%h:%p -o ControlPersist=600"
for f in $FILES; do
  [ -f "$f" ] && scp $CM "$f" "polimi:lorr_bench/$f"
done
ssh $CM polimi 'cd lorr_bench && sed -i "s/\bHUGE\b/HUGE_MAP/g" src/MAPFPlanner.cpp && B=/usr/lib/x86_64-linux-gnu && g++-7 -std=c++17 -O3 -DNDEBUG -fopenmp -Iinc -Idefault_planner -Imy_planner src/*.cpp default_planner/*.cpp my_planner/*.cpp -o '"$BIN"' -pthread $B/libboost_log_setup.a $B/libboost_log.a $B/libboost_filesystem.a $B/libboost_thread.a $B/libboost_regex.a $B/libboost_date_time.a $B/libboost_chrono.a $B/libboost_atomic.a $B/libboost_system.a $B/libboost_program_options.a -lstdc++fs -lrt 2>&1 | grep -E "error" && exit 1 || echo BUILD_OK'
scp $CM "polimi:lorr_bench/$BIN" "/tmp/$BIN"
scp $CM "/tmp/$BIN" "polimi-gpu:lorr_bench/$BIN"
ssh $CM polimi-gpu "chmod +x lorr_bench/$BIN && echo SHIPPED $BIN"
