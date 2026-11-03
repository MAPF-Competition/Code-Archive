#!/bin/bash

set -euo pipefail

mkdir build

# build exec for cpp

# -DLORR_PLANNER_TYPE = DEFAULT | PIBT | CAUSAL_PIBT | PIBT_TF | EPIBT | EPIBT_LNS | PEPIBT_LNS
# -DLORR_SCHEDULER_TYPE = DEFAULT | CONST | GREEDY
# -DLORR_GRAPH_GUIDANCE_TYPE = DISABLE | ENABLE
cmake -B build ./ \
  -DCMAKE_BUILD_TYPE=Release \
  -DPYTHON=OFF \
  -DLORR_PLANNER_TYPE=DEFAULT \
  -DLORR_SCHEDULER_TYPE=GREEDY \
  -DLORR_GRAPH_GUIDANCE_TYPE=DISABLE

make -C build -j


# build exec for python

# cmake -B build ./ -DPYTHON=true -DCMAKE_BUILD_TYPE=Release
# make -C build -j
