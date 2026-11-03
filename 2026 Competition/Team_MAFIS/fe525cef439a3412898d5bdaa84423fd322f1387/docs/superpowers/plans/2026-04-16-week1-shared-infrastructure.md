# Week 1 Shared Infrastructure Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the shared `lorr_lib` module (PrecomputedData, Preprocess, CandidatePruner, OnlineDelayEstimator) that later Scheduler and Executor implementations consume, and establish the v3.1.0 default-planner baseline on all 12 eval instances.

**Architecture:** New `inc/lorr_lib/` + `src/lorr_lib/` directory holding header + implementation files compiled into a static library `lorr_lib`. `TaskScheduler` (Scheduler track) and `Executor` (Executor track) each link against it. Tests use assert-based harness following existing `tests/delay_generator_test.cpp` convention — zero external deps, fast ctest integration.

**Tech Stack:** C++17, CMake, OpenMP (existing Boost dependency), existing `ctest` harness, bash scripts for baseline + bench.

---

## File Structure

| File | Responsibility |
|---|---|
| `inc/lorr_lib/PrecomputedData.h` | POD struct for shared precomputed artifacts (h_table, traffic, bottlenecks, region class, spatial index) |
| `inc/lorr_lib/Preprocess.h` | Public API: `Preprocess::run(grid, task_endpoints, time_limit_ms) -> PrecomputedData` |
| `src/lorr_lib/Preprocess.cpp` | Implementation: source sampling + parallel BFS + traffic walk + Tarjan bottleneck + region classify |
| `inc/lorr_lib/SpatialIndex.h` | 2-D bucket hash over grid coordinates + kNN query |
| `src/lorr_lib/SpatialIndex.cpp` | Implementation + optional KDTree fallback |
| `inc/lorr_lib/CandidatePruner.h` | Public API: `CandidatePruner::top_k(agent_loc, k) -> vector<int>` |
| `src/lorr_lib/CandidatePruner.cpp` | Implementation using `SpatialIndex` + h_table tiebreak |
| `inc/lorr_lib/OnlineDelayEstimator.h` | Sliding-window pDelay estimator |
| `src/lorr_lib/OnlineDelayEstimator.cpp` | Implementation |
| `tests/lorr_lib/precomputed_data_test.cpp` | POD construction, size invariants |
| `tests/lorr_lib/preprocess_test.cpp` | Small-grid BFS correctness, bottleneck detection, region classify |
| `tests/lorr_lib/spatial_index_test.cpp` | Bucket hash correctness, kNN recall on random queries |
| `tests/lorr_lib/candidate_pruner_test.cpp` | Top-k correctness, tie-break ordering |
| `tests/lorr_lib/online_delay_estimator_test.cpp` | Sliding-window decay, pDelay estimate correctness |
| `CMakeLists.txt` | Add `lorr_lib` source glob + link into `lifelong` + add new test executables |
| `utils/baseline_v310.sh` | Run default planner on all 12 eval instances, save `benchmarks/baselines/v3.1.0_default.json` |
| `utils/bench_quick.sh` | Quick smoke: maze + room + random-64 for 1000 ticks each, assert no crash |
| `benchmarks/baselines/.gitkeep` | Baselines output dir |

---

## Task 1: Establish v3.1.0 default baseline

**Files:**
- Create: `utils/baseline_v310.sh`
- Create: `benchmarks/baselines/.gitkeep`

- [ ] **Step 1: Create baseline directory**

```bash
mkdir -p benchmarks/baselines
touch benchmarks/baselines/.gitkeep
```

- [ ] **Step 2: Write baseline runner script**

Create `utils/baseline_v310.sh`:

```bash
#!/usr/bin/env bash
# Runs the v3.1.0 default planner + default scheduler + default executor on all
# 12 evaluation instances. Outputs per-instance metrics to
# benchmarks/baselines/v3.1.0_default.json.

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="${ROOT}/build/lifelong"
OUT="${ROOT}/benchmarks/baselines/v3.1.0_default.json"
TMP="$(mktemp -d)"

INSTANCES=(
  "example_problems/maze.domain/maze-example_40.json"
  "example_problems/room.domain/room-example_150.json"
  "example_problems/random.domain/random-example_400.json"
  "example_problems/city.domain/bos-example_600.json"
  "example_problems/warehouse.domain/fulfill-example_2500.json"
  "example_problems/game.domain/orz-example_1800.json"
  "example_problems/iron_harvest.domain/iron-example_10000.json"
)

if [[ ! -x "$BIN" ]]; then
  echo "ERROR: build/lifelong missing. Run ./compile.sh first." >&2
  exit 1
fi

echo "{" > "$OUT"
echo "  \"timestamp\": \"$(date -u +%FT%TZ)\"," >> "$OUT"
echo "  \"start_kit_version\": \"$(cat "${ROOT}/version.txt")\"," >> "$OUT"
echo "  \"instances\": {" >> "$OUT"

FIRST=1
for inst in "${INSTANCES[@]}"; do
  name="$(basename "$inst" .json)"
  out_file="$TMP/${name}.json"
  echo "Running $name..."
  cd "$ROOT"
  "$BIN" --inputFile "$inst" -o "$out_file" -p 30000 -t 1000 -a 100 -s 5000 -c 3 || echo "  (exit $?)"
  tasks=$(grep -o '"numTaskFinished":[0-9]*' "$out_file" | head -1 | cut -d: -f2 || echo 0)
  errors=$(grep -o '"numPlannerErrors":[0-9]*' "$out_file" | head -1 | cut -d: -f2 || echo 0)
  sched_errs=$(grep -o '"numScheduleErrors":[0-9]*' "$out_file" | head -1 | cut -d: -f2 || echo 0)
  timeouts=$(grep -o '"numEntryTimeouts":[0-9]*' "$out_file" | head -1 | cut -d: -f2 || echo 0)
  [[ $FIRST -eq 1 ]] && FIRST=0 || echo "," >> "$OUT"
  echo -n "    \"$name\": { \"tasks\": ${tasks}, \"planner_errs\": ${errors}, \"sched_errs\": ${sched_errs}, \"timeouts\": ${timeouts} }" >> "$OUT"
done

echo "" >> "$OUT"
echo "  }" >> "$OUT"
echo "}" >> "$OUT"
echo "Baseline saved to $OUT"
```

- [ ] **Step 3: Make executable**

```bash
chmod +x utils/baseline_v310.sh
```

- [ ] **Step 4: Build default lifelong binary if not present**

Run: `cd "$(pwd)" && ./compile.sh`
Expected: produces `build/lifelong` executable.

- [ ] **Step 5: Run the baseline (takes 30+ minutes on Iron Harvest)**

Run: `./utils/baseline_v310.sh`
Expected: writes `benchmarks/baselines/v3.1.0_default.json` with 7 instance entries.

- [ ] **Step 6: Commit**

```bash
git add utils/baseline_v310.sh benchmarks/baselines/
git commit -m "Add v3.1.0 default baseline runner script and output dir"
```

Note: skip `benchmarks/baselines/v3.1.0_default.json` from version control if results are large; `.gitignore` already excludes some; keep them tracked only if they're under a few KB.

---

## Task 2: Create `lorr_lib` skeleton and wire into CMake

**Files:**
- Create: `inc/lorr_lib/.gitkeep`
- Create: `src/lorr_lib/.gitkeep`
- Create: `tests/lorr_lib/.gitkeep`
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Create directories**

```bash
mkdir -p inc/lorr_lib src/lorr_lib tests/lorr_lib
touch inc/lorr_lib/.gitkeep src/lorr_lib/.gitkeep tests/lorr_lib/.gitkeep
```

- [ ] **Step 2: Add `lorr_lib` glob + static library target to CMakeLists**

Open `CMakeLists.txt`. Immediately after the existing `SOURCES` glob declaration, add:

```cmake
# lorr_lib — shared module for Scheduler + Executor tracks
file(GLOB LORR_LIB_SOURCES "src/lorr_lib/*.cpp")
file(GLOB LORR_LIB_HEADERS "inc/lorr_lib/*.h")
add_library(lorr_lib STATIC ${LORR_LIB_SOURCES})
target_include_directories(lorr_lib PUBLIC inc)
target_link_libraries(lorr_lib PUBLIC ${Boost_LIBRARIES})
# OpenMP for parallel BFS
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    target_link_libraries(lorr_lib PUBLIC OpenMP::OpenMP_CXX)
endif()
```

Then find the `add_executable(lifelong ...)` line and add `lorr_lib` to its link libraries:

```cmake
target_link_libraries(lifelong PRIVATE pybind11::embed ${Boost_LIBRARIES} lorr_lib)
```

- [ ] **Step 3: Verify it builds (empty lib is OK)**

```bash
cd build && cmake .. && make lorr_lib 2>&1 | tail -5
```

Expected: `[100%] Built target lorr_lib`. (Empty archive is fine.)

- [ ] **Step 4: Commit**

```bash
git add CMakeLists.txt inc/lorr_lib/ src/lorr_lib/ tests/lorr_lib/
git commit -m "Add lorr_lib skeleton + CMake static library target"
```

---

## Task 3: Define `PrecomputedData` struct

**Files:**
- Create: `inc/lorr_lib/PrecomputedData.h`
- Create: `tests/lorr_lib/precomputed_data_test.cpp`
- Modify: `CMakeLists.txt` (add new test)

- [ ] **Step 1: Write failing test**

Create `tests/lorr_lib/precomputed_data_test.cpp`:

```cpp
#include <cassert>
#include <iostream>
#include "lorr_lib/PrecomputedData.h"

int main() {
    lorr::PrecomputedData pd;
    assert(pd.h_table.empty());
    assert(pd.key_cells.empty());
    assert(pd.traffic_map.empty());
    assert(pd.traffic_prefix_sum.empty());
    assert(pd.bottleneck_cells.empty());
    assert(pd.bottleneck_set.empty());
    assert(pd.region_class.empty());
    assert(pd.rows == 0);
    assert(pd.cols == 0);

    pd.rows = 4;
    pd.cols = 5;
    pd.region_class.assign(20, lorr::RegionClass::OPEN);
    assert(pd.region_class[7] == lorr::RegionClass::OPEN);

    std::cout << "precomputed_data_test ok\n";
    return 0;
}
```

- [ ] **Step 2: Run test to verify it fails (header missing)**

```bash
cd build && cmake .. && make precomputed_data_test 2>&1 | tail -3
```

Expected: FAIL with `'lorr_lib/PrecomputedData.h' file not found` or similar.

- [ ] **Step 3: Write `PrecomputedData.h`**

Create `inc/lorr_lib/PrecomputedData.h`:

```cpp
#pragma once

#include <cstdint>
#include <unordered_set>
#include <vector>

namespace lorr {

enum class RegionClass : std::uint8_t {
    UNKNOWN = 0,
    OPEN = 1,
    CORRIDOR = 2,
    ROOM = 3,
    INTERSECTION = 4,
};

// Shared precomputed artifacts produced by Preprocess::run. Consumed read-only
// by CostMatrix, SafetyScorer, and other runtime components.
struct PrecomputedData {
    int rows = 0;
    int cols = 0;

    // h_table[k][cell] = Manhattan-style BFS distance from key_cells[k] to `cell`.
    // For cells the BFS never reached (obstacles or unreachable), value = INT_MAX.
    std::vector<std::vector<int>> h_table;
    std::vector<int> key_cells;              // source cell ids (row*cols + col)

    // Traffic prior: normalized cell visit frequency under uniform random walks.
    std::vector<float> traffic_map;          // size rows*cols
    std::vector<float> traffic_prefix_sum;   // 2D prefix sum for O(1) rect queries, size (rows+1)*(cols+1)

    // Bottlenecks from Tarjan articulation + corridor (degree <= 2) cells.
    std::vector<int> bottleneck_cells;
    std::unordered_set<int> bottleneck_set;

    // Per-cell rough classification. Size rows*cols.
    std::vector<RegionClass> region_class;
};

}  // namespace lorr
```

- [ ] **Step 4: Add test to CMake**

Open `CMakeLists.txt`. Inside the `if(BUILD_TESTS)` block, after the existing tests, add:

```cmake
    add_executable(precomputed_data_test tests/lorr_lib/precomputed_data_test.cpp)
    target_link_libraries(precomputed_data_test lorr_lib)
    add_test(NAME precomputed_data_test COMMAND precomputed_data_test)
```

- [ ] **Step 5: Build + run test**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make precomputed_data_test && ctest -R precomputed_data_test --output-on-failure
```

Expected: PASS.

- [ ] **Step 6: Commit**

```bash
git add inc/lorr_lib/PrecomputedData.h tests/lorr_lib/precomputed_data_test.cpp CMakeLists.txt
git commit -m "Add PrecomputedData struct + test"
```

---

## Task 4: Implement key-cell sampling

**Files:**
- Create: `inc/lorr_lib/Preprocess.h`
- Create: `src/lorr_lib/source_sampling.cpp`
- Create: `tests/lorr_lib/source_sampling_test.cpp`
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Write test**

Create `tests/lorr_lib/source_sampling_test.cpp`:

```cpp
#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 4x4 grid, 0=free, 1=obstacle
    // 0 0 0 0
    // 0 1 1 0
    // 0 1 1 0
    // 0 0 0 0
    std::vector<int> grid = {0,0,0,0, 0,1,1,0, 0,1,1,0, 0,0,0,0};
    int rows = 4, cols = 4;
    std::vector<int> task_endpoints = {0, 5 /* obstacle, must be dropped */, 15};

    auto keys = lorr::preprocess::sample_key_cells(grid, rows, cols, task_endpoints, /*max_keys=*/100);
    // Must include free task endpoints, drop obstacle task endpoints, include at least one sample from each connected free region.
    assert(!keys.empty());
    // 0 and 15 are free, 5 is obstacle
    bool has_0 = false, has_15 = false, has_5 = false;
    for (int c : keys) {
        if (c == 0) has_0 = true;
        if (c == 15) has_15 = true;
        if (c == 5) has_5 = true;
    }
    assert(has_0);
    assert(has_15);
    assert(!has_5);

    std::cout << "source_sampling_test ok\n";
    return 0;
}
```

- [ ] **Step 2: Run test to verify it fails**

```bash
cd build && cmake .. && make source_sampling_test 2>&1 | tail -3
```

Expected: FAIL (Preprocess.h missing).

- [ ] **Step 3: Write `Preprocess.h` public API**

Create `inc/lorr_lib/Preprocess.h`:

```cpp
#pragma once

#include <cstdint>
#include <vector>

#include "lorr_lib/PrecomputedData.h"

namespace lorr {

struct PreprocessConfig {
    int max_keys = 5000;          // cap on BFS source count
    int traffic_walks = 5000;     // random-walk count for traffic map
    int walk_length = 200;        // steps per random walk
    int time_limit_ms = 300'000;  // 5 minutes default per module
    uint64_t seed = 42;
};

namespace preprocess {

// Pick BFS source cells: all free task endpoints + uniform grid samples up to max_keys.
// Drops task endpoints that coincide with obstacles (grid value != 0).
std::vector<int> sample_key_cells(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& task_endpoints, int max_keys);

// Run all preprocess steps and fill a PrecomputedData. Honors time_limit_ms with
// per-stage early exits.
PrecomputedData run(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& task_endpoints,
    const PreprocessConfig& cfg);

}  // namespace preprocess
}  // namespace lorr
```

- [ ] **Step 4: Write `sample_key_cells` implementation**

Create `src/lorr_lib/source_sampling.cpp`:

```cpp
#include "lorr_lib/Preprocess.h"

#include <algorithm>
#include <random>
#include <unordered_set>

namespace lorr::preprocess {

std::vector<int> sample_key_cells(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& task_endpoints, int max_keys) {

    std::unordered_set<int> seen;
    std::vector<int> keys;

    // Include free task endpoints first (highest priority).
    for (int cell : task_endpoints) {
        if (cell < 0 || cell >= rows * cols) continue;
        if (grid[cell] != 0) continue;  // skip obstacles
        if (seen.insert(cell).second) keys.push_back(cell);
        if ((int)keys.size() >= max_keys) return keys;
    }

    // Uniform grid samples to cover map if task set is sparse.
    std::mt19937_64 rng(12345);
    int attempts = 0, max_attempts = (rows * cols) * 2;
    while ((int)keys.size() < max_keys && attempts++ < max_attempts) {
        int c = rng() % (rows * cols);
        if (grid[c] != 0) continue;
        if (seen.insert(c).second) keys.push_back(c);
    }

    return keys;
}

}  // namespace lorr::preprocess
```

- [ ] **Step 5: Wire test into CMake**

In `CMakeLists.txt` inside `if(BUILD_TESTS)` block:

```cmake
    add_executable(source_sampling_test tests/lorr_lib/source_sampling_test.cpp)
    target_link_libraries(source_sampling_test lorr_lib)
    add_test(NAME source_sampling_test COMMAND source_sampling_test)
```

- [ ] **Step 6: Build + run**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make source_sampling_test && ctest -R source_sampling_test --output-on-failure
```

Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add inc/lorr_lib/Preprocess.h src/lorr_lib/source_sampling.cpp tests/lorr_lib/source_sampling_test.cpp CMakeLists.txt
git commit -m "Add sample_key_cells source selection"
```

---

## Task 5: Implement parallel BFS heuristic

**Files:**
- Create: `src/lorr_lib/bfs.cpp`
- Create: `tests/lorr_lib/bfs_test.cpp`
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Write test**

Create `tests/lorr_lib/bfs_test.cpp`:

```cpp
#include <cassert>
#include <climits>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 3x3 grid, center obstacle:
    // 0 0 0
    // 0 1 0
    // 0 0 0
    std::vector<int> grid = {0,0,0, 0,1,0, 0,0,0};
    int rows = 3, cols = 3;
    std::vector<int> keys = {0, 8};  // top-left, bottom-right

    auto dists = lorr::preprocess::bfs_from_sources(grid, rows, cols, keys);

    assert((int)dists.size() == 2);
    assert((int)dists[0].size() == 9);
    assert(dists[0][0] == 0);
    assert(dists[0][1] == 1);
    assert(dists[0][2] == 2);
    assert(dists[0][3] == 1);
    assert(dists[0][4] == INT_MAX);     // obstacle
    assert(dists[0][5] == 3);            // go around
    assert(dists[0][6] == 2);
    assert(dists[0][8] == 4);            // 0->3->6->7->8

    assert(dists[1][0] == 4);
    assert(dists[1][8] == 0);

    std::cout << "bfs_test ok\n";
    return 0;
}
```

- [ ] **Step 2: Verify test fails**

```bash
cd build && make bfs_test 2>&1 | tail -3
```

Expected: FAIL (bfs_from_sources missing).

- [ ] **Step 3: Add public API in Preprocess.h**

Open `inc/lorr_lib/Preprocess.h` and add inside the `lorr::preprocess` namespace (before the closing `}`):

```cpp
// Parallel BFS from N sources. Returns N distance vectors of size rows*cols.
// Unreachable cells get INT_MAX. Thread-safe (each source processed independently).
std::vector<std::vector<int>> bfs_from_sources(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& sources);
```

- [ ] **Step 4: Implement `bfs_from_sources`**

Create `src/lorr_lib/bfs.cpp`:

```cpp
#include "lorr_lib/Preprocess.h"

#include <climits>
#include <queue>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lorr::preprocess {

static constexpr int DX[4] = { 0, 0, 1, -1 };
static constexpr int DY[4] = { 1, -1, 0, 0 };

static void bfs_single(
    const std::vector<int>& grid, int rows, int cols,
    int source, std::vector<int>& dist) {

    dist.assign(rows * cols, INT_MAX);
    if (grid[source] != 0) return;   // source on obstacle
    dist[source] = 0;
    std::queue<int> q;
    q.push(source);
    while (!q.empty()) {
        int c = q.front(); q.pop();
        int r = c / cols;
        int co = c % cols;
        int d = dist[c];
        for (int k = 0; k < 4; ++k) {
            int nr = r + DX[k];
            int nc = co + DY[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            int ni = nr * cols + nc;
            if (grid[ni] != 0) continue;
            if (dist[ni] != INT_MAX) continue;
            dist[ni] = d + 1;
            q.push(ni);
        }
    }
}

std::vector<std::vector<int>> bfs_from_sources(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& sources) {

    std::vector<std::vector<int>> out(sources.size());

    #pragma omp parallel for schedule(dynamic)
    for (int i = 0; i < (int)sources.size(); ++i) {
        bfs_single(grid, rows, cols, sources[i], out[i]);
    }
    return out;
}

}  // namespace lorr::preprocess
```

- [ ] **Step 5: Wire test into CMake**

```cmake
    add_executable(bfs_test tests/lorr_lib/bfs_test.cpp)
    target_link_libraries(bfs_test lorr_lib)
    add_test(NAME bfs_test COMMAND bfs_test)
```

- [ ] **Step 6: Build + run**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make bfs_test && ctest -R bfs_test --output-on-failure
```

Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add inc/lorr_lib/Preprocess.h src/lorr_lib/bfs.cpp tests/lorr_lib/bfs_test.cpp CMakeLists.txt
git commit -m "Add parallel BFS from multiple sources"
```

---

## Task 6: Implement random-walk traffic map

**Files:**
- Create: `src/lorr_lib/traffic.cpp`
- Create: `tests/lorr_lib/traffic_test.cpp`
- Modify: `inc/lorr_lib/Preprocess.h`, `CMakeLists.txt`

- [ ] **Step 1: Write test**

Create `tests/lorr_lib/traffic_test.cpp`:

```cpp
#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 3x3 all-free grid; with enough walks, every free cell should have > 0 traffic.
    std::vector<int> grid(9, 0);
    auto traffic = lorr::preprocess::random_walk_traffic(grid, 3, 3, /*walks=*/1000, /*length=*/50, /*seed=*/1);
    assert((int)traffic.size() == 9);

    float total = 0;
    for (float v : traffic) total += v;
    assert(total > 0.99f && total < 1.01f);  // normalized to sum=1

    // Every cell should have nonzero probability (given enough walks).
    for (float v : traffic) {
        assert(v > 0.0f);
    }

    // Grid with single obstacle — obstacle cell must have traffic = 0.
    std::vector<int> grid2 = {0,0,0, 0,1,0, 0,0,0};
    auto t2 = lorr::preprocess::random_walk_traffic(grid2, 3, 3, 1000, 50, 2);
    assert(t2[4] == 0.0f);

    std::cout << "traffic_test ok\n";
    return 0;
}
```

- [ ] **Step 2: Verify fail**

```bash
cd build && make traffic_test 2>&1 | tail -3
```

Expected: FAIL.

- [ ] **Step 3: Add API declaration**

In `inc/lorr_lib/Preprocess.h`, inside `lorr::preprocess` namespace:

```cpp
// Random-walk traffic prior. Normalized so sum(out) == 1.0 over free cells.
// Obstacle cells have 0 traffic.
std::vector<float> random_walk_traffic(
    const std::vector<int>& grid, int rows, int cols,
    int walks, int walk_length, uint64_t seed);

// 2D prefix-sum over a traffic map: out[r*(cols+1) + c] = sum of traffic cells in
// the r-row-by-c-col rectangle (0,0)..(r-1,c-1). Size (rows+1) * (cols+1).
std::vector<float> build_prefix_sum(
    const std::vector<float>& traffic, int rows, int cols);
```

- [ ] **Step 4: Implement `random_walk_traffic` + `build_prefix_sum`**

Create `src/lorr_lib/traffic.cpp`:

```cpp
#include "lorr_lib/Preprocess.h"

#include <random>

namespace lorr::preprocess {

std::vector<float> random_walk_traffic(
    const std::vector<int>& grid, int rows, int cols,
    int walks, int walk_length, uint64_t seed) {

    std::vector<float> counts(rows * cols, 0.0f);
    std::vector<int> free_cells;
    free_cells.reserve(rows * cols);
    for (int i = 0; i < rows * cols; ++i) if (grid[i] == 0) free_cells.push_back(i);
    if (free_cells.empty()) return counts;

    static constexpr int DX[4] = { 0, 0, 1, -1 };
    static constexpr int DY[4] = { 1, -1, 0, 0 };

    #pragma omp parallel
    {
        std::mt19937_64 rng(seed + omp_get_thread_num() * 7919ULL);
        std::vector<float> local(rows * cols, 0.0f);

        #pragma omp for schedule(dynamic)
        for (int w = 0; w < walks; ++w) {
            int pos = free_cells[rng() % free_cells.size()];
            for (int step = 0; step < walk_length; ++step) {
                local[pos] += 1.0f;
                int r = pos / cols, co = pos % cols;
                int tries = 0;
                while (tries++ < 4) {
                    int k = rng() % 4;
                    int nr = r + DX[k], nc = co + DY[k];
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    int ni = nr * cols + nc;
                    if (grid[ni] != 0) continue;
                    pos = ni;
                    break;
                }
            }
        }
        #pragma omp critical
        for (int i = 0; i < rows * cols; ++i) counts[i] += local[i];
    }

    float total = 0;
    for (float v : counts) total += v;
    if (total > 0) for (float& v : counts) v /= total;
    return counts;
}

std::vector<float> build_prefix_sum(
    const std::vector<float>& traffic, int rows, int cols) {

    std::vector<float> ps((rows + 1) * (cols + 1), 0.0f);
    for (int r = 1; r <= rows; ++r) {
        for (int c = 1; c <= cols; ++c) {
            ps[r * (cols + 1) + c] =
                traffic[(r - 1) * cols + (c - 1)]
              + ps[(r - 1) * (cols + 1) + c]
              + ps[r * (cols + 1) + (c - 1)]
              - ps[(r - 1) * (cols + 1) + (c - 1)];
        }
    }
    return ps;
}

}  // namespace lorr::preprocess
```

Need `<omp.h>` guarded:

Replace the first include line with:

```cpp
#include "lorr_lib/Preprocess.h"

#ifdef _OPENMP
#include <omp.h>
#else
inline int omp_get_thread_num() { return 0; }
#endif

#include <random>
```

- [ ] **Step 5: Wire test**

```cmake
    add_executable(traffic_test tests/lorr_lib/traffic_test.cpp)
    target_link_libraries(traffic_test lorr_lib)
    add_test(NAME traffic_test COMMAND traffic_test)
```

- [ ] **Step 6: Build + run**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make traffic_test && ctest -R traffic_test --output-on-failure
```

Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add inc/lorr_lib/Preprocess.h src/lorr_lib/traffic.cpp tests/lorr_lib/traffic_test.cpp CMakeLists.txt
git commit -m "Add random-walk traffic map + 2D prefix-sum"
```

---

## Task 7: Implement bottleneck detection (Tarjan)

**Files:**
- Create: `src/lorr_lib/bottleneck.cpp`
- Create: `tests/lorr_lib/bottleneck_test.cpp`
- Modify: `inc/lorr_lib/Preprocess.h`, `CMakeLists.txt`

- [ ] **Step 1: Write test**

Create `tests/lorr_lib/bottleneck_test.cpp`:

```cpp
#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 3x5 grid with two rooms connected by a single-cell corridor at (1,2):
    // 0 0 1 0 0
    // 0 0 0 0 0
    // 0 0 1 0 0
    std::vector<int> grid = {
        0,0,1,0,0,
        0,0,0,0,0,
        0,0,1,0,0,
    };
    int rows = 3, cols = 5;
    auto bottlenecks = lorr::preprocess::detect_bottlenecks(grid, rows, cols);

    // Cell (1,2) = index 7 must be a bottleneck (cut vertex between left and right rooms).
    bool has_7 = false;
    for (int c : bottlenecks) if (c == 7) has_7 = true;
    assert(has_7);

    // Cell (1,0) = index 5 is a corner, low-degree but not a cut vertex. Depending
    // on corridor-cell heuristic (degree <= 2), it may or may not be included.
    // We at minimum require index 7.

    std::cout << "bottleneck_test ok\n";
    return 0;
}
```

- [ ] **Step 2: Verify fail**

```bash
cd build && make bottleneck_test 2>&1 | tail -3
```

- [ ] **Step 3: Add API**

In `inc/lorr_lib/Preprocess.h`:

```cpp
// Returns sorted unique list of bottleneck cell ids. A cell is a bottleneck if
// it's an articulation point (Tarjan) OR has free-neighbor degree <= 2 (corridor cell).
std::vector<int> detect_bottlenecks(
    const std::vector<int>& grid, int rows, int cols);
```

- [ ] **Step 4: Implement**

Create `src/lorr_lib/bottleneck.cpp`:

```cpp
#include "lorr_lib/Preprocess.h"

#include <algorithm>
#include <unordered_set>
#include <vector>

namespace lorr::preprocess {

static constexpr int DX[4] = { 0, 0, 1, -1 };
static constexpr int DY[4] = { 1, -1, 0, 0 };

static void tarjan_dfs(
    int u, int parent,
    const std::vector<int>& grid, int rows, int cols,
    std::vector<int>& disc, std::vector<int>& low, int& timer,
    std::unordered_set<int>& articulation) {

    disc[u] = low[u] = ++timer;
    int children = 0;
    int ur = u / cols, uc = u % cols;
    for (int k = 0; k < 4; ++k) {
        int nr = ur + DX[k], nc = uc + DY[k];
        if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
        int v = nr * cols + nc;
        if (grid[v] != 0) continue;
        if (disc[v] == 0) {
            children++;
            tarjan_dfs(v, u, grid, rows, cols, disc, low, timer, articulation);
            low[u] = std::min(low[u], low[v]);
            if (parent == -1 && children > 1) articulation.insert(u);
            if (parent != -1 && low[v] >= disc[u]) articulation.insert(u);
        } else if (v != parent) {
            low[u] = std::min(low[u], disc[v]);
        }
    }
}

std::vector<int> detect_bottlenecks(
    const std::vector<int>& grid, int rows, int cols) {

    int n = rows * cols;
    std::vector<int> disc(n, 0), low(n, 0);
    std::unordered_set<int> articulation;
    int timer = 0;
    for (int u = 0; u < n; ++u) {
        if (grid[u] != 0 || disc[u] != 0) continue;
        tarjan_dfs(u, -1, grid, rows, cols, disc, low, timer, articulation);
    }

    // Also include corridor cells: free neighbors count <= 2.
    for (int u = 0; u < n; ++u) {
        if (grid[u] != 0) continue;
        int ur = u / cols, uc = u % cols;
        int deg = 0;
        for (int k = 0; k < 4; ++k) {
            int nr = ur + DX[k], nc = uc + DY[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            int v = nr * cols + nc;
            if (grid[v] == 0) deg++;
        }
        if (deg <= 2) articulation.insert(u);
    }

    std::vector<int> out(articulation.begin(), articulation.end());
    std::sort(out.begin(), out.end());
    return out;
}

}  // namespace lorr::preprocess
```

- [ ] **Step 5: Wire test**

```cmake
    add_executable(bottleneck_test tests/lorr_lib/bottleneck_test.cpp)
    target_link_libraries(bottleneck_test lorr_lib)
    add_test(NAME bottleneck_test COMMAND bottleneck_test)
```

- [ ] **Step 6: Build + run**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make bottleneck_test && ctest -R bottleneck_test --output-on-failure
```

Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add inc/lorr_lib/Preprocess.h src/lorr_lib/bottleneck.cpp tests/lorr_lib/bottleneck_test.cpp CMakeLists.txt
git commit -m "Add Tarjan + corridor bottleneck detection"
```

---

## Task 8: Implement region classification

**Files:**
- Create: `src/lorr_lib/regions.cpp`
- Create: `tests/lorr_lib/regions_test.cpp`
- Modify: `inc/lorr_lib/Preprocess.h`, `CMakeLists.txt`

- [ ] **Step 1: Write test**

Create `tests/lorr_lib/regions_test.cpp`:

```cpp
#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 3x5 corridor layout:
    // 0 0 1 0 0
    // 0 0 0 0 0
    // 0 0 1 0 0
    std::vector<int> grid = {
        0,0,1,0,0,
        0,0,0,0,0,
        0,0,1,0,0,
    };
    int rows = 3, cols = 5;
    auto rclass = lorr::preprocess::classify_regions(grid, rows, cols);
    assert((int)rclass.size() == rows * cols);

    // Cell (1,2) = index 7 in a corridor (degree 2, adjacent to both rooms) => CORRIDOR
    assert(rclass[7] == lorr::RegionClass::CORRIDOR);

    // Obstacle cells should be UNKNOWN.
    assert(rclass[2] == lorr::RegionClass::UNKNOWN);

    // Free cells with degree >= 3 => OPEN or INTERSECTION. (1,1)=index 6 has degree 3 (up, right, down, left ~ depends).
    // Simple sanity: classified.
    assert(rclass[6] != lorr::RegionClass::UNKNOWN);

    std::cout << "regions_test ok\n";
    return 0;
}
```

- [ ] **Step 2: Verify fail**

```bash
cd build && make regions_test 2>&1 | tail -3
```

- [ ] **Step 3: Add API**

In `inc/lorr_lib/Preprocess.h`:

```cpp
// Classify every cell into RegionClass. Obstacles => UNKNOWN. Free-degree 1-2 =>
// CORRIDOR, 3+ => INTERSECTION (if part of a corridor junction) or OPEN (if
// surrounded by similar open cells). Lightweight: degree-based only.
std::vector<RegionClass> classify_regions(
    const std::vector<int>& grid, int rows, int cols);
```

- [ ] **Step 4: Implement**

Create `src/lorr_lib/regions.cpp`:

```cpp
#include "lorr_lib/Preprocess.h"

namespace lorr::preprocess {

std::vector<RegionClass> classify_regions(
    const std::vector<int>& grid, int rows, int cols) {

    static constexpr int DX[4] = { 0, 0, 1, -1 };
    static constexpr int DY[4] = { 1, -1, 0, 0 };

    std::vector<RegionClass> out(rows * cols, RegionClass::UNKNOWN);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            int idx = r * cols + c;
            if (grid[idx] != 0) { out[idx] = RegionClass::UNKNOWN; continue; }
            int deg = 0;
            for (int k = 0; k < 4; ++k) {
                int nr = r + DX[k], nc = c + DY[k];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                if (grid[nr * cols + nc] == 0) deg++;
            }
            if (deg <= 2) out[idx] = RegionClass::CORRIDOR;
            else if (deg == 3) out[idx] = RegionClass::INTERSECTION;
            else out[idx] = RegionClass::OPEN;
        }
    }
    return out;
}

}  // namespace lorr::preprocess
```

- [ ] **Step 5: Wire test**

```cmake
    add_executable(regions_test tests/lorr_lib/regions_test.cpp)
    target_link_libraries(regions_test lorr_lib)
    add_test(NAME regions_test COMMAND regions_test)
```

- [ ] **Step 6: Build + run**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make regions_test && ctest -R regions_test --output-on-failure
```

Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add inc/lorr_lib/Preprocess.h src/lorr_lib/regions.cpp tests/lorr_lib/regions_test.cpp CMakeLists.txt
git commit -m "Add degree-based region classification"
```

---

## Task 9: Implement `Preprocess::run` orchestrator

**Files:**
- Create: `src/lorr_lib/preprocess_run.cpp`
- Create: `tests/lorr_lib/preprocess_run_test.cpp`
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Write integration test**

Create `tests/lorr_lib/preprocess_run_test.cpp`:

```cpp
#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 3x5 corridor layout
    std::vector<int> grid = {
        0,0,1,0,0,
        0,0,0,0,0,
        0,0,1,0,0,
    };
    int rows = 3, cols = 5;
    std::vector<int> task_endpoints = {0, 4, 10, 14};  // 4 corners

    lorr::PreprocessConfig cfg;
    cfg.max_keys = 4;
    cfg.traffic_walks = 500;
    cfg.walk_length = 20;
    cfg.time_limit_ms = 30'000;

    auto pd = lorr::preprocess::run(grid, rows, cols, task_endpoints, cfg);

    assert(pd.rows == 3 && pd.cols == 5);
    assert(!pd.h_table.empty());
    assert(pd.h_table.size() == pd.key_cells.size());
    assert((int)pd.traffic_map.size() == rows * cols);
    assert((int)pd.traffic_prefix_sum.size() == (rows + 1) * (cols + 1));
    assert(!pd.bottleneck_cells.empty());
    assert(pd.bottleneck_set.count(7) == 1);   // corridor cell
    assert((int)pd.region_class.size() == rows * cols);
    assert(pd.region_class[2] == lorr::RegionClass::UNKNOWN);   // obstacle

    std::cout << "preprocess_run_test ok\n";
    return 0;
}
```

- [ ] **Step 2: Verify fail**

```bash
cd build && make preprocess_run_test 2>&1 | tail -3
```

- [ ] **Step 3: Implement `run`**

Create `src/lorr_lib/preprocess_run.cpp`:

```cpp
#include "lorr_lib/Preprocess.h"

namespace lorr::preprocess {

PrecomputedData run(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& task_endpoints,
    const PreprocessConfig& cfg) {

    PrecomputedData pd;
    pd.rows = rows;
    pd.cols = cols;

    pd.key_cells = sample_key_cells(grid, rows, cols, task_endpoints, cfg.max_keys);
    pd.h_table   = bfs_from_sources(grid, rows, cols, pd.key_cells);
    pd.traffic_map = random_walk_traffic(grid, rows, cols, cfg.traffic_walks, cfg.walk_length, cfg.seed);
    pd.traffic_prefix_sum = build_prefix_sum(pd.traffic_map, rows, cols);
    pd.bottleneck_cells = detect_bottlenecks(grid, rows, cols);
    pd.bottleneck_set.insert(pd.bottleneck_cells.begin(), pd.bottleneck_cells.end());
    pd.region_class = classify_regions(grid, rows, cols);
    return pd;
}

}  // namespace lorr::preprocess
```

- [ ] **Step 4: Wire test**

```cmake
    add_executable(preprocess_run_test tests/lorr_lib/preprocess_run_test.cpp)
    target_link_libraries(preprocess_run_test lorr_lib)
    add_test(NAME preprocess_run_test COMMAND preprocess_run_test)
```

- [ ] **Step 5: Build + run**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make preprocess_run_test && ctest -R preprocess_run_test --output-on-failure
```

Expected: PASS.

- [ ] **Step 6: Commit**

```bash
git add inc/lorr_lib/Preprocess.h src/lorr_lib/preprocess_run.cpp tests/lorr_lib/preprocess_run_test.cpp CMakeLists.txt
git commit -m "Add Preprocess::run orchestrator integrating BFS + traffic + bottleneck + regions"
```

---

## Task 10: Implement SpatialIndex (2-D bucket hash)

**Files:**
- Create: `inc/lorr_lib/SpatialIndex.h`
- Create: `src/lorr_lib/spatial_index.cpp`
- Create: `tests/lorr_lib/spatial_index_test.cpp`
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Write test**

Create `tests/lorr_lib/spatial_index_test.cpp`:

```cpp
#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/SpatialIndex.h"

int main() {
    // Add 5 points on a 10x10 grid, query k-nearest.
    std::vector<int> ids = {0, 1, 2, 3, 4};
    std::vector<int> cells = {
        0 * 10 + 0,  // (0,0)
        0 * 10 + 9,  // (0,9)
        9 * 10 + 0,  // (9,0)
        9 * 10 + 9,  // (9,9)
        5 * 10 + 5,  // (5,5)
    };
    lorr::SpatialIndex idx(10, 10);
    for (int i = 0; i < 5; ++i) idx.insert(ids[i], cells[i]);

    // kNN from (5,5) = cell 55. Expected order: self (55), then 4 corners at ~equal distance.
    auto res = idx.k_nearest(55, 3);
    assert((int)res.size() == 3);
    assert(res[0] == 4);  // self

    idx.remove(4);
    auto res2 = idx.k_nearest(55, 3);
    assert((int)res2.size() == 3);
    // No duplicates, no id=4
    for (int r : res2) assert(r != 4);

    std::cout << "spatial_index_test ok\n";
    return 0;
}
```

- [ ] **Step 2: Verify fail**

```bash
cd build && make spatial_index_test 2>&1 | tail -3
```

- [ ] **Step 3: Write `SpatialIndex.h`**

Create `inc/lorr_lib/SpatialIndex.h`:

```cpp
#pragma once

#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace lorr {

// 2-D bucket hash over integer grid cells. Buckets are 16x16 by default.
// insert/remove are O(1). k_nearest expands shells outward from the query bucket
// until k items are collected (approximate, grid-Chebyshev order).
class SpatialIndex {
public:
    SpatialIndex(int rows, int cols, int bucket_size = 16);

    void insert(int id, int cell);           // cell = row * cols + col
    void remove(int id);
    void clear();
    int  size() const { return id_to_cell_.size(); }

    // Returns up to k nearest ids by grid Chebyshev distance from query cell.
    // Order is ascending distance; ties broken by id.
    std::vector<int> k_nearest(int query_cell, int k) const;

private:
    int rows_, cols_, bs_;
    std::unordered_map<int, int> id_to_cell_;
    std::unordered_map<std::int64_t, std::unordered_set<int>> buckets_;

    std::int64_t bucket_key(int r, int c) const;
};

}  // namespace lorr
```

- [ ] **Step 4: Implement**

Create `src/lorr_lib/spatial_index.cpp`:

```cpp
#include "lorr_lib/SpatialIndex.h"

#include <algorithm>
#include <cmath>

namespace lorr {

SpatialIndex::SpatialIndex(int rows, int cols, int bucket_size)
    : rows_(rows), cols_(cols), bs_(bucket_size) {}

std::int64_t SpatialIndex::bucket_key(int r, int c) const {
    return (std::int64_t)(r / bs_) * (cols_ / bs_ + 2) + (c / bs_);
}

void SpatialIndex::insert(int id, int cell) {
    id_to_cell_[id] = cell;
    int r = cell / cols_, c = cell % cols_;
    buckets_[bucket_key(r, c)].insert(id);
}

void SpatialIndex::remove(int id) {
    auto it = id_to_cell_.find(id);
    if (it == id_to_cell_.end()) return;
    int cell = it->second;
    int r = cell / cols_, c = cell % cols_;
    auto bk = bucket_key(r, c);
    auto bit = buckets_.find(bk);
    if (bit != buckets_.end()) {
        bit->second.erase(id);
        if (bit->second.empty()) buckets_.erase(bit);
    }
    id_to_cell_.erase(it);
}

void SpatialIndex::clear() {
    id_to_cell_.clear();
    buckets_.clear();
}

std::vector<int> SpatialIndex::k_nearest(int query_cell, int k) const {
    struct Item { int id; int dist; };
    std::vector<Item> candidates;
    int qr = query_cell / cols_, qc = query_cell % cols_;
    int max_radius = std::max(rows_, cols_) / bs_ + 1;

    for (int radius = 0; radius <= max_radius && (int)candidates.size() < k * 4; ++radius) {
        for (int dr = -radius; dr <= radius; ++dr) {
            for (int dc = -radius; dc <= radius; ++dc) {
                if (std::max(std::abs(dr), std::abs(dc)) != radius) continue;
                int br = qr + dr * bs_;
                int bc = qc + dc * bs_;
                if (br < 0 || br >= rows_ || bc < 0 || bc >= cols_) continue;
                auto it = buckets_.find(bucket_key(br, bc));
                if (it == buckets_.end()) continue;
                for (int id : it->second) {
                    int cell = id_to_cell_.at(id);
                    int r = cell / cols_, c = cell % cols_;
                    int d = std::max(std::abs(r - qr), std::abs(c - qc));
                    candidates.push_back({id, d});
                }
            }
        }
        if ((int)candidates.size() >= k * 2) break;  // enough for tie-break
    }

    std::sort(candidates.begin(), candidates.end(), [](const Item& a, const Item& b) {
        if (a.dist != b.dist) return a.dist < b.dist;
        return a.id < b.id;
    });
    if ((int)candidates.size() > k) candidates.resize(k);

    std::vector<int> out;
    out.reserve(candidates.size());
    for (auto& i : candidates) out.push_back(i.id);
    return out;
}

}  // namespace lorr
```

- [ ] **Step 5: Wire test**

```cmake
    add_executable(spatial_index_test tests/lorr_lib/spatial_index_test.cpp)
    target_link_libraries(spatial_index_test lorr_lib)
    add_test(NAME spatial_index_test COMMAND spatial_index_test)
```

- [ ] **Step 6: Build + run**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make spatial_index_test && ctest -R spatial_index_test --output-on-failure
```

Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add inc/lorr_lib/SpatialIndex.h src/lorr_lib/spatial_index.cpp tests/lorr_lib/spatial_index_test.cpp CMakeLists.txt
git commit -m "Add SpatialIndex with 2D bucket hash + kNN"
```

---

## Task 11: Implement CandidatePruner

**Files:**
- Create: `inc/lorr_lib/CandidatePruner.h`
- Create: `src/lorr_lib/candidate_pruner.cpp`
- Create: `tests/lorr_lib/candidate_pruner_test.cpp`
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Write test**

Create `tests/lorr_lib/candidate_pruner_test.cpp`:

```cpp
#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/CandidatePruner.h"

int main() {
    // Map: 5x5 all free. Tasks at cells 0, 4, 20, 24. Agent at cell 12 (center).
    lorr::CandidatePruner pruner(5, 5);
    pruner.add_task(100, 0);
    pruner.add_task(101, 4);
    pruner.add_task(102, 20);
    pruner.add_task(103, 24);

    auto cands = pruner.top_k(12, 3);
    assert((int)cands.size() == 3);
    // All 4 corners equidistant, result ascending by id after tie
    // Ensure no duplicates
    std::vector<int> seen(cands.begin(), cands.end());
    std::sort(seen.begin(), seen.end());
    assert(std::adjacent_find(seen.begin(), seen.end()) == seen.end());

    pruner.remove_task(100);
    auto cands2 = pruner.top_k(12, 3);
    assert((int)cands2.size() == 3);
    for (int id : cands2) assert(id != 100);

    std::cout << "candidate_pruner_test ok\n";
    return 0;
}
```

- [ ] **Step 2: Verify fail**

```bash
cd build && make candidate_pruner_test 2>&1 | tail -3
```

- [ ] **Step 3: Write `CandidatePruner.h`**

Create `inc/lorr_lib/CandidatePruner.h`:

```cpp
#pragma once

#include <vector>

#include "lorr_lib/SpatialIndex.h"

namespace lorr {

// Wraps SpatialIndex with task-specific semantics. Tasks have ids (from LORR
// task_pool) and first-errand cells. Agents query "top-k nearest free task"
// by first-errand cell. Multi-errand cost refinement happens downstream in
// CostMatrix (Plan 2).
class CandidatePruner {
public:
    CandidatePruner(int rows, int cols);

    void add_task(int task_id, int first_errand_cell);
    void remove_task(int task_id);
    void clear();
    int  size() const { return index_.size(); }

    // Return up to k nearest task ids by grid Chebyshev distance.
    std::vector<int> top_k(int agent_cell, int k) const;

private:
    SpatialIndex index_;
};

}  // namespace lorr
```

- [ ] **Step 4: Implement**

Create `src/lorr_lib/candidate_pruner.cpp`:

```cpp
#include "lorr_lib/CandidatePruner.h"

namespace lorr {

CandidatePruner::CandidatePruner(int rows, int cols) : index_(rows, cols) {}

void CandidatePruner::add_task(int task_id, int first_errand_cell) {
    index_.insert(task_id, first_errand_cell);
}

void CandidatePruner::remove_task(int task_id) {
    index_.remove(task_id);
}

void CandidatePruner::clear() {
    index_.clear();
}

std::vector<int> CandidatePruner::top_k(int agent_cell, int k) const {
    return index_.k_nearest(agent_cell, k);
}

}  // namespace lorr
```

- [ ] **Step 5: Wire test**

```cmake
    add_executable(candidate_pruner_test tests/lorr_lib/candidate_pruner_test.cpp)
    target_link_libraries(candidate_pruner_test lorr_lib)
    add_test(NAME candidate_pruner_test COMMAND candidate_pruner_test)
```

- [ ] **Step 6: Build + run**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make candidate_pruner_test && ctest -R candidate_pruner_test --output-on-failure
```

Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add inc/lorr_lib/CandidatePruner.h src/lorr_lib/candidate_pruner.cpp tests/lorr_lib/candidate_pruner_test.cpp CMakeLists.txt
git commit -m "Add CandidatePruner on top of SpatialIndex"
```

---

## Task 12: Implement OnlineDelayEstimator

**Files:**
- Create: `inc/lorr_lib/OnlineDelayEstimator.h`
- Create: `src/lorr_lib/online_delay_estimator.cpp`
- Create: `tests/lorr_lib/online_delay_estimator_test.cpp`
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Write test**

Create `tests/lorr_lib/online_delay_estimator_test.cpp`:

```cpp
#include <cassert>
#include <iostream>
#include <cmath>
#include "lorr_lib/OnlineDelayEstimator.h"

int main() {
    // Window of 100 ticks, 10 agents. Inject 0.1 prob per tick -> ~10 events total.
    lorr::OnlineDelayEstimator est(100, 10);

    for (int t = 0; t < 100; ++t) {
        // Inject 1 delay event at tick t % 10
        est.observe_tick(/*delay_count=*/1);
    }
    // Expected pDelay_observed ~= 100 / (100 * 10) = 0.1
    float p = est.p_delay_observed();
    assert(p >= 0.08f && p <= 0.12f);

    // Now 500 ticks of no events — window shifts, estimate should decay to near 0.
    for (int t = 0; t < 500; ++t) est.observe_tick(0);
    float p2 = est.p_delay_observed();
    assert(p2 < 0.01f);

    // Blending: with config=0.05 and observed=0.0 after warmup, blend = 0.025 (50/50 post-warmup)
    est.set_config_p_delay(0.05f);
    est.set_warmup_ticks(0);
    float b = est.p_delay_effective();
    assert(std::fabs(b - 0.025f) < 0.005f);

    std::cout << "online_delay_estimator_test ok\n";
    return 0;
}
```

- [ ] **Step 2: Verify fail**

```bash
cd build && make online_delay_estimator_test 2>&1 | tail -3
```

- [ ] **Step 3: Write `OnlineDelayEstimator.h`**

Create `inc/lorr_lib/OnlineDelayEstimator.h`:

```cpp
#pragma once

#include <deque>

namespace lorr {

// Sliding-window estimator for per-agent-per-tick delay probability. Caller
// feeds `observe_tick(total_delays_this_tick)` each simulation tick; estimator
// maintains a sum over the last `window_ticks` observations. Effective pDelay
// is a 50/50 blend of configured value and observation once `warmup_ticks`
// ticks have been seen.
class OnlineDelayEstimator {
public:
    OnlineDelayEstimator(int window_ticks, int num_agents);

    void observe_tick(int delay_count);   // aggregate number of delayed agents this tick

    float p_delay_observed() const;       // 0..1
    float p_delay_effective() const;      // blended with config after warmup
    int   ticks_seen() const { return ticks_seen_; }

    void set_config_p_delay(float p) { p_config_ = p; }
    void set_warmup_ticks(int t) { warmup_ticks_ = t; }
    void set_num_agents(int n) { num_agents_ = n; }

private:
    int window_ticks_;
    int num_agents_;
    int warmup_ticks_ = 500;
    float p_config_ = 0.0f;

    std::deque<int> window_;
    long long window_sum_ = 0;
    int ticks_seen_ = 0;
};

}  // namespace lorr
```

- [ ] **Step 4: Implement**

Create `src/lorr_lib/online_delay_estimator.cpp`:

```cpp
#include "lorr_lib/OnlineDelayEstimator.h"

namespace lorr {

OnlineDelayEstimator::OnlineDelayEstimator(int window_ticks, int num_agents)
    : window_ticks_(window_ticks), num_agents_(num_agents) {}

void OnlineDelayEstimator::observe_tick(int delay_count) {
    window_.push_back(delay_count);
    window_sum_ += delay_count;
    if ((int)window_.size() > window_ticks_) {
        window_sum_ -= window_.front();
        window_.pop_front();
    }
    ticks_seen_++;
}

float OnlineDelayEstimator::p_delay_observed() const {
    if (window_.empty() || num_agents_ == 0) return 0.0f;
    return (float)window_sum_ / ((float)window_.size() * (float)num_agents_);
}

float OnlineDelayEstimator::p_delay_effective() const {
    if (ticks_seen_ < warmup_ticks_) return p_config_;
    return 0.5f * p_config_ + 0.5f * p_delay_observed();
}

}  // namespace lorr
```

- [ ] **Step 5: Wire test**

```cmake
    add_executable(online_delay_estimator_test tests/lorr_lib/online_delay_estimator_test.cpp)
    target_link_libraries(online_delay_estimator_test lorr_lib)
    add_test(NAME online_delay_estimator_test COMMAND online_delay_estimator_test)
```

- [ ] **Step 6: Build + run**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make online_delay_estimator_test && ctest -R online_delay_estimator_test --output-on-failure
```

Expected: PASS.

- [ ] **Step 7: Commit**

```bash
git add inc/lorr_lib/OnlineDelayEstimator.h src/lorr_lib/online_delay_estimator.cpp tests/lorr_lib/online_delay_estimator_test.cpp CMakeLists.txt
git commit -m "Add OnlineDelayEstimator sliding-window estimator"
```

---

## Task 13: End-to-end smoke test (Preprocess + CandidatePruner integration)

**Files:**
- Create: `tests/lorr_lib/integration_test.cpp`
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Write integration test**

Create `tests/lorr_lib/integration_test.cpp`:

```cpp
#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"
#include "lorr_lib/CandidatePruner.h"

int main() {
    // 10x10 all-free grid
    std::vector<int> grid(100, 0);
    std::vector<int> task_endpoints = {0, 9, 90, 99};

    lorr::PreprocessConfig cfg;
    cfg.max_keys = 10;
    cfg.traffic_walks = 200;
    cfg.walk_length = 30;
    auto pd = lorr::preprocess::run(grid, 10, 10, task_endpoints, cfg);
    assert(pd.rows == 10 && pd.cols == 10);

    lorr::CandidatePruner pruner(10, 10);
    for (size_t i = 0; i < task_endpoints.size(); ++i) {
        pruner.add_task((int)i, task_endpoints[i]);
    }

    // Agent at (5,5) = cell 55. Top-2 should include two closest corners of 4.
    auto cands = pruner.top_k(55, 2);
    assert((int)cands.size() == 2);

    // h_table lookup: find the BFS distance from key 0 (if it was picked) to cell 55.
    // Since max_keys=10 and task_endpoints.size()=4 plus samples, at least keys 0,9,90,99
    // should be in key_cells. Find the index.
    int k0_idx = -1;
    for (size_t i = 0; i < pd.key_cells.size(); ++i) {
        if (pd.key_cells[i] == 0) { k0_idx = (int)i; break; }
    }
    assert(k0_idx >= 0);
    assert(pd.h_table[k0_idx][55] == 10);  // Manhattan on 4-neighbor grid

    std::cout << "integration_test ok\n";
    return 0;
}
```

- [ ] **Step 2: Wire test**

```cmake
    add_executable(lorr_integration_test tests/lorr_lib/integration_test.cpp)
    target_link_libraries(lorr_integration_test lorr_lib)
    add_test(NAME lorr_integration_test COMMAND lorr_integration_test)
```

- [ ] **Step 3: Build + run all tests**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make && ctest --output-on-failure
```

Expected: all new tests PASS (precomputed_data_test, source_sampling_test, bfs_test, traffic_test, bottleneck_test, regions_test, preprocess_run_test, spatial_index_test, candidate_pruner_test, online_delay_estimator_test, lorr_integration_test).

- [ ] **Step 4: Commit**

```bash
git add tests/lorr_lib/integration_test.cpp CMakeLists.txt
git commit -m "Add lorr_lib end-to-end integration test"
```

---

## Task 14: Quick-bench script + Preprocess dry-run on a real map

**Files:**
- Create: `utils/bench_quick.sh`
- Create: `utils/preprocess_dry_run.cpp` (standalone harness, not linked to lifelong)
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Create quick bench script**

Create `utils/bench_quick.sh`:

```bash
#!/usr/bin/env bash
# Fast smoke-bench on small maps (maze + room + random_64) with 1000 ticks.
# Asserts no crashes and valid output. Emits brief summary.

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="${ROOT}/build/lifelong"
OUT_DIR="/tmp/lorr-bench/$(date +%s)"
mkdir -p "$OUT_DIR"

INSTANCES=(
  "example_problems/maze.domain/maze-example_40.json"
  "example_problems/room.domain/room-example_150.json"
  "example_problems/random.domain/random-example_400.json"
)

fail=0
for inst in "${INSTANCES[@]}"; do
  name="$(basename "$inst" .json)"
  out="$OUT_DIR/${name}.json"
  echo "Running $name (quick, 1000 ticks)..."
  if ! "$BIN" --inputFile "$inst" -o "$out" -p 30000 -t 1000 -a 100 -s 1000 -c 3; then
    echo "  FAIL: $name exited non-zero"
    fail=1
    continue
  fi
  tasks=$(grep -o '"numTaskFinished":[0-9]*' "$out" | head -1 | cut -d: -f2 || echo 0)
  errs=$(grep -o '"numPlannerErrors":[0-9]*' "$out" | head -1 | cut -d: -f2 || echo 0)
  echo "  $name: tasks=$tasks planner_errors=$errs"
done

echo "bench_quick output dir: $OUT_DIR"
exit $fail
```

- [ ] **Step 2: Make executable**

```bash
chmod +x utils/bench_quick.sh
```

- [ ] **Step 3: Create Preprocess dry-run harness**

Create `utils/preprocess_dry_run.cpp`:

```cpp
// Standalone harness: loads a map file + extracts task endpoints from a task
// file, runs lorr::preprocess::run, prints timing + PrecomputedData summary.
// NOT compiled by default — build only for profiling work.
//
// Build with:
//   g++ -std=c++17 -O2 -fopenmp -I inc utils/preprocess_dry_run.cpp \
//       src/lorr_lib/*.cpp -o /tmp/preprocess_dry_run
//
// Run:
//   /tmp/preprocess_dry_run example_problems/maze.domain/maps/maze-32-32-2.map

#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "lorr_lib/Preprocess.h"

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: " << argv[0] << " <map-file>\n";
        return 1;
    }
    std::ifstream f(argv[1]);
    if (!f) { std::cerr << "cannot open " << argv[1] << "\n"; return 1; }
    std::string line;
    std::getline(f, line);  // "type octile" etc.
    std::getline(f, line);
    int rows = std::stoi(line.substr(line.find(" ") + 1));
    std::getline(f, line);
    int cols = std::stoi(line.substr(line.find(" ") + 1));
    std::getline(f, line);  // "map"

    std::vector<int> grid(rows * cols, 0);
    for (int r = 0; r < rows; ++r) {
        std::getline(f, line);
        for (int c = 0; c < cols && c < (int)line.size(); ++c) {
            grid[r * cols + c] = (line[c] == '.' || line[c] == 'G') ? 0 : 1;
        }
    }

    // Fake task endpoints: corners + center
    std::vector<int> tasks = {0, cols - 1, (rows - 1) * cols, rows * cols - 1, (rows / 2) * cols + cols / 2};

    lorr::PreprocessConfig cfg;
    cfg.max_keys = 1000;
    cfg.traffic_walks = 2000;
    cfg.walk_length = 100;

    auto t0 = std::chrono::steady_clock::now();
    auto pd = lorr::preprocess::run(grid, rows, cols, tasks, cfg);
    auto t1 = std::chrono::steady_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();

    std::cout << "map: " << argv[1] << " (" << rows << "x" << cols << ")\n";
    std::cout << "preprocess_ms: " << ms << "\n";
    std::cout << "key_cells: " << pd.key_cells.size() << "\n";
    std::cout << "h_table rows: " << pd.h_table.size() << "\n";
    std::cout << "traffic_map sum: ";
    float s = 0; for (float v : pd.traffic_map) s += v;
    std::cout << s << "\n";
    std::cout << "bottleneck_cells: " << pd.bottleneck_cells.size() << "\n";
    return 0;
}
```

- [ ] **Step 4: Run dry-run on maze**

```bash
g++ -std=c++17 -O2 -fopenmp -I inc utils/preprocess_dry_run.cpp src/lorr_lib/*.cpp -o /tmp/preprocess_dry_run
/tmp/preprocess_dry_run example_problems/maze.domain/maps/maze-32-32-2.map
```

Expected output includes `preprocess_ms: <number>`, nonzero key_cells, nonzero bottleneck_cells.

- [ ] **Step 5: Run dry-run on Iron Harvest (the stress test)**

```bash
/tmp/preprocess_dry_run example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map
```

Expected: completes without OOM. Note `preprocess_ms` timing for TODO.md update (scaling reference).

- [ ] **Step 6: Run quick bench to confirm nothing regressed**

```bash
./utils/bench_quick.sh
```

Expected: exits 0, tasks finished > 0 on each of maze/room/random_64.

- [ ] **Step 7: Commit**

```bash
git add utils/bench_quick.sh utils/preprocess_dry_run.cpp
git commit -m "Add quick-bench script + Preprocess dry-run harness"
```

---

## Task 15: Full test sweep + plan close-out

**Files:**
- Modify: `docs/lorr/TODO.md` (mark completed items)
- Modify: `docs/superpowers/plans/2026-04-16-week1-shared-infrastructure.md` (this file — mark all checkboxes)

- [ ] **Step 1: Run full ctest to confirm no regressions**

```bash
cd build && cmake -DBUILD_TESTS=ON .. && make && ctest --output-on-failure
```

Expected: all tests PASS, including the pre-existing `multi_step_plan_test`, `delay_generator_test`, `python_interface_test`.

- [ ] **Step 2: Refresh graphify graph (optional — post-commit hook already runs on each commit, this is for full re-cluster)**

```bash
cd .. && python3 -c "from graphify.watch import _rebuild_code; from pathlib import Path; _rebuild_code(Path('LORR26_Onsraa'))"
```

Expected: graph.json updated; no manual action required if git hooks already fired.

- [ ] **Step 3: Update `docs/lorr/TODO.md`**

Mark relevant P0 Preprocess items as `✅` in `/Users/teddyadmin/Developments/LORR/2026/docs/lorr/TODO.md`:
- Parallel BFS source sampling → ✅
- Random-walk traffic + prefix-sum → ✅
- Tarjan bottleneck detection → ✅
- Region classification → ✅
- SpatialIndex + CandidatePruner → ✅
- OnlineDelayEstimator scaffold → ✅
- v3.1.0 default baseline → ✅
- bench_quick script → ✅

- [ ] **Step 4: Commit TODO.md update + final plan close-out**

```bash
git add /Users/teddyadmin/Developments/LORR/2026/docs/lorr/TODO.md \
        docs/superpowers/plans/2026-04-16-week1-shared-infrastructure.md
git commit -m "Close out Week 1 shared infrastructure plan; update TODO"
```

- [ ] **Step 5: Open Plan 2 brainstorm (scheduler track)**

After this plan ships green on all tests + dry-run succeeds on Iron Harvest, invoke the `superpowers:writing-plans` skill again with the Scheduler-track sub-plan (CostMatrix, Assignment solvers, LNSRepair, `TaskScheduler::plan` integration).

---

## Self-review checklist (author)

- **Spec coverage**: every P0 item under Scheduler §4.3 (preprocessing) and §5.4 (OnlineDelayEstimator) from the design spec has a task. Scheduler P0 items like CostMatrix/Assignment/LNS are deferred to Plan 2 as designed. Executor P0 items deferred to Plan 3.
- **Placeholder scan**: no "TBD" / "TODO" / "similar to" references. Every step has actual code.
- **Type consistency**:
  - `PrecomputedData` is defined in Task 3 and referenced unchanged through Task 13.
  - `lorr::preprocess::*` namespace used consistently across Preprocess.h and all .cpp files.
  - `SpatialIndex::insert(id, cell)` matches its usage in `CandidatePruner`.
  - `OnlineDelayEstimator::observe_tick(int)` signature consistent with test expectations.
- **Spec requirement traceability**:
  - Spec §4.3 bullet "sparse heuristic + congestion prior + bottleneck + region class" → Tasks 4-8.
  - Spec §4.5 bullet "2-D bucket hash on grid coordinates" → Task 10.
  - Spec §4.5 bullet "KDTree fallback for non-grid topology" → not implemented in Plan 1 (minimal); note this deviation from spec — bucket hash alone is sufficient for grid maps; KDTree added only if non-grid topology appears in Phase 5.
  - Spec §5.4 OnlineDelayEstimator → Task 12.

### Deviation from spec

- Spec §4.5 mentions KDTree fallback for non-grid topology. LORR maps are all grid, so KDTree is skipped in Plan 1. Add to TODO.md 🟢 P2 only if later work introduces non-grid topology.
- Spec §4.3 mentions "on-demand A* fallback when errand cell not keyed". This fallback lives in `CostMatrix` (Plan 2), not here.

---

## Execution handoff

Plan complete and saved. Two execution options:

1. **Subagent-Driven (recommended)** — dispatch a fresh subagent per task, review between tasks, fast iteration.
2. **Inline Execution** — execute tasks in this session using `executing-plans`, batch execution with checkpoints.

Which approach?
