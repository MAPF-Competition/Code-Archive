# Warehouse Map Improvement Plan (v3 — 2026-03-25)

> **v2→v3 Root Cause**: v2のPhase 0 auto-detect AND条件は**両warehouseマップでFalse**。
> degree-2比率=0.24 (small), avg_vert_aisle_len=1.61 (small) / 1.93 (large)。
> 「長い垂直aisle」モデルが実マップ構造と根本的に一致しない。v3は実測データから再設計。

---

## 実マップ構造調査結果 (2026-03-25実測)

### Degree分布

| Map | Passable | deg-1 | deg-2 | deg-3 | deg-4 | d2比率 |
|-----|----------|-------|-------|-------|-------|--------|
| warehouse_small (33x57) | 1277 | 0 | 306 | 288 | 683 | 0.240 |
| warehouse_large (140x500) | 38586 | 0 | 24720 | 2506 | 11360 | 0.641 |
| random (32x32) | 819 | 20 | 161 | 354 | 284 | 0.197 |
| Paris (256x256) | 47240 | 226 | 2318 | 4208 | 40464 | 0.049 |
| brc202d (481x530) | 43151 | 234 | 1585 | 5708 | 35624 | 0.037 |
| sortation (140x500) | 54320 | 0 | 30932 | 1880 | 21508 | 0.569 |

### warehouse_smallの構造 (実マップ分析)

```
Col 11 vertical trace through shelf zone (rows 7-27):
  Row 7:  "." (deg>=3, SSS.SSS crossing)
  Row 8:  "S" (deg=2, S between two @@@ blocks)
  Row 9:  "S" (deg=2, S between two @@@ blocks)
  Row 10: "." (deg>=3, SSS.SSS crossing)
  Row 11: "S" (deg=2, between @@@ blocks)
  Row 12: "S" (deg=2, between @@@ blocks)
  Row 13: "." (deg>=3, SSS.SSS crossing)
  ...repeating pattern
```

**重要な発見**: 垂直通路はdeg-2セル(S)とdeg>=3セル(.)が交互。
deg-2連結成分は1-2セル。「長いaisle」は存在しない。

### v2 Auto-Detect AND条件の検証

| Condition | warehouse_small | warehouse_large | 判定 |
|-----------|-----------------|-----------------|------|
| d2_ratio >= 0.30 | **0.240 (FAIL)** | 0.641 (PASS) | smallで失敗 |
| avg_vert_aisle_len >= 5 | **1.61 (FAIL)** | **1.93 (FAIL)** | 両方失敗 |
| corridor_rows >= 2 | 10 (PASS) | 16 (PASS) | |
| periodic spacing | FAIL | PASS | smallで失敗 |
| **ALL** | **FALSE** | **FALSE** | **両方検出不能** |

**結論: v2 Phase 0は設計破綻。warehouse_small/largeの両方を検出できない。**

---

## Planner/Executor実装からの知見

### 1. Plannerは既にtraffic-awareなguide pathを持つ

`search.cpp` (A*) のコスト計算:
```cpp
// Contraflow: (my direction flow + 1) * (opposite direction flow)
temp_op = (flow[curr->id].d[d]+1) * flow[next].d[(d+2)%4];

// Vertex congestion: total outgoing flow at next vertex
temp_vertex = 1;
for (int j=0; j<4; j++) temp_vertex += flow[next].d[j];
all_vertex_flow += (temp_vertex-1) / 2;
```

`TrajLNS.flow`: `vector<Int4>` — 各セルの4方向フロー数。
`frank_wolfe()`: iterativeにagentのguide pathを再最適化してフロー集中を解消。

**→ Plannerは既にcontraflow + vertex congestionを最小化。
  Scheduler側のtraffic costはPlannerと重複するリスクがある。
  Schedulerの役割はtraffic routingではなく、task allocationの質の改善。**

### 2. PIBTの挙動

`pibt.cpp` causalPIBT:
- 近傍セルをheuristic距離でソート
- Tie-break: 現在の向きの延長方向を優先 (`orien_next_v`)
- ランダムtie-break
- Push chain: 行先に他agentがいれば再帰的にpush

**→ PIBTは「deadlock」にはならない（完了性あり）が、narrow passageでのpush chainは
  多数tickを消費し、throughputを大きく落とす。**

### 3. Orientation (回転) コスト

`State.orientation`: 0=east, 1=south, 2=west, 3=north
- FW: orientation方向に1セル移動 (1 tick)
- CR: 時計回り90° (1 tick, 移動なし)
- CCR: 反時計回り90° (1 tick, 移動なし)

**現在のSchedulerの距離推定(`fast_distance`, `manhattan_distance`, `get_h`)は
全てorientation無視。** distance=2のタスクに回転2 tick追加 = 100%誤差。

### 4. Executorのデータフロー

```
Scheduler → proposed_schedule → Entry::update_goal_locations → goal_locations
                                                                     ↓
                                                              Planner → Plan (actions)
                                                                     ↓
                                                              Executor → TPG → GO/STOP
                                                                     ↓
                                                              Simulator → move()
```

- SchedulerのアウトプットはタスクID (`proposed_schedule[agent] = task_id`)
- Plannerはgoal_locationsを見てguide path + PIBT
- ExecutorはTPG依存グラフでGO/STOP判定
- **TPG/predicted_states/staged_actionsは絶対に触れない**

### 5. 利用可能な情報 (Schedulerから見える)

毎plan cycleでSchedulerがアクセスできるデータ:
- `env->curr_states[i].location` — 全agentの現在位置
- `env->curr_states[i].orientation` — 全agentの現在向き
- `env->goal_locations[i]` — 全agentの現在ゴール
- `env->curr_task_schedule[i]` — 現在の割り当て
- `env->task_pool[tid]` — タスク情報
- `env->new_freeagents` — 新規空きagent
- `env->new_tasks` — 新規タスク
- `env->map` — マップ (変化しない)
- `g_landmark_oracle` — 距離推定

---

## 設計原則 (v3)

1. **Schedulerの役割はtask allocation。traffic routingはPlannerに任せる。**
2. **観測ベース**: curr_statesから直接congestion計算。predicted flow stateを維持しない。
3. **マップ名ベース検出**: `env->map_name`で100%確実。構造スコアはfallback。
4. **短いnarrow segment**: 1-2セルのdeg-2セグメントが実態。長いaisle前提を捨てる。
5. **Rotation-aware**: 距離推定に回転コストを含める。
6. **Time budget最優先**: Plannerに時間を渡す。Schedulerは最小限の計算で。
7. **Plannerのflow最適化と衝突しない**: Schedulerはarea-level分散、Plannerはpath-level最適化。

---

## Architecture (v3)

```
             Preprocessing (30min budget)
                     |
    +----------------+----------------+
    |                |                |
LandmarkOracle  MapClassifier    Bottleneck
(existing)      (NEW: Phase A)   Hotspot Map
    |                |            (NEW: Phase A)
    +-------+--------+-------+
            |                |
    Observed Congestion   Zone Task Index
    (Phase B: per cycle)  (Phase C)
            |                |
            +-------+--------+
                    |
         Task Cost + Rotation
         (Phase D: per candidate)
                    |
         2-Round Batch Assignment
         (Phase E)
                    |
         Reallocation (existing)
                    |
         proposed_schedule
```

---

## Phase A: Map Classification + Bottleneck Hotspot

### Goal
Reliable map classification + precompute congestion-prone cells.

### A1: Map Name Detection (Primary)

```cpp
// In TaskScheduler::initialize()
std::string map_hint = extract_map_name(env->map_name);
// map_hint = "warehouse_small", "warehouse_large", "Paris_1_256", etc.

enum MapType { MAP_WAREHOUSE_SMALL, MAP_WAREHOUSE_LARGE,
               MAP_SORTATION, MAP_UNKNOWN_WAREHOUSE, MAP_OTHER };

MapType detect_map_type(const std::string& name) {
    if (name.find("warehouse") != std::string::npos) {
        int area = env->rows * env->cols;
        return (area > 50000) ? MAP_WAREHOUSE_LARGE : MAP_WAREHOUSE_SMALL;
    }
    if (name.find("sortation") != std::string::npos)
        return MAP_SORTATION;
    return MAP_OTHER;
}
```

**Rationale**: 大会の5マップは名前が既知。100% reliable。

### A2: Structural Score Fallback (未知マップ用)

```
warehouse_score =
    0.25 * clamp(d2_ratio / 0.30, 0, 1)         // narrow passage density
  + 0.25 * clamp(shelf_block_ratio / 0.20, 0, 1) // obstacle block regularity
  + 0.25 * (has_boundary_endpoints ? 1 : 0)       // E cells on boundary
  + 0.25 * clamp(periodic_score, 0, 1)            // repeating pattern

is_warehouse_like = (warehouse_score >= 0.5)
```

**注意**: この判定は名前ベースが使えない場合のみ。
名前ベースが使える場合はstructural scoreは計算不要。

### A3: Bottleneck Hotspot Map (precompute)

既存の`bottleneck_score` (degree-based)を拡張。
narrow segmentとintersectionを識別:

```cpp
// In TaskScheduler::initialize(), after degree computation:
// Identify narrow segments: deg-2 cells between deg>=3 intersections
// Identify intersection cells: deg >= 3

struct NarrowSegment {
    int cell_a;                // deg>=3 intersection
    int cell_b;                // deg>=3 intersection
    std::vector<int> cells;    // deg-2 cells between a and b (1-2 cells typical)
    int width;                 // always 1 for warehouse
};

std::vector<NarrowSegment> narrow_segments;
std::vector<int> cell_to_segment;  // cell -> segment_id, -1 if not in segment
std::vector<bool> is_intersection; // deg >= 3

// For warehouse maps: also identify shelf zones, corridors, endpoint areas
// Using row/column patterns from actual map structure
```

**計算量**: O(V+E), 初期化時1回のみ。warehouse_large (70K cells)でも < 10ms。

### A4: Zone Classification (warehouse-specific)

warehouseマップの場合、cell_to_zoneをmap構造から直接計算。

**Zone定義は実装が唯一の真実。** 以下の擬似コードの出力をinitログでダンプし、
文書はそのダンプに合わせて更新する。文書先行・実装後追いにしない。

**擬似コード実行結果 (warehouse_small 33x57)**:
```
Total: 61 zones (3 non-shelf + 58 shelf)
  ENDPOINT:  140 cells
  CORRIDOR:   98 cells
  ACCESS:    282 cells
  Shelf zones: 58 zones, min=1, max=28, median=15 cells
  ※ 8 zones が 1-2 cells — これらは隣接zoneにマージすべき
```

**マージ後の目標**: ~50 zones, min >= 3 cells/zone

```
Zone types (base, 3 zones):
  ZONE_ENDPOINT  = rows 0-2, rows 31-32 (boundary E cells)
  ZONE_CORRIDOR  = row 3, row 29 (cross-corridor)
  ZONE_ACCESS    = rows 4-6, rows 27-28 (access area)

Shelf zone subdivision (4-col × ~3-row group, ~50 zones):
  ZONE_SHELF_{row_group}_{col_group}
  - col_group = c / 4
  - row_group = (r - shelf_start) / shelf_repeat
  - 1-2 cell zones are merged into nearest neighbor
```

**warehouse_largeの場合**: 同じパターンのスケール版。
shelf_start / shelf_repeat をmap scanで検出。

```cpp
void classify_warehouse_zones(int rows, int cols, MapType type) {
    // Step 1: Detect shelf structure parameters
    int shelf_start = detect_first_shelf_row(env->map, rows, cols);
    int shelf_repeat = detect_shelf_row_period(env->map, rows, cols, shelf_start);
    int col_divisor = 4;
    int max_col_groups = (cols + col_divisor - 1) / col_divisor;

    // Step 2: Classify cells
    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < cols; c++) {
            if (env->map[r*cols+c] == 1) continue;
            int loc = r * cols + c;
            if (r <= 2 || r >= rows-2)
                cell_zone[loc] = ZONE_ENDPOINT;
            else if (r == 3 || r == rows-4)
                cell_zone[loc] = ZONE_CORRIDOR;
            else if ((r >= 4 && r < shelf_start) ||
                     (r > rows-shelf_start-1 && r < rows-4))
                cell_zone[loc] = ZONE_ACCESS;
            else {
                int col_group = c / col_divisor;
                int row_group = (r - shelf_start) / shelf_repeat;
                cell_zone[loc] = ZONE_SHELF_BASE
                    + row_group * max_col_groups + col_group;
            }
        }
    }

    // Step 3: Merge tiny zones (< 3 cells) into nearest neighbor
    merge_tiny_zones(cell_zone, env->map, rows, cols, /*min_size=*/3);

    // Step 4: Build zone metadata
    num_zones = count_unique(cell_zone);
    build_zone_adjacency();
    build_zone_passable_count();
    build_zone_border_segments();

    // Step 5: Log (this is the single source of truth)
    std::cerr << "[ZoneClassifier] zones=" << num_zones
              << " shelf_zones=" << count_shelf_zones()
              << " min_size=" << min_zone_size()
              << " max_size=" << max_zone_size()
              << std::endl;
    // Dump full zone map for verification
    dump_zone_map_to_stderr();  // debug only, disabled in production
}
    // warehouse_large: detect shelf_start/shelf_repeat from row patterns
    // (scan for first row with S@@@S pattern, measure period)
}
```

### Measurement
- Log: `[MapClassifier] name="{}" type={} warehouse_score={:.2f}`
- Log: `[Bottleneck] narrow_segments={} intersections={} zones={}`
- Verify: 全5マップでclassification正しいことを確認

### Confusion Matrix (実装前に確認)

| | Detected WH | Not detected |
|--|-------------|-------------|
| **Actual WH** | warehouse_small, warehouse_large | (none) |
| **Not WH** | (none) | random, Paris, brc202d, sortation |

名前ベースなら100%正確。sortationもwarehouseとは別扱い。

### Estimated Time: 2-3 hours

---

## Phase A.5: warehouse_large Baseline

### Goal
warehouse_large baseline + scheduler time budget確認

### Actions
```bash
make remote-bench PROBLEM=warehouse_large_5000 TICKS=5000
make remote-bench PROBLEM=warehouse_large_5000 TICKS=1000
```

### 確認項目
- numTaskFinished (5000 ticks)
- Scheduler wall-clock time per plan cycle
- Current (agent, task) pair evaluation count
- LandmarkOracle status on warehouse_large
- Memory usage

### Gate: これが通るまで Phase B に進まない

### Estimated Time: 1 hour

---

## Phase B: Observed Congestion Tracking

### Goal
curr_statesから直接観測congestionを計算。
predicted flow stateを維持しない（stale問題を根本回避）。

### Hypothesis
**Gate G-Bで判定。倍率予測はしない。**

### Why "Observed" not "Predicted"

v2のpredicted flow問題点 (レビュー指摘+コード確認):
1. assignment時にrecord → agentはまだそのaisleに入っていない (ghost flow)
2. Plannerがdetour → predicted pathと実際のpathが乖離
3. task完了のdecrement漏れ → ghost flow蓄積
4. Plannerの`frank_wolfe()`がpathを変更 → Schedulerの予測と矛盾

Observed approachの利点:
1. `curr_states[i].location`は毎tick実測値 → 100%正確
2. `goal_locations[i]`は現在のゴール → 行き先も正確
3. 計算は毎plan cycleでO(A) → stale問題なし

### Algorithm

```cpp
struct ObservedCongestion {
    // === Observed (from curr_states, rebuilt every cycle) ===
    std::vector<int> zone_agent_count;     // agents currently IN this zone
    std::vector<int> zone_inbound_count;   // agents heading TO this zone (from goal_locations)
    std::vector<int> zone_free_agent_count;// FREE agents in this zone (for supply/demand)
    std::vector<int> zone_free_task_count; // free tasks in this zone
    std::vector<int> segment_load;         // agents currently ON this narrow segment

    // === Committed future (updated incrementally per assignment in round) ===
    std::vector<int> zone_committed_pickup;   // round内で確定: pickupに向かう数
    std::vector<int> zone_committed_delivery; // round内で確定: deliveryに向かう数

    int num_zones = 0;
    int num_segments = 0;

    // Full rebuild: called once at cycle start. O(A + T)
    void rebuild(SharedEnvironment* env,
                 const std::vector<int>& cell_zone,
                 const std::vector<int>& cell_to_segment,
                 const std::unordered_set<int>& free_agents_set,
                 const std::unordered_set<int>& free_tasks_set,
                 int nz, int ns) {
        num_zones = nz;
        num_segments = ns;
        zone_agent_count.assign(nz, 0);
        zone_inbound_count.assign(nz, 0);
        zone_free_agent_count.assign(nz, 0);
        zone_free_task_count.assign(nz, 0);
        segment_load.assign(ns, 0);
        zone_committed_pickup.assign(nz, 0);
        zone_committed_delivery.assign(nz, 0);

        // O(A): scan all agents
        for (int i = 0; i < env->num_of_agents; i++) {
            int loc = env->curr_states[i].location;
            int zone = cell_zone[loc];
            zone_agent_count[zone]++;

            if (free_agents_set.count(i))
                zone_free_agent_count[zone]++;

            int seg = cell_to_segment[loc];
            if (seg >= 0) segment_load[seg]++;

            if (!env->goal_locations[i].empty()) {
                int goal_zone = cell_zone[env->goal_locations[i][0].first];
                zone_inbound_count[goal_zone]++;
            }
        }

        // O(T): count free tasks per zone
        for (int tid : free_tasks_set) {
            auto it = env->task_pool.find(tid);
            if (it != env->task_pool.end() && !it->second.locations.empty()) {
                int zone = cell_zone[it->second.locations[0]];
                zone_free_task_count[zone]++;
            }
        }
    }

    // Incremental: called after each assignment commit in batch round. O(1)
    void commit_assignment(int pickup_zone, int delivery_zone) {
        zone_committed_pickup[pickup_zone]++;
        zone_committed_delivery[delivery_zone]++;
        zone_free_task_count[pickup_zone] =
            std::max(0, zone_free_task_count[pickup_zone] - 1);
    }

    // Accessors for cost functions
    float pickup_pressure(int zone) const {
        return static_cast<float>(zone_agent_count[zone]
                                + zone_inbound_count[zone]
                                + zone_committed_pickup[zone]);
    }
    float delivery_pressure(int zone) const {
        return static_cast<float>(zone_committed_delivery[zone]);
    }
    float free_supply(int zone) const {
        return static_cast<float>(zone_free_agent_count[zone]);
    }
};
```

### State更新ルール (end-to-end)

| タイミング | 更新対象 | 方法 |
|-----------|---------|------|
| Cycle開始 | 全フィールド | `rebuild()` O(A+T) |
| Round内commit | `zone_committed_pickup/delivery`, `zone_free_task_count` | `commit_assignment()` O(1) |
| Round間 | なし (observed部分はcurr_statesベースで静的) | — |
| Cycle終了 | なし (次cycleでrebuild) | — |

**observed (zone_agent_count, segment_load) は cycle内で不変。**
**committed (zone_committed_pickup/delivery) は round内で累積。**
この分離により、stale stateの混入を防ぐ。

### Integration with compute_task_cost()

Phase Bでは`ObservedCongestion`のデータ構造を導入し`rebuild()`を毎cycle実行するが、
**costへの統合はPhase Dで行う**。Phase B単独ではcostに影響しない（infra only）。

Phase Dで追加されるcost項目:
- `zone_congestion_cost()` — D2: `obs.pickup_pressure()` / `obs.delivery_pressure()` 使用
- `narrow_penalty()` — D3: `obs.segment_load` + `zone_path_segments` 使用
- `supply_demand_cost()` — D4: `obs.free_supply()` / `obs.zone_free_task_count` 使用
- `rotation_cost_estimate()` — D1: orientation情報のみ（obs不使用）

Phase Bのログで`ObservedCongestion`の値が妥当であることを確認してからPhase Dに進む。

### Measurement
- Log every 100ts: `[ObsCongestion] ts={} max_zone={} avg_zone={:.1f} overloaded={}`
- Log every 100ts: `[ObsCongestion] ts={} zone_loads=[z0:{},z1:{},...]`
- Compare: throughput per 500-tick window vs baseline

### Success Criteria (= Gate G-B)
- Congestion data is accurate (spot-check vs actual agent positions)
- Computation time < 1ms per plan cycle
- Gate pass → Phase C進行。

### Estimated Time: 2-3 hours

---

## Phase C: Zone-Based Candidate Pruning

### Goal
O(A*T) → O(A*K) by zone-based task shortlist + global rescue.

### Hypothesis
**Gate G-Cで判定。倍率予測はしない。**

### Algorithm

#### C1: Zone Task Index (updated per plan cycle, O(T))

```cpp
// Map: zone_id -> list of free task_ids in that zone
std::vector<std::vector<int>> zone_free_tasks;

void rebuild_zone_task_index() {
    for (auto& v : zone_free_tasks) v.clear();
    for (int tid : free_tasks) {
        int pickup_loc = env->task_pool[tid].locations[0];
        int zone = cell_zone[pickup_loc];
        zone_free_tasks[zone].push_back(tid);
    }
}
```

#### C2: Candidate Selection (per agent, O(K))

```cpp
std::vector<int> get_candidates(int agent_id, int agent_loc, int K_local, int K_global) {
    std::vector<int> candidates;
    int agent_zone = cell_zone[agent_loc];

    // Tier 1: same zone
    for (int tid : zone_free_tasks[agent_zone]) {
        candidates.push_back(tid);
    }

    // Tier 2: adjacent zones (precomputed adjacency)
    if (candidates.size() < K_local) {
        for (int adj_zone : zone_adjacency[agent_zone]) {
            for (int tid : zone_free_tasks[adj_zone]) {
                candidates.push_back(tid);
                if (candidates.size() >= K_local) break;
            }
            if (candidates.size() >= K_local) break;
        }
    }

    // Tier 3: expand to distance-2 zones if needed
    if (candidates.size() < K_local / 2) {
        // ... expand further
    }

    // Global rescue: deterministic top-N by lower bound
    // free_tasks is std::unordered_set — iteration order is hash-dependent.
    // To ensure reproducibility, scan ALL free tasks and keep a fixed-size
    // min-heap of K_global best candidates by lower bound.
    // Tie-break: smaller task_id first (deterministic).
    if (K_global > 0 && free_tasks.size() > candidates.size()) {
        struct LightCandidate {
            float lb; int tid;
            bool operator>(const LightCandidate& o) const {
                return lb != o.lb ? lb > o.lb : tid > o.tid;  // min-heap
            }
        };
        // Fixed-size max-heap to keep top K_global (smallest lb)
        std::priority_queue<LightCandidate, std::vector<LightCandidate>,
                            std::less<LightCandidate>> heap;
        for (int tid : free_tasks) {
            int pickup = env->task_pool[tid].locations[0];
            float lb = fast_distance(agent_loc, pickup);
            if ((int)heap.size() < K_global) {
                heap.push({lb, tid});
            } else if (lb < heap.top().lb ||
                       (lb == heap.top().lb && tid < heap.top().tid)) {
                heap.pop();
                heap.push({lb, tid});
            }
        }
        // Extract (order doesn't matter, just add to candidates)
        while (!heap.empty()) {
            candidates.push_back(heap.top().tid);
            heap.pop();
        }
    }

    return candidates;
}
```

#### C3: Parameters

```
K_local  = 16 (warehouse_small), 12 (warehouse_large)
K_global = 8  (warehouse_small), 4  (warehouse_large)
K_total max = 32 (warehouse_small), 20 (warehouse_large)
```

#### C4: Fallback

非warehouseマップまたはK_total取得後にcandidate不足の場合:
→ 既存の全数評価 or distance_cap評価にfallback。

### 計算量

```
zone_task_index rebuild: O(T) per cycle
local candidate selection: O(K_local) per agent (zone lookup)
global rescue (top-N heap): O(T * log(K_global)) per agent
total per cycle: O(T + A * (K_local + T*log(K_global)))

warehouse_small: O(T + 200 * (16 + T*log(8)))
  T~100: ~200 * (16 + 100*3) = ~63K ops — trivial
warehouse_large: O(T + 5000 * (12 + T*log(4)))
  T~1000: ~5000 * (12 + 1000*2) = ~10M ops — still fast (<5ms)

Note: global rescueが重い場合、K_global=0 にfallbackして
zone-only pruningに切り替え可能。
```

### Measurement
- Log every 100ts: `[CandPrune] ts={} avg_local={} avg_global={} avg_total={}`
- Log: `[CandPrune] wall_time={}us`
- Compare: throughput vs Phase B

### Success Criteria (= Gate G-C)
- Scheduler wall-clock time 30%減 on warehouse maps
- Throughput回帰なし (rescue shortlistがedge case捕捉)
- Gate pass → Phase D進行。

### Estimated Time: 3-4 hours

---

## Phase D: Congestion-Aware + Rotation-Aware Task Cost

### Goal
compute_task_cost()にobserved congestion + rotation estimateを追加。
Plannerのflow最適化とは異なるレベル（area vs path）で分業。

### Hypothesis
**Gate G-Dで判定: steady-state > 10/100t (現在8/100t)。倍率予測はしない。**

### Rationale: SchedulerとPlannerの分業

```
Scheduler (area-level):
  "Agent Aにはzone XのタスクではなくZone Yのタスクを振る"
  → 同じエリアに大量のagentが集中するのを防ぐ
  → Plannerが解消できない「根本的な供給過多」を事前に回避

Planner (path-level):
  "Agent Aはpath X→Y→ZではなくX→W→Zを通る"
  → contraflow回避、vertex congestion回避
  → guide path最適化 (Frank-Wolfe)
```

**→ Schedulerが「どこに送るか」を最適化し、Plannerが「どう行くか」を最適化。
  両者は補完関係であり、重複ではない。**

### D1: Rotation Cost Estimate

```cpp
// O(1) per candidate
static float rotation_cost_estimate(int agent_loc, int agent_orientation,
                                     int target_loc, int cols) {
    if (agent_loc == target_loc) return 0.0f;

    // Direction from agent to target
    int dr = (target_loc / cols) - (agent_loc / cols);
    int dc = (target_loc % cols) - (agent_loc % cols);

    int needed_orientation = -1;
    if (std::abs(dc) >= std::abs(dr)) {
        needed_orientation = (dc > 0) ? 0 : 2;  // east or west
    } else {
        needed_orientation = (dr > 0) ? 1 : 3;  // south or north
    }

    int diff = std::abs(needed_orientation - agent_orientation);
    if (diff == 3) diff = 1;  // wrap-around (e.g., 0 vs 3)
    // diff: 0=no turn, 1=90°, 2=180°

    return static_cast<float>(diff);  // each turn = ~1 tick
}
```

### D2: Zone Congestion Cost

**v3.3: ratio方式 + pickup_zoneのみ + soft_cap + clamp**

3回の実験 (v3.0=弱すぎ, v3.1=強すぎ, v3.2=sqrt未検証) から学んだ設計原則:
1. penalty は距離項の「補正」であり「主役」ではない → clamp必須
2. 絶対excess (load-cap) は zone sizeに依存して壊れる → ratio正規化
3. delivery/narrow path は予測不確実 → まず pickup_zone のみ
4. ACCESS zone は全agentが通過 → soft_cap (1.2x) で過敏を防止

```cpp
// D2: Zone congestion — ratio-based, pickup only, clamped
float zone_congestion_cost(int pickup_loc,
                           const WarehouseOpt& wopt,
                           const ObservedCongestion& obs) {
    int pz = wopt.cell_zone[pickup_loc];
    if (pz < 0 || pz >= wopt.num_zones) return 0.0f;

    float load = obs.pickup_pressure(pz);
    float cap = std::max(1.0f,
        static_cast<float>(wopt.zone_passable_count[pz]) / ZONE_CAP_DIV);
    float soft_cap = cap * 1.2f;  // 20% headroom before penalty kicks in

    float excess = std::max(0.0f, load - soft_cap);
    float ratio = excess / std::max(1.0f, soft_cap);

    // clamp: congestion は距離項の 30-50% を超えない
    return std::min(PARAM_ALPHA * ratio, MAX_CONGESTION_PENALTY);
}
```

D3 (narrow_penalty) と D2 delivery 側は一旦無効化。
pickup_zone congestion のみで効果を確認してから再有効化する。

### D3: Narrow Segment Penalty (path-proxy)

候補taskごとに異なるpenaltyを出すために、agent_zone → pickup_zone の
**zone graph最短路上にあるborder segmentのみ**を参照する。

```cpp
// Precomputed at init: zone graph shortest paths (small graph, << 100 nodes)
// zone_path_segments[from_zone][to_zone] = list of segment_ids on shortest zone path
std::vector<std::vector<std::vector<int>>> zone_path_segments;

float narrow_penalty(int agent_loc, int pickup_loc, int delivery_loc,
                     const ObservedCongestion& obs) {
    int az = cell_zone[agent_loc];
    int pz = cell_zone[pickup_loc];
    int dz = cell_zone[delivery_loc];

    float penalty = 0.0f;

    // Agent -> Pickup path segments
    if (az != pz) {
        const auto& segs = zone_path_segments[az][pz];
        for (int seg_id : segs) {
            float excess = std::max(0.0f,
                static_cast<float>(obs.segment_load[seg_id]) - 2.0f);
            penalty += excess;
        }
    }

    // Pickup -> Delivery path segments
    if (pz != dz) {
        const auto& segs = zone_path_segments[pz][dz];
        for (int seg_id : segs) {
            float excess = std::max(0.0f,
                static_cast<float>(obs.segment_load[seg_id]) - 2.0f);
            penalty += 0.6f * excess;  // delivery leg is weighted less
        }
    }

    return BETA * penalty;
}
```

**識別力**: 同じagent_zoneから出る2つの候補task A (pickup_zone=X) と B (pickup_zone=Y) は
異なるzone_path_segments を通るため、異なるpenaltyが出る。
zone_path_segmentsはinit時に前計算 (小グラフ上のBFS、O(Z^2) where Z~50)。

### D4: Supply/Demand Balance

**supplyはfree agent + committed inbound (busy agentは含まない)**。
`zone_agent_count`は混雑指標（Phase D2で使用）であり、supplyではない。

```cpp
float supply_demand_cost(int pickup_zone,
                         const ObservedCongestion& obs) {
    // Supply = free agents in zone + agents committed to this zone in current round
    // NOT zone_agent_count (which includes busy agents)
    float supply = obs.free_supply(pickup_zone)
                 + static_cast<float>(obs.zone_committed_pickup[pickup_zone]);
    float demand = static_cast<float>(obs.zone_free_task_count[pickup_zone]);

    if (demand <= 0) return 0.0f;

    float ratio = supply / demand;

    // Oversupplied: many free agents heading here, few tasks left
    if (ratio > 2.0f)
        return DELTA * (ratio - 1.0f);

    // Undersupplied: many tasks, few free agents
    if (ratio < 0.5f)
        return -DELTA * 0.5f * (1.0f - ratio);

    return 0.0f;
}
```

**既存コードとの整合**: `RegionFeatures::agent_supply` (TaskScheduler.cpp:148) は
`free_agents` のみカウント。v3の `free_supply()` も同じ定義（free agentのみ）。

### D5: 既存Penaltyとの統合

warehouseマップ検出時の調整:

```cpp
if (is_warehouse) {
    // degree-2 bottleneck: traffic costがnarrow segment penaltyで代替
    // → degree-2セルのbottleneck_scoreを減衰
    for (int loc = 0; loc < map_size; loc++) {
        if (cell_degree[loc] == 2 && cell_to_segment[loc] >= 0) {
            bottleneck_score[loc] *= 0.3f;
        }
    }
    // eff_congestion_penalty: 非segment領域（corridor, open space）は維持
    // region distance penalty: 維持（目的が異なる）
}
```

### D6: Full Cost Integration

```cpp
float compute_task_cost_v3(/* existing args */ ) {
    float total = /* existing cost (segment, region, guidance, density) */;

    if (is_warehouse) {
        // Rotation (always cheap: O(1))
        total += W_ROTATION * rotation_cost_estimate(
            agent_loc, env->curr_states[agent_id].orientation,
            task_locs[0], cols);

        // Zone congestion (observed, O(1) lookup)
        total += zone_congestion_cost(task_locs[0], task_locs.back(), obs);

        // Narrow segment penalty (O(zone border segments) ~ O(1))
        total += narrow_penalty(agent_loc, task_locs[0], obs);

        // Supply/demand (O(1) lookup)
        total += supply_demand_cost(cell_zone[task_locs[0]], obs);
    }

    return total;
}
```

### Parameters

**v3初期値 (ALPHA=3.0等) は PlanViz実測で不足と判明 (2026-03-25)。**

#### 不足の根拠 (PlanViz + 実測)

warehouse_small 1000t / 5000t のPlanViz観察:
- shelf zone中央にagentが密集し、1-cell narrow passageで渋滞
- Phase D初期値 (ALPHA=2.0, capacity=passable/4) で 420→426 (+1.4%) — ほぼ改善なし

原因: **congestion penalty << distance差**
- base distance (BFS/landmark): nearest task ~5-15, alternative ~15-30 → 差10-15
- zone congestion penalty: ALPHA(2.0) × excess(~3) = 6 → 差を埋められない
- zone capacity = passable/4: shelf zone (3-28 cells) → capacity 1-7
  → 200 agents / 84 zones = avg 2.4/zone で多くのzoneがcapacity以下 → penalty=0

#### 必要なpenalty水準

agentを10 ticks遠いが空いているzoneのタスクに振るには penalty >= 10 必要。
excess=2-3のzoneで penalty=10-24 を出すには **ALPHA >= 5.0** が必要。
加えて **capacity基準を厳しくして** overload判定を多くのzoneで発火させる。

#### 修正後パラメータ (v3.3)

v3.0(弱), v3.1(過剰), v3.2(sqrt未検証) の3回の失敗から:
**ratio正規化 + soft_cap + clamp + pickup_zoneのみ** に変更。

| Parameter | v3.0 | v3.1 | **v3.3** | Range | 修正理由 |
|-----------|------|------|----------|-------|----------|
| ALPHA | 2.0 | 8.0 | **12.0** | 8-20 | ratio方式: penalty=ALPHA*ratio。ratio~0.4でpenalty~5 |
| BETA (narrow) | 1.0 | 3.0 | **0 (無効)** | — | まず pickup のみで効果確認 |
| DELTA (S/D) | 1.0 | 2.0 | **2.0** | 1-5 | 維持 |
| W_ROTATION | 1.0 | 1.0 | **1.0** | 0.5-3 | 維持 |
| capacity divisor | 4 | 8 | **6** | 4-12 | passable/6 |
| soft_cap multiplier | — | — | **1.2** | 1.0-1.5 | 20% headroom |
| penalty clamp | — | — | **15.0** | 10-20 | distance項の30-50%以内に抑制 |
| penalty shape | linear | linear | **ratio** | — | excess/soft_cap で zone size 正規化 |
| delivery congestion | on | on | **off** | — | まず pickup のみ |
| narrow_penalty | on | on | **off** | — | まず pickup のみ |

### Measurement
- Log every 100ts: `[CostV3] ts={} avg_rotation={:.1f} avg_zone_cong={:.1f} avg_narrow={:.1f}`
- Log every 100ts: `[CostV3] ts={} throughput_last100={}`
- Compare: throughput per 500-tick window vs Phase C

### Success Criteria (= Gate G-D)
- Steady-state throughput (ticks 1000-5000): **>10 tasks/100t** (vs current ~8)
- Non-warehouse maps: no regression (< 2%)
- Gate pass → Phase E進行。Gate fail → パラメータ調整 or rollback。

### Estimated Time: 4-6 hours

---

## Phase E: 2-Round Batch Assignment

### Goal
1-pass sort-and-assign → 2-round batch。
Round間でobserved congestionを更新し、後続assignmentが先行のcongestionを反映。

### Hypothesis
**Gate G-Eで判定。倍率予測はしない。**

### Why 2 rounds, not 4

- warehouse_large (5000 agents): 4 rounds × O(A*K) = 計算量が倍増
- 3-4 round目の改善は漸減 (diminishing returns)
- Observed congestionの更新はzone_agent_count + zone_inbound_countのincrementで
  O(1) per assignment → 2 round間の更新はO(committed_agents)
- Time budgetが厳しい場合はround 2をスキップ

### Algorithm

```
round_1:
    obs.update(env, ...)  // O(A)
    rebuild_zone_task_index()  // O(T)
    for each free_agent:
        candidates = get_candidates(agent, K)
        best = argmin(compute_task_cost_v3(agent, task, obs) for task in candidates)
        tentative[agent] = (best_task, best_cost)

    // Resolve conflicts: same task claimed by multiple agents
    task_claims: map<task_id, list<(agent, cost)>>
    for (agent, (task, cost)) in tentative:
        task_claims[task].push_back({agent, cost})

    for (task, claims) in task_claims:
        winner = min_cost(claims)
        commit(winner)
        // Incremental state update via commit_assignment():
        pickup_zone = cell_zone[task_pickup]
        delivery_zone = cell_zone[task_delivery]
        obs.commit_assignment(pickup_zone, delivery_zone)
        //   → zone_committed_pickup[pickup_zone]++
        //   → zone_committed_delivery[delivery_zone]++
        //   → zone_free_task_count[pickup_zone]--

    remaining_agents = losers + unmatched

round_2:
    if time_remaining < 3ms: skip
    // remaining_agents re-evaluate with updated obs
    // obs now reflects round 1 commits (pickup, delivery, task count)
    for each remaining_agent:
        candidates = get_candidates(agent, K, remaining_tasks)
        best = argmin(compute_task_cost_v3(agent, task, obs))
        assign(agent, best)
        obs.commit_assignment(cell_zone[task_pickup], cell_zone[task_delivery])

fallback:
    // Any still-unmatched agents: direct greedy (existing code)
```

### Integration

`TaskScheduler::plan()`のmain assignment block (lines ~673-810)を置換。
既存の`try_reallocation()` (swap/steal)はそのまま最後に実行。

### Measurement
- Log every 100ts: `[BatchAssign] ts={} round1_committed={} round2_committed={} fallback={}`
- Log: `[BatchAssign] wall_time={}ms budget={}ms`

### Success Criteria (= Gate G-E)
- Round 2でconflict率低下 (round 1のcongestion更新が効いている)
- Scheduler time budget内 (warehouse_large含む)
- Gate pass → Phase F進行。

### Estimated Time: 3-4 hours

---

## Phase F: Parameter Tuning

### Goal
Phase A-Eのパラメータ最適化。

### Parameters

| Parameter | Current | Range |
|-----------|---------|-------|
| ALPHA (zone congestion, sqrt) | 5.0 | 3.0-10.0 |
| BETA (narrow segment) | 3.0 | 1.0-8.0 |
| DELTA (supply/demand) | 2.0 | 1.0-5.0 |
| W_ROTATION | 1.0 | 0.5-3.0 |
| K_local | 16/12 | 8-32 |
| K_global | 8/4 | 2-12 |
| bottleneck reduction | 0.3 | 0.0-0.5 |
| zone capacity divisor | 6 | 4-12 |
| penalty shape | sqrt | linear/sqrt |
| PIBT_RUNTIME_PER_100_AGENTS | 10 | 5-20 |

### Method
1. Grid search on warehouse_small (1000 ticks)
2. Validate on warehouse_small (5000 ticks)
3. Validate on warehouse_large (5000 ticks) **必須**
4. Regression: random + Paris (1000 ticks)

### Estimated Time: 3-4 hours

---

## 実装スケジュール

| Phase | Content | Est. | Gate |
|-------|---------|------|------|
| A | Map classification + bottleneck hotspot | 2-3h | G-A |
| A.5 | warehouse_large baseline | 1h | G-A5 |
| B | Observed congestion tracking | 2-3h | G-B |
| C | Zone candidate pruning | 3-4h | G-C |
| D | Congestion + rotation aware cost | 4-6h | G-D |
| E | 2-round batch assignment | 3-4h | G-E |
| F | Parameter tuning | 3-4h | G-F |

### Ablation Gates

**倍率予測はしない。** 各Phaseの進行はgate条件のみで判断する。

| Gate | Condition | Blocks | 判定方法 |
|------|-----------|--------|----------|
| G-A | Classification正確 (5マップ全て正しい) | Phase B以降 | ログ確認 |
| G-A5 | warehouse_large baseline取得 + scheduler時間計測 | Phase C以降 | `make remote-bench` |
| G-B | ObsCongestion計算 < 1ms/cycle | Phase D以降 | scheduler wall time log |
| G-C | Candidate pruning: scheduler時間30%減 + 回帰なし | Phase D以降 | `make remote-quick` |
| G-D | warehouse_small throughput改善 (steady-state > 10/100t) | Phase E | throughput profile比較 |
| G-E | scheduler time budget内 (warehouse_large) | Phase F | `make remote-bench` warehouse_large |
| G-F | 非warehouse回帰 < 2% | ship | `make remote-medium` |

**G-Dの根拠**: 現在steady-state 8/100t。10/100tに改善すれば
early(262) + 10 * 47 = 732 → 合計994 tasks (+34%)。
これは「death spiralの最悪部を1.25x緩和する」レベルであり、
zone congestion + rotation costの効果として現実的。

**Gate失敗時**: 前Phaseにrollback + 原因分析。
Gateを1つも通過できない場合、warehouse最適化自体を棚上げし
他マップ (Paris/brc202d) の改善に注力。

### Total: 18-25 hours

---

## v2からの変更点まとめ

### 削除 (v2にあったがv3で廃止)

| v2 Item | 廃止理由 |
|---------|----------|
| AND条件auto-detect | **実マップで両方False** (実測済み) |
| 長いvertical aisleモデル | **実マップのaisleはdeg-2で1-2セル** (実測済み) |
| Per-aisle flow tracking | aisleが1-2セル → tracking粒度が不適切 |
| Per-aisle contraflow | Plannerの`flow[].d[]`が既にcontraflow最小化 |
| Per-aisle direction hints | aisle length 1-2で方向概念が無意味 |
| Predicted flow state (record/decay) | stale問題 + Planner detourで乖離 |
| 4-round batch | 計算量とdiminishing returns |
| RegionIndexer overlay | Phase 4削除 (不整合リスク > 改善) |
| 加算的改善率 | 乗算 + ablation gateに置換 |

### 追加 (v3で新規)

| v3 Item | 追加理由 |
|---------|----------|
| Map name detection | 100% reliable, 1行で実装 |
| Structural score fallback | 未知マップ安全網 |
| Observed congestion (curr_states直接) | stale問題の根本回避 |
| Rotation cost estimate | 現在orientation無視 = 短距離で100%誤差 |
| Narrow segment model | 1-2セルのdeg-2セグメントに適合 |
| Global rescue shortlist | Zone pruningの取り逃がし防止 |
| Ablation gates | 倍率予測の代わりにgo/no-go条件 |
| Plannerとの分業明示 | area-level (Scheduler) vs path-level (Planner) |

### 修正 (v2の方向性は維持、実装を修正)

| Item | v2 | v3 |
|------|----|----|
| Detection | Strict AND conditions | Name + structural score |
| Topology model | Long aisles (deg-2 CC) | Narrow segments (deg-2 between intersections) |
| Traffic cost | Predicted aisle flow | Observed zone congestion |
| Batch rounds | 4 rounds | 2 rounds |
| Bottleneck integration | deg-2 *= 0.3 | 同じ (維持) |
| Candidate pruning | Zone only | Zone + global rescue |

---

## Risk Assessment

### Low Risk
- Phase A: Map classification (name-based = foolproof)
- Phase A.5: Measurement only
- Phase F: Parameter tuning with immediate rollback

### Medium Risk
- Phase B: Observed congestion is O(A) per cycle. Even 5000 agents = trivial.
  Risk: congestion metric may not capture the right bottlenecks.
  **Mitigation**: ログで実測値を確認、効果なければ調整。
- Phase C: Candidate pruning may miss best task.
  **Mitigation**: Global rescue shortlist catches edge cases.
- Phase D: Zone congestion + rotation may over-penalize some assignments.
  **Mitigation**: Parameters start conservative. Guard with `is_warehouse`.

### High Risk (AVOID)
- TPG/predicted_states/staged_actions modification (3x proven destructive)
- Per-aisle state maintenance (stale問題 + Plannerと矛盾)
- Hard one-way enforcement (Planner/PIBT can't adapt)
- 4+ round batch on warehouse_large (time budget explosion)

---

## Invariants

1. Non-warehouse maps: no behavioral change (name-based guard)
2. Scheduler within time budget (time checks at every loop)
3. No TPG/predicted_states/staged_actions modification
4. All proposed_schedule entries: valid task_id or -1
5. Free agent/task tracking: consistent
6. Observed congestion: rebuilt from scratch each cycle (no stale accumulation)
7. Planner time budget: not reduced by scheduler overhead

---

## Rollback Procedures

### Per-Phase
```cpp
// const.h or TaskScheduler.cpp
#define WAREHOUSE_OPT_ENABLED true   // master switch
#define USE_ROTATION_COST true       // Phase D sub-switch
#define USE_ZONE_CONGESTION true     // Phase D sub-switch
#define USE_CANDIDATE_PRUNING true   // Phase C switch
#define BATCH_ROUNDS 2               // Phase E: set to 1 for single-pass
```

### Git-Level
```bash
git tag pre-phase-{X}
# If phase fails:
git revert HEAD~{N}..HEAD
```

---

## Files to Create/Modify

### New Files
- `inc/WarehouseOpt.h` — MapClassifier, ObservedCongestion, NarrowSegment, zone data

### Modified Files
- `src/TaskScheduler.cpp` — Phases B-E integration
- `inc/TaskScheduler.h` — Add WarehouseOpt member
- `src/Entry.cpp` — Phase A initialization call
- `default_planner/const.h` — Feature flags + Phase F parameters
- `CMakeLists.txt` — Add header if needed

---

## Logging Specification

### Per-Initialization
```
[MapClassifier] name="warehouse_small" type=WAREHOUSE_SMALL score=0.85
[Bottleneck] narrow_segments=306 intersections=288
[ZoneClassifier] zones=50 shelf_zones=47 min_size=3 max_size=28
[WarehouseOpt] zone_passable_counts=[z0:X, z1:Y, ...]
```

### Per-Plan-Cycle (every 100 timesteps)
```
[ObsCongestion] ts=T max_zone=X avg_zone=X.X overloaded=N
[CandPrune] ts=T avg_local=X avg_global=X avg_total=X wall=Xus
[CostV3] ts=T avg_rot=X.X avg_zcong=X.X avg_narrow=X.X avg_sd=X.X
[BatchAssign] ts=T r1=X r2=X fallback=X wall=Xms
[WarehouseSched] ts=T throughput_last100=X
```

### Debug (disabled by default)
```
[CostDetail] agent=A task=T rot=X.X zcong=X.X narrow=X.X sd=X.X total=X.X
```

---

## Competition Score Analysis (2026-03-25)

### Current Submission (ID: 69bf239422347525792e2702)

| Map | Tasks | Score | VBest (est.) | Gap | Gap% | Type |
|-----|-------|-------|-------------|-----|------|------|
| brc202d_500 | 576 | 0.923 | 624 | 48 | 8.3% | game |
| paris_1_256_250 | 297 | 0.961 | 309 | 12 | 4.0% | city |
| random_32_32_20_100 | 364 | 0.943 | 386 | 22 | 6.0% | random |
| sortation_large_2000 | 4914 | 0.942 | 5217 | 303 | 6.2% | warehouse-like |
| **warehouse_large_5000** | **7605** | **0.788** | **9651** | **2046** | **26.9%** | **warehouse** |
| **TOTAL** | | **4.557** | | | | |

Score = numTaskFinished / virtual_best_tasks_finished (per instance, sum of 5)
VBest = 推定値 (tasks / score)

### Key Insight

**warehouse_large_5000 が圧倒的に弱い (0.788 vs 他全て >0.92)**
- スコアギャップ: 0.212 (warehouse) vs 次点 0.058 (sortation)
- タスクギャップ: 2046 tasks (27% improvement needed for score=1.0)
- warehouse_large改善 = **総合スコア改善の最大レバー**

### sortation_large の類似性

sortation_large (140x500) はdeg-2セル比率57%で warehouse_large (64%) に近い構造。
narrow segment + zone congestion ロジックがsortation にも適用される場合、
追加の改善が見込める。ただし構造は異なる（1-cell obstacle grid vs shelf block）。

### Improvement Estimates Per Phase

| Scenario | warehouse | sortation | brc202d | paris | random | Total Score | Delta |
|----------|-----------|-----------|---------|-------|--------|-------------|-------|
| **Current** | 0.788 | 0.942 | 0.923 | 0.961 | 0.943 | **4.557** | — |
| Phase A-B (infra) | 0.788 | 0.942 | 0.923 | 0.961 | 0.943 | 4.557 | +0.000 |
| Phase A-D (+15%) | 0.906 | 0.961 | 0.933 | 0.961 | 0.943 | **4.704** | **+0.147** |
| Phase A-E (+25%) | 0.985 | 0.989 | 0.933 | 0.961 | 0.943 | **4.811** | **+0.254** |
| All Phases (+35%) | 1.000 | 1.000 | 0.942 | 0.971 | 0.943 | **4.856** | **+0.299** |

**Note**: VBestは他チームの提出で変動するため、実際のスコアは上下する。
warehouse_large で +27% (7605 → 9651) を達成すれば score=1.0。

### Score Sensitivity Analysis

warehouse_large の1%改善 = +76 tasks = score +0.008
sortation_large の1%改善 = +49 tasks = score +0.009

**warehouse_large で +20% = +1521 tasks → score +0.158**
**sortation_large で +5% = +246 tasks → score +0.047**

### Priority Decision

1. **Phase A-D をwarehouse_large向けに最優先** (score +0.12〜0.20)
2. **Phase E のsortation対応を次** (score +0.05)
3. **他マップは手を付けない** (auto-detect で regression 防止)

### Regression Guard

warehouse_small ローカルテスト (200 agents, 5000 ticks) で regression チェック:
- 現在 baseline: 744 tasks
- 各 Phase 後に `make remote-bench PROBLEM=warehouse_small_200` で確認
- 非 warehouse マップは `make remote-quick` (random + warehouse) で同時チェック
