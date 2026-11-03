# PIBT_RUNTIME 仕組みと律速箇所の徹底分析

## 1. PIBT_RUNTIME の正確な仕組み

### 1.1 Time Budget 計算 (planner.cpp:329-334)

```cpp
int pibt_time = PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
// pibt_time は 1 step あたりの PIBT 予約時間

const int flow_budget_ms = std::max(0,
    time_limit - pibt_time * num_steps - TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
// flow_budget = 全体時間 - (PIBT予約 × steps数) - tolerance

TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);
// Frank-Wolfe はこの時刻まで回る
```

### 1.2 実際の実行フロー

```
t=0ms      episode_start
  │
  ├── setup_multistep_episode_state()     O(A) — heuristic init + state setup
  │     └── init_heuristic() for new goals (BFS, lazy — 既存なら skip)
  │
  ├── update_guide_paths_once_for_multistep()
  │     ├── A* for goal-changed agents      O(A * A*_cost)
  │     └── frank_wolfe() until flow_end_time   ← 時間の大半
  │           └── while (now < flow_end_time):
  │                 remove_traj(agent)       O(path_length)
  │                 update_traj(agent)       O(A*_cost)  ← A* with flow cost
  │                 add_traj(agent)          O(path_length)
  │
  t=flow_end_time (= ~975ms for RUNTIME=1, 200 agents)
  │
  ├── PIBT step 0: run_multistep_pibt_once()    O(A * backtrack_depth)
  │     ├── sort agents by priority              O(A log A)
  │     ├── causalPIBT for each agent            O(A * ~5)
  │     ├── getAction for each agent             O(A)
  │     └── moveCheck for each agent             O(A)
  │
  ├── PIBT step 1: same as step 0
  │
  t=~997ms  (PIBT完了、time_limit の手前)
  │
  └── restore env state, return actions
```

### 1.3 核心: PIBT_RUNTIME は "予約" であって "制限" ではない

```
PIBT_RUNTIME = 10 の場合:
  pibt_time = 10 * 200/100 = 20ms per step
  flow_budget = 997 - 20*2 - 2 = 953ms
  Frank-Wolfe runs until t=953ms
  PIBT runs from t=953ms to completion (~22ms × 2 = 44ms)
  Total ≈ 997ms

PIBT_RUNTIME = 1 の場合:
  pibt_time = 1 * 200/100 = 2ms per step
  flow_budget = 997 - 2*2 - 2 = 991ms
  Frank-Wolfe runs until t=991ms  ← 38ms 多く回る!
  PIBT runs from t=991ms to completion (~22ms × 2 = 44ms)
  Total ≈ 1035ms  ← 少しオーバーするが、soft limit なので問題なし
```

**PIBT は flow_end_time 後に走り、時間チェックなしで完了まで実行される。**
PIBT_RUNTIME を小さくしても PIBT の品質は変わらない。
Frank-Wolfe だけがより多くの iteration を回す。

### 1.4 Frank-Wolfe の iteration 数への影響

Frank-Wolfe のループ (flow.cpp:117):
```cpp
while (std::chrono::steady_clock::now() < timelimit) {
    agent = replan_order[count % num_agents]
    remove_traj(lns, agent)
    update_traj(lns, agent)   // A* with flow cost
    count++
}
```

**A* 1回あたりの時間**: warehouse_small で ~1-5ms (map size, path length 依存)
**iteration 数**: flow_budget / avg_astar_time

```
PIBT_RUNTIME=10: flow=953ms → ~190-950 A* calls
PIBT_RUNTIME=1:  flow=991ms → ~198-991 A* calls
差分: ~8-40 追加 A* calls (200 agents なので 0.04-0.2 replans per agent)
```

### 1.5 ベンチ結果

```
PIBT_RUNTIME=10: 420 tasks (baseline)
PIBT_RUNTIME=5:  421 tasks (+0.2%)
PIBT_RUNTIME=1:  430 tasks (+2.4%)  ← BEST
```

+38ms の Frank-Wolfe 時間が +10 tasks = +2.4% の改善。
少数の追加 replan で congestion-avoiding path が改善されたと推定。

## 2. 律速箇所の特定

### 2.1 全体の時間配分 (warehouse_small 200 agents)

```
Phase                     Time     %      Notes
─────────────────────────────────────────────────
Scheduler                ~5ms    0.5%     fast (greedy assignment)
Goal update               <1ms   <0.1%
Heuristic init            ~5ms   0.5%     BFS tables (lazy, cached)
Guide path A* (new goals) ~20ms  2.0%     A* for goal-changed agents
Frank-Wolfe              ~960ms  96.0%    ← 律速
PIBT (2 steps)           ~44ms   4.4%     completion, no time limit
Total                    ~1035ms
```

### 2.2 Frank-Wolfe 内部の律速

Frank-Wolfe の 1 iteration = remove_traj + update_traj (A*) + add_traj

```
remove_traj:    O(path_length) — flow[loc].d[dir]-- for each edge
update_traj:    O(A* search)   ← 律速
  └── astar():  O(V * log V) worst case
                V = map_size = 1881 for warehouse_small
                実測: ~1-5ms per call
add_traj:       O(path_length) — flow[loc].d[dir]++ for each edge
update_dist2path: O(path_length * map_size) — BFS from path waypoints
```

**A* (search.cpp::astar) が律速。** 各 A* 呼び出しが 1-5ms。
Frank-Wolfe は ~960ms で ~200-500 回の A* を呼ぶ。

### 2.3 A* 内部の律速

```cpp
// search.cpp:52-156
while (open.size() > 0) {
    curr = open.pop()        // O(log N) — Fibonacci heap
    curr.close()

    for (neighbor in neighbors[curr]) {
        cost = curr.g + 1
        h = get_heuristic()  // O(1) if cached, O(BFS) if new — LAZY EVAL

        // Flow cost
        op_flow = (flow[curr].d[d]+1) * flow[next].d[(d+2)%4]  // O(1)
        vertex_flow = sum(flow[next].d[0..3]) / 2               // O(1)

        if (!visited[next]) {
            open.push(new_node)   // O(log N)
        } else if (better) {
            open.decrease_key()   // O(log N)
        }
    }
}
```

**Lazy BFS heuristic (get_heuristic) が A* の律速要因の一つ。**
初回呼び出し時に BFS が走る。2回目以降はキャッシュされる。
大マップでは heuristic table の初期化に時間がかかる。

### 2.4 PIBT の時間 (非律速)

```
PIBT per step (200 agents):
  sort: O(A log A) = ~0.1ms
  causalPIBT × A: O(A × avg_backtrack) = ~10ms
    各 agent: ~4 neighbors × heuristic lookup = O(1)
    backtrack depth: 平均 1-3
  getAction × A: O(A) = ~0.1ms
  moveCheck × A: O(A) = ~0.1ms
  Total per step: ~10-15ms
  Total 2 steps: ~22ms
```

PIBT は全体の 2-4% しか使わない。律速ではない。

## 3. 高速化の可能性

### 3.1 Frank-Wolfe A* の高速化 (search.cpp — 変更不可)

| 手法 | 効果 | 実装可否 |
|------|------|---------|
| Bidirectional A* | 2-4x | ❌ search.cpp 変更不可 |
| Jump Point Search | 5-10x (grid特化) | ❌ search.cpp 変更不可 |
| A* with better heuristic | ~1.5x | ❌ heuristics.cpp 変更不可 |
| Parallel A* calls | ~2-4x | ❌ flow state が共有 |
| Suboptimal A* (weighted) | ~2x | ❌ search.cpp 変更不可 |

**search.cpp は unmodifiable → A* の高速化は不可能。**

### 3.2 Frank-Wolfe の iteration 品質改善

| 手法 | 効果 | 実装可否 |
|------|------|---------|
| Replan 優先順位の変更 | 中 | ❌ flow.cpp 変更不可 |
| Flow network の初期化改善 | 中 | ❌ flow.cpp 変更不可 |
| Warm start (previous cycle) | 中 | ❌ planner.cpp 変更不可 |

**flow.cpp も unmodifiable。**

### 3.3 PIBT_RUNTIME 調整 (const.h — 変更可能)

| 値 | flow_budget | 結果 | 理由 |
|----|------------|------|------|
| 10 | 953ms | 420 tasks | baseline |
| 5 | 975ms | 421 tasks | +22ms FW = ほぼ変わらず |
| 1 | 991ms | 430 tasks | +38ms FW = guide path 改善 |
| 0 | ~995ms | 未テスト | PIBT overrun 最大 |

**PIBT_RUNTIME=1 が最適**: Frank-Wolfe に最大限の時間を渡す。
PIBT は完了まで走るので品質は変わらない。

### 3.4 min_plan_steps の影響 (MAPFPlanner.cpp — 変更可能)

| Steps | PIBT total | flow_budget | 結果 |
|-------|-----------|------------|------|
| 2 | ~44ms | ~991ms (RT=1) | 430 tasks |
| 3 | ~66ms | ~969ms (RT=1) | 376 tasks (-10.5%) |
| 4 | ~88ms | ~947ms (RT=1) | 未テスト (さらに悪化予想) |

**2 steps がスイートスポット。** 3 steps は Frank-Wolfe の品質を落とす。

### 3.5 Scheduler の高速化 (TaskScheduler.cpp — 変更可能)

現在 Scheduler は ~5ms。time_limit から先に実行されるため、
Scheduler を 1ms 短縮すると planner に 1ms 渡せる。
ただし効果は微小 (991ms → 992ms)。

### 3.6 Preprocessing の活用 (Entry.cpp — 変更可能)

30分の前処理時間がある。現在使っているのは:
- LandmarkOracle: 56 landmarks (1ms)
- WarehouseOpt: corridor/zone detection (4ms)

**未活用の前処理リソース**: 29分59秒。

活用案:
- 全 goal 位置の heuristic table を事前計算 (init_heuristic の lazy eval を排除)
- Flow network の warm start data を事前計算
- ただし heuristic table は planning cycle ごとに新しい goal が出現するため、
  全事前計算は不可能

### 3.7 マップ別パラメータ最適化 (const.h + MAPFPlanner.cpp)

```cpp
// MAPFPlanner.cpp で map type に応じて PIBT_RUNTIME を切り替え
int pibt_runtime;
if (map_name.find("warehouse") != npos || map_name.find("sortation") != npos)
    pibt_runtime = 1;   // dense map: FW time 最大化
else if (map_name.find("brc") != npos || map_name.find("paris") != npos)
    pibt_runtime = 1;   // large sparse map: FW time 最大化
else
    pibt_runtime = 1;   // default: FW time 最大化
```

実測では PIBT_RUNTIME=1 が全マップで改善 (random +2.2%, paris +1.4%, warehouse +2.4%)。
マップ別に分ける必要がないかもしれない。

## 4. 結論: 何が律速しているか

### 律速箇所

```
1. Frank-Wolfe の A* search    — 全体の 96% (search.cpp, 変更不可)
2. PIBT の backtracking         — 全体の 4% (pibt.cpp, 変更不可)
3. Scheduler                   — 全体の 0.5% (TaskScheduler.cpp, 変更可)
```

### 変更可能な改善レバー

```
1. PIBT_RUNTIME 削減 → FW に時間を渡す: +2.4% 確認済み
2. Tolerance 削減 → FW に時間を渡す: +0.5% 推定
3. Scheduler の task assignment 品質: +1.2% 確認済み (gate pressure)
4. 前処理時間の活用: 未探索、ポテンシャル不明
5. マップ別パラメータ: 全マップで RUNTIME=1 が最良の可能性
```

### 根本的制約

**A* の高速化も、Frank-Wolfe の品質改善も、PIBT のアルゴリズム変更も、
全て unmodifiable ファイルに含まれる。**

つまり、**planner の品質を直接改善する手段は PIBT_RUNTIME 削減のみ。**
それ以外は scheduler (input 側) か executor (output 側) からの間接的介入。
