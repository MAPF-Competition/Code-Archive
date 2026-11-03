# Scheduler / Executor ボトルネック分析計画 v2

Date: 2026-03-28
Context: planner Exp 7 = 472 tasks が天井。system-level 改善へピボット。

## 0. 前提

### scheduler は既に高度
TaskScheduler.cpp の compute_task_cost() は:
- task 全 errand の segment cost を合算 (pickup + delivery)
- gate/bottleneck pressure (BETA=3.0, sqrt penalty)
- zone congestion (ALPHA=2.0, ratio clamped)
- rotation cost (W_ROT=0.3)
- region features (same_region bonus, cross-region penalty)
- goal density / agent density penalties
- swap/steal 型 reallocation (25% time budget)

**「scheduler が naive」ではない。問題は「どの cost term が task completion rate
とずれているか」が未検証であること。** telemetry でそこを切る。

### predict_states vs system_states drift が全体を通す基本問題
- predict_states: plan を optimistic に前倒し適用した予測状態 (Executor.cpp:95)
- system_states: delay/TPG STOP/collision を経た実状態 (Simulator.cpp:245)
- planner は predict_states を見て plan を作る
- executor は system_states を見て GO/STOP を決める
- この 2 つのズレが task close latency, staged queue stale, STOP_TPG に影響

**drift は後半仮説ではなく、全仮説の underlying factor。S1-S3 の結果を
drift の lens で解釈する。**

## 1. 仮説 (強弱明記)

### H1 (強): task close latency がボトルネック
tasks = 完了数。throughput は「移動効率」ではなく「task close までの全体 latency」に支配される。
go_fw を上げても tasks が伸びないのは、close latency の主因が移動以外にある可能性。

**検証**: close_time 分布。long tail があるか。tail の主因は何か。

### H2 (中): scheduler の cost term が completion rate とずれている
scheduler は既に全 errand を見て distance + congestion + gate を評価している。
しかし cost function の各 term が **実際の task close time とどう相関するか** は未検証。
例: gate pressure (BETA=3.0) が throughput に最も効く term かもしれないし、
delivery region congestion が実は弱いかもしれない。

**検証**: 各 assignment の cost 内訳 vs 実際の close_time。相関が弱い term を特定。

### H3 (中): free agent の zone 配置ミスマッチ
task reveal 時に近くに free agent がいない → 長い assignment 距離 → 遅い close。

**検証**: assignment_distance 分布。距離と close_time の相関。

### H4 (中): scheduler は multi-errand, planner は next-errand — objective ズレ
scheduler は task 全体 (pickup + delivery) を cost 評価する。
しかし Entry.update_goal_locations() は `task.locations[idx_next_loc]` のみを planner に渡す。
planner は delivery 位置を知らないまま pickup に向かう。
pickup 到着後に delivery 方向が判明 → rotation/detour のコスト。

**検証**: pickup 到着直後の plan step で rotation が発生する頻度。

### H5 (候補): TPG stale queue front が STOP_TPG の一因
SuspectFront が 20-40% という既存ログがある。これが STOP_TPG の主因かは未証明。
stale front が多い ≠ stale front が STOP_TPG を支配。
live front (本当に blocked) による STOP の方が多い可能性もある。

**検証**: STOP 発生時の blocker が suspect か live かの内訳。既存 CausalCheck ログ。

### H6 (弱): staged window size 不足
stop_idle = 0.7% なので staged queue 枯渇は主因ではなさそう。
ただし staged depth の分布を見て確認。

### H7 (候補): MCP の STOP 判定が 1-2 tick 早い
front agent の counter.count が 8-9 (完了直前) でも STOP する。
1-2 tick 後に GO になるなら、STOP は不要な遅延。

**検証**: STOP → GO までの tick 数分布。

## 2. 計測実装

### S1: task completion telemetry (最重要)

**データソース**: `env->new_freeagents` (task 完了で free になった agent),
`env->curr_task_schedule` (現在の assignment), `env->new_tasks` (新規 reveal)。
TaskManager.cpp の diff ではなく、これらの公開 API を主に使う。

**実装場所**: Entry.cpp compute() の末尾。

**追跡する per-agent 情報** (Entry.cpp 内に独自 snapshot):
```cpp
struct AgentTaskSnapshot {
    int last_task_id = -1;         // 直近 assign された task_id
    int t_proposed = -1;           // scheduler が propose した timestep (Entry.compute 内)
    int assignment_distance = -1;  // propose 時の agent→pickup 推定距離
};
// static std::vector<AgentTaskSnapshot> agent_snapshot;  // [agent_id]
```

**完了検出フロー (1行)**:
`env->new_freeagents` に agent_id が現れる → `agent_snapshot[agent_id].last_task_id`
を completed task_id とみなし、`t_completed = env->curr_timestep` とする。

**assignment 検出フロー**:
毎 compute() で `env->curr_task_schedule[agent]` を snapshot と比較。
変化があれば `t_proposed = env->curr_timestep`, `last_task_id = new_task_id`,
`assignment_distance = fast_distance(agent_loc, pickup_loc)` を記録。

**t_proposed vs t_effective**: TaskManager 内部の確定タイミングは外から見えないが、
propose → next tick の TaskManager.update() で反映される。t_proposed は propose 時点
で記録し、t_effective との差は通常 1 tick (無視可能)。

**出力** (100 timestep ごと):
```
[TaskTelemetry] ts=T completed_this_window=N avg_close=X p90_close=Y max_close=Z
                avg_assign_dist=D long_close_count(>200t)=L
                completed_total=TOTAL pending=P
```

### S3: executor STOP breakdown (既存 telemetry 集約 + 軽量追加)

**方針**: PredSysDrift, SuspectFront, CausalCheck は既に存在。
新設ではなく、既存メトリクスを one-line summary に集約 + go_after_N を追加。

**実装場所**: Executor.cpp next_command() のメトリクス部分を軽量拡張。

既存: go_fw%, go_rot%, stop_idle%, stop_tpg% (500 tick ごと)
既存: CausalCheck (stop_at_suspect vs stop_at_live)
既存: PredSysDrift (drifted count, avg/max distance)

**追加 (軽量)**:
```
[ExecBreakdown] ts=T
  stop_tpg_live_front=N stop_tpg_suspect_front=N stop_tpg_unknown=N
  go_after_1t=N go_after_2t=N go_after_5t=N go_after_10plus=N
  avg_staged_depth=D staged_empty_agents=E
  drift_agents=N avg_drift_dist=D max_drift_dist=M
```

- `stop_tpg_live_front`: blocker が live (SuspectFront 判定で non-suspect)
- `stop_tpg_suspect_front`: blocker が suspect (ghost)
- `go_after_Nt`: STOP from previous tick → GO this tick の遅延分布
- `drift_*`: predict vs system divergence (PredSysDrift の要約)

### S2: scheduler cost decomposition

**実装場所**: TaskScheduler.cpp plan() の assignment loop 内。

既存ログに追加:
```
[SchedulerCost] ts=T assignments=N
  avg_base_dist=D avg_gate_penalty=G avg_zone_penalty=Z
  avg_rotation_cost=R avg_region_bonus=B
  realloc_swaps=S realloc_steals=R
  same_zone_pct=P% cross_region_pct=C%
```

cost の内訳を分離して、どの term が支配的かを見る。

## 3. 実装順序

```
Step 1: S1 task completion telemetry (Entry.cpp)
Step 2: S3 executor STOP breakdown + drift (Executor.cpp)
Step 3: S2 scheduler cost decomposition (TaskScheduler.cpp)
Step 4: remote benchmark (quick suite)
Step 5: ログ解析 → 仮説検証
Step 6: 改善候補の優先付け
```

planner ログ抑制 (旧 S0) は Step 4 時に必要なら行う。telemetry 追加が先。

## 4. kill criteria (意思決定規則)

### scheduler を掘る条件
- close_time の tail が重い (p90 > 2 × avg) AND
- assignment_distance が長い assignment ほど close_time が長い
→ **cost function の calibration が主戦場**

### executor を掘る条件
- stop_tpg_suspect_front が stop_tpg の > 30%
→ **stale front eviction / MCP lookahead が主戦場**

OR

- go_after_1t + go_after_2t が STOP 全体の > 40%
→ **MCP conservative の緩和が主戦場**

### planner に戻る条件
- close_time tail が移動時間 (not wait) で支配されている
- scheduler/executor 改善後も go_fw が天井
→ **planner side に再投資 (ただし Exp 7 + macro 以上は見込み薄)**

### scheduler/executor 両方効かない条件
- close_time が全体的に短い (avg < 50t) で scheduler/executor 改善しても
  tasks が伸びない場合:
→ ボトルネックは ongoing task pool size, assignment churn (reveal 後に
  assign されるまでの delay), comm cadence (planner cycle 間隔) のいずれか。
  task reveal は外生固定 rate ではなく ongoing_tasks.size() < num_tasks_reveal
  で補充される (TaskManager.cpp:191)。
→ 疑うべき: idle agent が task を待つ時間、assignment→plan→execute の pipeline latency。

## 5. 変更可能ファイル確認

| ファイル | 変更 | 用途 |
|---------|------|------|
| src/Entry.cpp | ✅ | S1: task telemetry |
| src/Executor.cpp | ✅ | S3: STOP breakdown |
| src/TaskScheduler.cpp | ✅ | S2: cost decomposition |
| inc/Executor.h | ✅ | S3: tracking state 追加 |
| default_planner/const.h | ✅ | flags |
| custom_planner/*.cpp | ✅ | planner (現状維持) |
| src/CompetitionSystem.cpp | ❌ | unmodifiable |
| src/Simulator.cpp | ❌ | unmodifiable |
| src/TaskManager.cpp | ❌ | unmodifiable |

## 6. 注意事項

- 全ての計測は **read-only** (state 変更なし)
- TPG / predicted_states は触らない
- TaskManager の内部状態は env 経由の公開 API のみ使用
- ログ量が増えるので、計測完了後に frequency を調整
