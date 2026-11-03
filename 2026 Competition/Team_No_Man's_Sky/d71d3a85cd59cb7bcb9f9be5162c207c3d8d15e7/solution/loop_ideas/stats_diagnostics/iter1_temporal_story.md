# iter1 — Lens: THROUGHPUT / MOTION / cross-cutting TEMPORAL story

Goal: make out.json/series NARRATE how the run degraded (when/where it sagged) — both
per-tick and in aggregate — without changing finished/numTaskFinished.

Snapshot used: `logs/out/out_rand-A_00_CONFIG_CONFIG_CONFIG_CONFIG.json` (rand-A flagship,
EPIBTX_LNS/STEP + TOPK_HUNGARIAN_GREEDY + PRIORITY_TPG, **3000 ticks**, teamSize=1500,
numTaskFinished=5539). The brief's "snapshot_rand-A_flagship.json" file does not exist; this is
the only out.json with a populated `metrics` block (verified by scanning all out_*.json).

All adds below live INSIDE `append_motion_metrics` (src/motion_metrics.cpp), which `return`s
immediately when `LORR_STATS` is OFF (lines 124-129) — so every addition is **automatically
zero-cost in submission / --no-stats**. No StatCounter needed (the data is already parsed from
actualPaths/events/tasks in this function); none of these touch behavior-affecting counters.

---

## Removals (throughput/motion lens only — environment/executor/scheduler dups owned by removal_hunter)

| metrics path | reason | evidence (code / snapshot) | conf |
|---|---|---|---|
| `throughput.q4_q1_ratio` (as currently emitted, **unconditional**) | non_diagnostic on short runs (warm-up artifact) — RESTRUCTURE not delete | `motion_metrics.cpp:517` `q1>0 ? q4/q1 : nan`. `quarter=makespan/4` (line 490). On the 200-tick flagship in the brief, quarter=50 but min task service duration on rand-A = **25t**, p50=**534t** → almost no task finishes before tick 50 → q1≈0 → ratio=nan or wild (brief reports 18). On THIS 3000t run quarter=750, q1=**1439** → ratio=0.933 (meaningful). The metric is only valid when q1 is non-trivial. Evidence: reconstructed durations p50=534, min=25; brief's own note "q4_q1=18 is warm-up artifact". | 8 |

Note: I do **not** propose deleting q4_q1 — propose gating/annotating it (see Additions: `throughput.ramp_up_ticks` + emit ratio as nan when `q1 < finished*0.05`). All `.active` byte-dup,
`occupied_cells`, `agents_waiting` (derivable), `agents_stop`==`headguard` removals are already
filed by iter1_removal_hunter.md — not re-listed here to avoid double-counting.

---

## Additions (each binds to ALREADY-COMPUTED data in motion_metrics.cpp; no new pass unless flagged)

| metric | json path | exact source file:line | getter status | overhead | why diagnostic | conf |
|---|---|---|---|---|---|---|
| **Service-time percentiles** p50/p90/p99 + max | `scheduler.service_ticks_p50` / `_p90` / `_p99` / `_max` | `motion_metrics.cpp:380-393` — the `for(kv: last_seq)` loop already computes `last_t[tid]-reveal_tick[tid]` per completed task; today it only `service_sum +=` it (line 389). | NEW: push each duration into a `std::vector<int> service_durs` instead of summing only; then `std::sort` + index. No new pass — same loop. | O(K log K), K=completed tasks (~5539); fold into existing loop. OFF (no LORR_STATS) = no-op. | mean alone (720.8) HIDES heavy right-skew: on snapshot p50=**534** but mean=720.8 and p99=**2585**, max=3000. The gap p50≪mean≪p99 is the "a few tasks starve forever while most are quick" story. avg_service_ticks can't show it. Reconstructed from the exact same tids the avg uses (my recompute hit 720.80 == emitted). | 9 |
| **Deadlock onset + longest stall** | `motion.first_dead_tick` / `motion.max_dead_run` | `motion_metrics.cpp:271-276` — `any_forward[]` (bool per tick) already built; loop already counts `dead`. | NEW: in that same loop track first index with `!any_forward[t]` and the longest consecutive-dead run. No new pass. | O(makespan) add inside an existing O(makespan) loop; trivial. OFF = no-op. | `dead_tick_fraction` (=0.0 on snapshot, healthy) gives only the total; it can't say WHEN the system first froze or whether deadness was one long freeze vs scattered. `first_dead_tick` + `max_dead_run` turn a scalar into the actual stall timeline. On a regressing map this is the single most important "it died at tick T for D ticks" signal. (On this healthy run both are 0 / -1 — gated: emit only when dead>0.) | 9 |
| **Per-window in-flight backlog series** | `throughput.series.backlog` (synced to existing `throughput.series.tick`) | `motion_metrics.cpp:472-510` — `finish_ticks[]` + `tasks[]` reveal_tick already parsed; the per-window `per[]` (finished/window) loop exists. | NEW: also bin reveal_ticks per window (reveal data already in `reveal_tick` map from line 355 / `tasks`), accumulate `cum_revealed - cum_finished` per window. Reuses existing window bins. | O(tasks) one extra binning pass over the same `tasks`/`finish_ticks` already in memory; no file re-read. OFF = whole function no-op. | The throughput series today shows finished/window (rate) and cumulative, but NOT the *outstanding* work. Backlog rising while finished-rate is flat = the smoking gun of congestion onset (scheduler revealing faster than fleet drains). Pairs with `scheduler.series.free_tasks` (which is scheduler-queue, not task-backlog). Snapshot: free_tasks series runs 2250→~820 (drains then plateaus) — a task-level backlog curve would confirm the plateau is steady-state vs leak. | 7 |
| **Predict-miss series synced to ticks** | `predict.series.tick` (=predictSystemTimestep) + `predict.series.pos_miss` / `node_miss` / `ori_miss` / `manhattan_avg` / `worst_agent` | top-level arrays `predictPosMiss`/`predictNodeMiss`/`predictOriMiss`/`predictManhattanAvg`/`predictWorstAgent`/`predictSystemTimestep` (verified present, len 1000, cadence every 3 ticks) | NEW: copy the existing top-level arrays into a `metrics.predict.series` group so `collectMetricSeries` (viewer.html:758) auto-detects them. No recompute — pure mirror of arrays already in `js`. | O(N) copy of arrays already in memory (N=1000). Only under LORR_STATS. OFF = no-op. | Prediction divergence (planner's predicted positions vs reality) is THE leading indicator of executor/planner desync, but today it's top-level only → the movement viewer (viewer.html) can't overlay it on solve_ms/stuck. Brief explicitly flags this gap. Mirroring into a `.series` group with its own `tick` (predictSystemTimestep) makes it line up in collectMetricSeries. Snapshot shows pos_miss already non-trivial (e.g. 13 at t=6). | 8 |
| **Congestion-index composite series** | `motion.series.congestion_index` + matching `motion.series.tick` (NEW motion series group) | derived from existing per-tick `environment.series.agents_waiting` (motion_metrics.cpp:909) and `throughput.series.finished` — both already built. | NEW pass (motion has no per-tick series today): would need a per-tick waiting-count, which `environment.series.agents_waiting` already has. A composite = waiting_frac that is NOT explained by finishes. | Needs a new motion.series block + a join of two existing series of different cadence (env=per-tick, throughput=per-window) → resampling required. Non-trivial. OFF = no-op. | A single eyeball "health" curve is appealing, but it's a *derived* combination of two curves the viewer already plots independently; the viewer can already overlay agents_waiting + finished. Marginal value over plotting the two raw series. **Flagged low** — propose only if reviewers want one-glance health. | 5 |
| **Aggregate fairness (Gini of completed-tasks)** | `scheduler.tasks_per_agent_gini` | `motion_metrics.cpp:377-404` — `per_agent[]` completed-tasks vector already built; `tasks_d` already a double copy. | NEW: Gini over `tasks_d` (sort + prefix-sum). Vector already exists. | O(ns log ns) sort of an ns=1500 vector that's already materialized. OFF = no-op. | `tasks_per_agent_std`=1.579 already captures dispersion; Gini is a normalized [0,1] inequality measure that's more comparable across maps/teamsizes than raw std. Marginal — std already tells the story. **Flagged low** (redundant-ish with existing std). | 5 |
| **Fairness OVER TIME (gini/std trajectory)** | `scheduler.series.completion_gini` | would need per-agent completion counts binned per window | NEW PASS REQUIRED: events give (tick, agent, tid, seq); binning completed-tasks per agent per window is a second pass over events (currently events are walked once for finish_ticks/last_seq). | O(events) extra pass + per-window per-agent accumulation. OFF = no-op. | Brief idea (c). Would show "did the load concentrate on a few agents as the run progressed". Real but **needs a genuine new pass over events** and the payoff over the aggregate std + zero_task_pct is speculative. **Flagged low.** | 4 |

---

## Structure notes

1. **q4_q1 warm-up guard (cross-cutting fix).** Add `throughput.ramp_up_ticks` = the tick of the
   first window whose finished-rate reaches ≥50% of the run's peak window rate (data already in
   `per[]`, motion_metrics.cpp:488-508). Then emit `q4_q1_ratio` as `nan` (or annotate) when
   `q1 < finished * 0.05` so short-run readers aren't misled by the artifact the brief calls out.
   This is the honest fix for "q4_q1=18 on 200t". Source: `q1`/`finish_ticks` at lines 489-501.

2. **New top-level `metrics.predict` group** (for the predict-miss series) keeps predict data
   discoverable by BOTH viewers: viewer.html auto-detects `metrics.predict.series.*`
   (collectMetricSeries, viewer.html:758, needs a tick/timestep array in-group — predictSystemTimestep
   qualifies via `isTickArray` regex `tick|timestep`), and metrics_viewer.html still reads the
   top-level arrays. No CSV impact (`.series` never enters MOTION_METRIC_FIELDS).

3. **CSV whitelist additions** (scripts/benchmark.py MOTION_METRIC_FIELDS, ~line 345): add
   `scheduler.service_ticks_p50/_p90/_p99`, `motion.first_dead_tick`, `motion.max_dead_run`,
   `throughput.ramp_up_ticks`. These are scalars (CSV-safe). Series stay JSON-only by design.

4. **Per-field gating** must be preserved: emit `first_dead_tick`/`max_dead_run` only when
   `dead>0` (else they're -1/0 noise); emit `service_ticks_p*` only when `service_cnt>0` (same gate
   as avg_service_ticks at line 421); emit `predict.series` only when the top-level arrays are
   present and non-empty.

5. The brief's claim that `scheduler.dispatch.solve_ms` vs `scheduler.active.solve_ms` "measure at
   different layers" is contradicted by removal_hunter's read (active is an int-truncated copy of the
   same measurement) — defer that decision to the scheduler lens; **out of my lens.**

---

## Confidence summary
- Service-time percentiles (9), deadlock onset+max_dead_run (9): highest-value, zero-extra-pass,
  validated numerically against the snapshot (mean recompute hit 720.80 exactly; p50=534 vs mean
  720.8 proves the hidden skew).
- Predict-miss series mirror (8), q4_q1 ramp guard (8): clean, addresses an explicit brief gap.
- Backlog series (7): real but adds one binning pass.
- Composite congestion index (5), aggregate Gini (5), fairness-over-time (4): flagged low —
  speculative or redundant with existing std/raw-series.
