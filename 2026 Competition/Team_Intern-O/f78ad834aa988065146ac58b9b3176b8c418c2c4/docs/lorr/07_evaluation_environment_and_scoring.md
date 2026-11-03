# 07 — Evaluation Environment + Scoring Strategy

> Captures the LoRR 2026 evaluation environment + scoring formula from
> <https://www.leagueofrobotrunners.org/evaluation> and converts each
> fact into an actionable engineering implication. Every audit-register
> item that touches preprocessing, parallelism, or per-instance
> specialisation should cite this doc.

---

## 1. Hardware

Single AWS instance per evaluation:

- **CPU:** AMD EPYC 7R13 — **32 vCPUs**
- **Memory:** 128 GiB
- **GPU:** Nvidia A10G

This is much larger than our local dev box. Implications:

- The substrate solve (A2.2 Dantzig-Wolfe) can fan out per-agent pricing
  to ≥ 30 worker threads in parallel.
- Memory is essentially unbounded for our problem sizes (largest map
  iron_harvest is 1800×1912 ≈ 3.4 M cells × ≤ 10K agents × ≤ 60K ticks
  is well within 128 GiB even at substantial per-cell overhead).
- The A10G is unused at present. If we ever hit "neural baseline +
  OPOCH residual" territory it's there. For now: ignored.

## 2. Two-stage execution

### 2.1 Offline preprocessing — **30 minutes per map**

The map (no agents, no tasks yet) is revealed during `Entry::initialize`
+ the planner/scheduler/executor `initialize` calls. We have **up to
30 minutes** to compute auxiliary data and persist it to memory or to
the large-file storage path.

**What this currently buys us:** the Edmonds-Karp closure receipt
(audit A2.2-receipt) runs in milliseconds. We use < 0.001% of the
budget.

**What it could buy us with full exploitation:**

- All-pairs shortest paths between any two free cells (memo to a hash
  table — for iron_harvest's 3.4 M free cells, ~10 GB RAM but tractable
  with sparse encoding).
- All-pairs vertex-disjoint K-best paths for K ≤ 10 — gives the
  scheduler richer route options at runtime.
- Per-cell "betweenness" ranking — frequency with which each cell lies
  on a shortest path. High-betweenness cells are the chokepoints; the
  scheduler can avoid scheduling tasks through them when the receipt's
  path family is already saturated.
- Substrate ILP **pre-solve for the first 1000 ticks** assuming the
  agents are at their start positions and using a synthesised
  "expected" task stream. Use that as a hot-start when the actual task
  stream arrives.
- Per-domain heuristic libraries (warehouse-flow, maze-corridor,
  game-terrain navigation policies).

This is the single biggest under-exploited resource on the eval. Audit
register should track "preprocessing time used / 30 min budget" as a
metric per submission.

### 2.2 Online planning

- **100 ms per timestick** — this is the simulation rate, not the
  per-call budget.
- **Simulation length** per instance: 3,000 — 60,000 ticks. So each
  instance lasts 5 minutes to 100 minutes of wall-clock.
- **Planning min-comm time:** 250 ms — 5,000 ms between planner
  invocations. So planner runs at ~1–4 Hz.
- **Per-tick executor budget:** sub-100 ms (the 100 ms tick rate is
  the upper bound).

The two-rate loop discussed in `01_problem_formulation.md` §6.1 +
`02_engg_anchor.md` §8.2 maps directly to these numbers. A late
planner does NOT freeze simulation — the executor coasts on the
previously-staged plan. So a 4-second planning episode is fine; an
8-second one means we miss one planning cycle, executor uses the
older plan one extra cycle.

## 3. Configuration ranges

Every instance draws parameters from these ranges:

| Parameter | Range | Implication |
|---|---|---|
| Team size | 50 – 10,000 | iron is at the high end; warehouse-fulfill-B is in the thousands |
| Max counter (`d`) | 3 – 10 | maze fixtures had `d=3` per our smoke test; the 10 default is per `Input_Output_Format.md` |
| Delay magnitude | 1 – 200 ticks | when delays fire, agents pause this long |
| Delay duration distribution | uniform / Gaussian | only model name exposed to participant code |
| Delay probability | 5e-4 – 2e-2 | per-agent per-tick |
| Delay event distribution | Bernoulli / Poisson | only model name exposed |
| Simulation length | 3,000 – 60,000 ticks | 5 min — 100 min wall-clock |
| Min comm time | 250 – 5,000 ms | planner cadence |
| Errands per task | 2 – 5 | sequence-length per task |
| Task distribution | random / distance-based | how task locations are sampled |

Two non-trivial points:

1. The numerical `delayConfig` parameters are **hidden**; only the
   model-name strings are exposed via `env->delay_event_distribution`
   and `env->delay_time_distribution`. Audit B2 (robust delay model)
   notes this.
2. "Distance-based" task distribution implies a deliberate skew —
   tasks tend to cluster, which means the per-map closure receipt's
   sink-set (via `.tasks` hotspots in audit A6) is more concentrated
   than uniform random.

## 4. Scoring — relative, not absolute

The **headline finding from the user's screenshot:**

```
Score = Σᵢ (your_tasks_finished_i / virtual_best_tasks_finished_i)
```

- "Virtual best" is the best score achieved by any submission on that
  instance. It updates as new submissions land.
- Each instance contributes a value in `[0, 1]` (you can never beat
  the leader; you can only equal them).
- Total possible score = number of instances. The leaderboard
  currently has **12 instances** (per the eval page).
- A perfect score is 12.000 — and is only reachable by simultaneously
  matching the best submitter on every instance.

### 4.1 Our current position re-read

From submission `fc0a449` (6.969 total over 11 reported instances):

| Map | Our ratio | Best is X× ours | Implication |
|---|---|---|---|
| iron | 0.275 | **3.64×** | massive headroom — flow approach should help |
| room-A | 0.482 | 2.07× | only 2 tasks abs.; small impact in absolute terms |
| maze-A | 0.473 | 2.11× | only 78 tasks; same |
| maze-B | 0.558 | 1.79× | medium |
| fulfill-C | 0.612 | 1.63× | warehouse — receipt should help |
| fulfill-B | 0.692 | 1.45× | warehouse, largest task volume |
| room-B | 0.740 | 1.35× | small |
| rand-A | 0.763 | 1.31× | medium |
| fulfill-A | 0.775 | 1.29× | warehouse, smaller |
| orz | 0.776 | 1.29× | game terrain |
| bos | 0.823 | 1.21× | city — close to top |
| **Total** | **6.969** | of 11.000 | 63 % of theoretical max |

### 4.2 What this changes about strategy

- **Absolute throughput is wrong-order metric.** We could double
  task-finished on bos and only nudge the score from 0.823 toward
  1.0 (capped). We could 4× iron and gain +0.825 (0.275 → 1.0). Same
  delta in dev hours; iron is 6× higher leverage.
- **Improvements are zero-sum vs the leader.** When we improve, the
  virtual-best-leader for instance `i` may now be us; everyone else's
  ratio on `i` drops accordingly.
- **Line Honours** prize — awarded to the team contributing the most
  best-known solutions to the virtual best — is a direct corollary
  of "be #1 on as many instances as possible". Eligible for any
  track (we're in Combined).

## 5. Tracks and modifiable surface

| Track | Modifiable | Our scope |
|---|---|---|
| Task Scheduling | `src/TaskScheduler.cpp` + `inc/TaskScheduler.h` only | already done — receipt-biased assignment |
| Execution | `src/Executor.cpp` + `inc/Executor.h` only | not touched yet |
| **Combined (us)** | scheduler + planner + executor + Entry.cpp + default_planner/ | full surface |

Currently we only modify TaskScheduler.cpp. **Two unused surfaces:**

- `src/MAPFPlanner.cpp` — the path planner. PIBT default; a receipt-aware
  planner (audit A2.2 / A2.3) is the bigger lever than scheduler.
- `src/Executor.cpp` — the GO/STOP per-tick decisioner. Smart STOP
  decisions when collisions are about to happen could reduce
  forced-rollback costs that currently eat throughput.

## 6. Engineering implications (tied back to the audit register)

| Audit item | Updated rationale based on this doc |
|---|---|
| A2.2 (full Dantzig-Wolfe substrate) | 32 vCPUs make per-agent pricing trivially parallel; 30-min preprocessing budget enables hot-start. Higher ROI than previously estimated. |
| A6 (per-map receipt generalization) | Targets all 12 instances, not just warehouse — direct alignment with score-formula leverage. **In flight.** |
| A7 (iron 0.275 deep dive) | Highest single-instance leverage. Defer until A6 result tells us whether per-map receipts move the needle. |
| New: A8 — exploit 30-min preprocessing | Audit item to land. Cache: all-pairs paths, betweenness, K-best disjoint families, per-domain libraries. |
| New: A9 — receipt-aware MAPFPlanner | Modify `src/MAPFPlanner.cpp` (Combined track allows). Currently default PIBT. The closure receipt's pipelines should bias path selection, not just task assignment. Bigger lever than A2.3-receipt-scheduler. |
| New: A10 — Executor.cpp intelligence | `src/Executor.cpp` decides per-tick GO/STOP. With the 2026 geometric-bubble collision predicate (B1) plus the receipt's known disjoint paths, we can predict which agent pairs will collide and STOP one preemptively, reducing the forced-rollback cascade cost. |

## 7. Action items dropping out of this doc

These should be appended to the audit register's open list:

- **A8 — preprocessing-window exploitation:** during the 30-min
  preprocessing window, build:
  - Per-map all-pairs BFS distance matrix (sparse).
  - K-best vertex-disjoint path families (K = 10).
  - Betweenness ranking per cell.
  - Cached as serializable state in the OpochPlannerCtx.
  Cost: ~2 days agent time. Enables A9 and A10.
- **A9 — receipt-aware MAPFPlanner.cpp:** modify the planner to bias
  path choice toward receipt pipelines that pass through the agent's
  current cell. Cost: ~1 day after A8.
- **A10 — Executor intelligence:** preemptive STOP for predicted
  collisions using the geometric-bubble predicate. Cost: ~1 day.
- **A11 — Per-instance strategy switch:** at preprocessing time,
  detect map class (warehouse / maze / room / city / game / random /
  iron_harvest) by feature heuristics (E/S marker presence, obstacle
  density, free-cell connectivity) and switch the receipt-construction
  strategy + path-bias policy accordingly. Cost: ~0.5 day after A6.

---

## 8. Recommended next-session sequence

1. **A6 lands** (in flight) — per-map receipts for all instances. Push,
   submit. New baseline.
2. **A8** (preprocessing exploitation) — turns 30 min of idle time into
   1-2 GB of cached state, enabling A9 + A10.
3. **A9** (planner bias) + **A10** (executor preemption) — in parallel
   after A8. These together should produce the next significant score
   jump.
4. **A11** (per-instance strategy switch) — small but important;
   prevents warehouse-tuned policies from hurting maze instances and
   vice versa.
5. **A2.2 full Dantzig-Wolfe** — only after the receipt-driven path
   above plateaus. The substrate solve is the principled answer per
   `02_engg_anchor.md` §12 + `07_negation_action_anchor.md` §17 but
   it's a multi-day task with high implementation risk.

By session 5 we should be matching virtual-best on the warehouse
instances (3 instances → ~3.0 score) and within striking distance on
city, room, random (4 more instances → ~3.5). Iron remains the
hardest target.
