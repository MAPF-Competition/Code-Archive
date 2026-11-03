# fulfill-C history mining — STEP vs SYNC_STEP & resolve/resync gates (iter1)

> Read-only mining of existing research history for the fulfill-C warehouse
> regression (EPIBTX STEP scores ~2x below competitor). Goal: extract every
> measured number + verdict on STEP-vs-SYNC_STEP and the prediction-divergence
> resolve gates, and flag what was NEVER tested. All claims cite file:line.
> Code (executor_dispatch.cpp gate bodies) verified directly — gate semantics
> below are from the actual `getenv`/threshold code, not comments.

---

## 0. BOTTOM LINE (the two numbers that matter)

1. **There IS a direct, documented eval measurement of fulfill-C STEP vs SYNC_STEP**
   on the *identical* flagship (EPIBTX(3), executor NONE, TOPK_HUN, GG ENABLE):
   submissions **#31 (STEP)** vs **#32 (SYNC_STEP)**, differing in *exactly*
   `PlannerMode`:
   - **fulfill-C: STEP 6248 / 0.358 → SYNC_STEP 11820 / 0.678** = **+89% tasks, +0.320 score**.
   - Source: `solution/readme/todo.md:407-448` (verbatim eval). This is the single
     biggest mode-driven swing of any map, and **STEP is the one that collapses**.
   - **fulfill-C is the ONLY map where the two modes diverge materially.** Every
     other map is ≈parity, and where it shifts at all it shifts *the other way*
     (SYNC slightly lower): bos 7458→7049, fulfill-A 11600→10652, fulfill-B
     20250→20361, iron 39537→38914, rand-A 5722→5498, room-A 772→758, room-B
     816→846, maze-A 152→149, maze-B 167→155 (`todo.md:415-416`).

2. **The resolve-div / resolve-rej gates (`LORR_STEP_SYNC_RESOLVE_DIV/REJ`) were
   NEVER benchmarked — on fulfill-C or anywhere.** Grep across `loop_ideas/`,
   `wiki/`, `solution/readme/` finds the strings only as a *list of available
   mechanisms* (`research_executor_in_step.md:123`), never with a result number.
   The only divergence gates that were actually run are `LORR_ASYNC_STEP_RESYNC`
   and `LORR_STEP_PRED_FALLBACK_HOLD`, and those were run **only on
   simple/tunnel/dense (maze/room/rand) — never on any warehouse/fulfill map.**

---

## 1. fulfill-C measured results (STEP vs SYNC_STEP and history)

### 1a. Eval-server submission history for fulfill-C (`submission.md:68,124`)
Per-submission fulfill-C `tasks / score` (score = tasks / current_max_global):

| sub | config | fulfill-C tasks / score |
|---|---|---|
| #19 | PMSEPIBTX_LNS + PT + TOPK (DEFAULT-mode family) | 9400 / 0.539 |
| #20 | Merge main | **12813 / 0.734** |
| #22 | PMSEPIBTX_LNS(4) | 13010 / 0.746 |
| #25 | add SYNC STEP | 12804 / 0.734 |
| #28 | fix stale iron comment (PMSEPIBTX-family) | **13215 / 0.757 ★ best-ever** |
| **#31** | **EPIBTX(3) STEP** GG=ENABLE iron | **6248 / 0.358** ⚠ |
| **#32** | **SYNC_STEP** (STEP→SYNC_STEP, else identical to #31) | **11820 / 0.678** |
| #34 | EPIBTX(3) STEP + BG+reassign | 11820 / 0.677 |
| #36 | COMBINED + dijkstra HM (current flagship) | **9023 / 0.517** |

- Competitor / `current_max_global` on fulfill-C ≈ **16983–17454** (`submission.md:38,124,192`).
  So 9023 (#36) vs ~17k competitor = the **~2x gap** in the prompt.
- The historical high-water mark **13215 (#28)** and **13010 (#22)** were both
  **PMSEPIBTX_LNS-family in (effectively) DEFAULT/sync planning**, NOT EPIBTX STEP.
- The cleanest apples-to-apples proof: **#31 STEP 6248 → #32 SYNC_STEP 11820**
  with everything else byte-identical (`todo.md:409-411`).

### 1b. Bench-matrix STEP vs SYNC_STEP on fulfill-A/B (the controls; `results.md:106-132`)
fulfill-C is NOT in the bench matrix, but its two siblings are (same 10k agents
for A, lower action_cost). These are the "isolate the cost=10 variable" controls:

| map | EPIBTX STEP | EPIBTX SYNC_STEP | Δ |
|---|---:|---:|---:|
| fulfill-A (10000, cost5, 5000ms) | 15267 | **15454** | +1.2% (parity) |
| fulfill-B (5000, cost3, 900ms)   | 20883 | **21546** | +3.0% (parity) |

→ On fulfill-A (same 10000 agents as C, but cost=5) STEP and SYNC are at parity.
The huge gap appears ONLY on fulfill-C. The differentiator vs A/B is
**action_cost=10** (longest of any map). See §3.

### 1c. rand-B is the closest synthetic mirror of fulfill-C (RANDOM, cost=10, 3000ms, 1500 agents)
The `executor_in_step` CSVs contain NO fulfill/warehouse rows (verified:
`grep -il fulfill|warehouse *.csv` → none). The nearest profile match is
**rand-B (RANDOM, action_cost=10, plan_budget=3000ms, 1500 agents)**. From
`run_step_full_fixed.csv` (STEP, executor=NONE baseline row = the higher of each
pair, ~3403) and `run_syncstep_full.csv` (NONE baseline), rand-B baseline is
~3400–3700 finished in both modes — i.e. **rand-B does NOT reproduce the
fulfill-C collapse** (the warehouse topology + 10k agents matters, not just
cost=10 alone). Treat rand-B as a weak proxy only.

---

## 2. Resolve / resync / hold gate results — what was tried, where, outcomes

### 2a. The gates, defined in code (source of truth: `executor_dispatch.cpp`)
| env flag | line | semantics (from code body) | default |
|---|---|---|---|
| `LORR_STEP_SYNC_RESOLVE_DIV=N` | 1892-1901, applied 3294-3298 | if `divergence_count*100 > N*n` (position-divergence % of free agents), DROP worker horizon, recompute SYNC on actual via `next_command_micro_planner` | unset/<0 → **OFF (byte-identical)**; =0 → resolve on any divergence; =100 → never |
| `LORR_STEP_SYNC_RESOLVE_REJ=N` | 1913-1922, applied 3299-3328 | if `reject_count*100 > N*n` (fraction of free agents whose first horizon action ActionModel would reject on actual, via `predict_resolve_external`), DROP horizon → SYNC recompute. Independent of DIV (either gate fires). | unset/<0 → **OFF**; =0 → resolve on any reject |
| `LORR_STEP_SYNC_SMALLMAP_CELLS=X` | 1931-1940, applied 3276-3293 | if `free_cells < X` AND any divergence, aggressive SYNC resolve (= DIV=0 but gated by map size) | unset/<0 → OFF |
| `LORR_ASYNC_STEP_RESYNC=1` | 1873-1882, applied 3353-3388 | patch `staged[i]=[]` (→ Simulator emits W) for agents whose actual loc/ori/mid-primitive diverges from predicted | OFF |
| `LORR_STEP_PRED_FALLBACK_HOLD=1` | 1948-1957, applied 3391-3404 | for free agents whose first staged action would be rejected, write W to `staged.front()` (tail kept); mutually exclusive with RESYNC | OFF |

All five are default-OFF → the shipped flagship is byte-identical with none set.

### 2b. RESYNC / HOLD — the ONLY divergence gates actually benchmarked
Source: `research_executor_in_step.md:145-157` + `run_resync_hold.csv` (decoded
from the `CONFIG[...]` label in col 6; values are **throughput**, scenarios are
maze/room/rand/simple/tunnel — **NO fulfill**):

Aggregate verdict (`research_executor_in_step.md:148-153`, STEP, executor off):
| config | simple | tunel | dense | ALL |
|---|---:|---:|---:|---:|
| baseline | 805 | 3932 | 26986 | 31723 |
| RESYNC=1 | 9 | 24 | 110 | **−99.5% (catastrophe)** |
| HOLD=1 | 807 | 4277 (+9%) | 25622 (−5%) | **−3.2% net (worse)** |

Per-scenario throughput from `run_resync_hold.csv` (RESYNC collapses everything):
| scenario | resync=0,hold=0 | resync=0,hold=1 | resync=1,hold=0 |
|---|---:|---:|---:|
| rand-B (cost10/3000, the fulfill-C mirror) | 0.339 | 0.346 | **0.001** |
| rand-A | 0.480 | 0.482 | **0.000** |
| rand-C | 0.958 | 0.813 (−15%) | **0.003** |
| rand-D | 0.594 | 0.584 | **0.001** |
| room-B (cost10/3000) | 0.071 | 0.071 | **0.000** |
| maze-A | 0.038 | 0.038 | **0.002** |

→ **RESYNC=1 is a catastrophe everywhere** (patches the whole divergent set to W →
mass idle, pos_miss ~92%). HOLD=1 is roughly neutral-to-slightly-negative (helps
tunnel, hurts dense; net −3.2%). **Neither was ever run on fulfill-C.**

### 2c. SMALLMAP gate — tested on dense (not fulfill), then REVERTED as a cop-out
Source: `research_executor_in_step.md:126-135` + `run_task3_smallmap.csv`:
| SMALLMAP | simple | tunel | dense | ALL |
|---|---:|---:|---:|---:|
| off | 821 | 3912 | 25637 | 30370 |
| 200 | 990 (+20%) | 4638 (+19%) | 25281 (−1.4% noise) | 30909 (+1.8%) |

→ helps tiny maps (simple/tunnel) a lot, neutral on dense. But it was **REVERTED**
(`research_executor_in_step.md:132-135`) because it is a size-based STEP→SYNC
dispatch = a hybrid that violates the single-flagship rule, and it "masks the
prediction mismatch rather than removing it." Never measured on fulfill-C.

### 2d. RESOLVE_DIV / RESOLVE_REJ — NEVER benchmarked at all
No result row exists anywhere for these two gates. They are the *map-agnostic
scalar* gates (recompute when divergence% or reject% exceeds a threshold) that
were *designed* to be the principled fix (`executor_dispatch.cpp:1884-1922`
comments describe the intent: "on dirty boundaries STEP behaves as SYNC_STEP, on
clean boundaries keeps the cheap async horizon") — **but the design was never run.
This is the single most relevant untested lever for fulfill-C.**

---

## 3. Verdict reached by these notes on STEP prediction at high action_cost

### 3a. Root-cause hypothesis for the fulfill-C anomaly (`todo.md:421-428`) — flagged as HYPOTHESIS, not proven
- fulfill-C is the **only** map with cost=10 AND 10000 agents simultaneously
  (fulfill-A: 10000/cost5/5000ms; iron: 10000/cost3/3000ms; fulfill-B:
  5000/cost3/900ms).
- In STEP the async worker plans ahead on **predicted state**
  (`async_step_planner.cpp:186-244`). At action_cost=10 each action "holds" 10
  subticks → the prediction is *stale for the longest window* exactly here → plan
  diverges from reality → throughput-rate decays over time. SYNC_STEP plans
  synchronously on actual state → no stale effect.
- `todo.md:424` explicitly tags this as "hypothesis (verify by code/trace, NOT a
  statement)". The mechanism — why concentrated on ONE map and not all dense — was
  left as an **open question, not resolved** (`todo.md:435-446`).

### 3b. General STEP-prediction verdict (`research_executor_in_step.md:137-162`, `executor_in_step_matrix.md:51-82`)
- Prediction mismatch is the **fundamental cost of async STEP** (worker plans on
  predicted-future). Quantified on rand-A (`planner_modes.md:595-623`):
  ASYNC STEP rejF=21.2% / pred_loc_mismatch 9.08% vs SYNC STEP rejF=2.2% →
  finished 7213 vs 9394 (+30% for sync).
- "Prediction mismatch is NOT fixable uniformly" — RESYNC catastrophe, HOLD net-
  negative, size-switch = forbidden hybrid. **The only thing that removes it is
  planning on actual state = sync.**
- The notes' recommendation: **decide the mode wholesale (STEP vs SYNC) via a full
  measurement INCLUDING warehouse/fulfill** before changing the flagship; they
  explicitly did NOT change it because warehouse data was missing at that time
  (`research_executor_in_step.md:155-162`, `executor_in_step_matrix.md:80-82`).
- That warehouse data now exists for fulfill-C (#31 vs #32, §1a) and it says
  **SYNC_STEP is +89% on fulfill-C** and ≈parity elsewhere.

### 3c. The competing data point: SIM_SYNC oracle says perfect-sync is NOT a pure win on fulfill (`results.md:134-158`)
- A "planner sees real positions" oracle (SIM_SYNC, not shippable) was run on
  fulfill-A/B vs SYNC_STEP baseline: **SIM_SYNC LOSES throughput**
  (fulfill-A 15897→14270 −10.2%; fulfill-B 21201→19379 −8.6%) even though planner
  errors drop 95% and pos_miss improves.
- Interpretation (`results.md:151-155`): EPIBTX *relies on speculative predict for
  reservation coordination* ("agent will leave → neighbor takes the cell").
  Planning strictly on now-state is myopic → −10% on dense warehouse. **Conclusion
  there: prediction desync is NOT the dominant fulfill problem; W%~30% idle,
  warehouse-topology planner quality, and 10k-agent scheduler matching are.**
- ⚠ This is in tension with §1a/3a (where SYNC_STEP *wins* +89% on fulfill-C).
  Reconciliation (not yet verified in any note): SIM_SYNC (full sequential
  real-position loop) ≠ SYNC_STEP (synchronous solve on actual at boundary, still
  speculative within the horizon). The two "sync" notions are different; the
  fulfill-C win is specifically from SYNC_STEP, not SIM_SYNC.

---

## 4. Regression warnings — which maps the gates break (critical for not breaking A/B/dense)

| change | what regresses | source |
|---|---|---|
| `LORR_ASYNC_STEP_RESYNC=1` | **EVERYTHING −99.5%** (rand-B 0.339→0.001, room-B/rand-A→0, maze→0.002). Catastrophic mass-idle. | `run_resync_hold.csv`; `research_executor_in_step.md:150` |
| `LORR_STEP_PRED_FALLBACK_HOLD=1` | net −3.2%: dense −5% (rand-C 0.958→0.813 −15%), tunnel +9%. Mixed → net worse. | `run_resync_hold.csv`; `research_executor_in_step.md:151` |
| SMALLMAP=200 default | none on dense (−1.4% noise), big + on simple/tunnel — BUT reverted as hybrid cop-out. | `research_executor_in_step.md:130-135` |
| switching flagship STEP→SYNC_STEP wholesale | per #31→#32 eval: fulfill-A −8% (11600→10652), bos −5.5% (7458→7049), rand-A −3.9% (5722→5498), iron −1.6% (39537→38914); fulfill-B +0.5%, room-B +3.7%, orz +1.7%. Net of these small losses vs the +0.320 fulfill-C gain made **#32 total 7.175 > #31 total 7.010** (`submission.md:84,87`). | `todo.md:415-416`; `submission.md:82-90` |
| executor delegation in STEP/SYNC (`LORR_STEP_USE_EXECUTOR=1`) | LOSS in both modes on all families (NONE is best): STEP −3.4..−31.7%, SYNC −2.3..−57.7%. Not relevant to resolve gates but confirms "apply the planner's horizon, don't re-coordinate." | `executor_in_step_matrix.md:29-50` |

**Key non-regression fact:** because RESOLVE_DIV/REJ only fire on *dirty*
boundaries and fall back to the exact SYNC recompute path that #32 proved healthy,
the gate (if it works) should leave fulfill-A/B/dense ≈ untouched (their
divergence is low / their plan stays feasible) while pulling fulfill-C toward the
SYNC number — i.e. it targets the +0.320 without paying the small wholesale-switch
losses on A/bos/rand-A. **This is the hypothesis; it has zero measured data.**

---

## 5. Recommended thresholds (if any) and whether validated

- **No threshold value for RESOLVE_DIV or RESOLVE_REJ is recommended anywhere, and
  none was validated.** The gates are described in code only (`executor_dispatch.cpp:1884-1922`).
  The code comments note the *encoding* (=0 → resolve on any; =100 → never; the
  reject gate is "map-agnostic" because narrow maps cascade-reject while open maps
  tolerate position drift) but give no tuned N.
- **SMALLMAP=200** is the only divergence-related threshold with a number, and it
  was **rejected** (hybrid), not adopted. free_cells reference points from code
  comment (`executor_dispatch.cpp:1929`): simple.map=9, tunnel.map=28, maze=666,
  dense≫ → "~100-200 cleanly separates tiny from dense." (Does not bear on
  fulfill-C, which is large.)
- **RESYNC/HOLD**: validated → both rejected (catastrophe / net-negative).
- **The actionable gap:** RESOLVE_REJ (reject-fraction gate) is the principled,
  map-agnostic mechanism the notes intended as the real fix, explicitly contrasted
  against the rejected RESYNC/HOLD/SMALLMAP. It has **never been run on fulfill-C
  (nor anywhere)**. First experiment to do: sweep `LORR_STEP_SYNC_RESOLVE_REJ`
  (and `_DIV`) on fulfill-C vs the fulfill-A/iron controls, expecting it to recover
  toward the #32 SYNC_STEP 11820 / 0.678 on C while staying ≈parity on A/B/dense.

---

## 6. Files mined (provenance)

- `loop_ideas/executor_in_step/research_executor_in_step.md` — RESYNC/HOLD/SMALLMAP
  results (lines 121-162); STEP-vs-SYNC executor matrix (76-107). NO fulfill rows.
- `loop_ideas/executor_in_step/run_resync_hold.csv` — RESYNC/HOLD throughput,
  maze/room/rand/simple/tunnel only.
- `run_step_full_fixed.csv` / `run_syncstep_full.csv` — STEP/SYNC per-executor,
  dense/simple/tunnel only (rand-B = closest cost10/3000 proxy, doesn't reproduce
  the collapse).
- `run_task3_smallmap.csv` — SMALLMAP gate, dense only.
- `run1/2/3_raw.csv` — early executor-in-STEP runs, dense/simple/tunnel only.
- `solution/readme/todo.md:407-448` — **the fulfill-C STEP-vs-SYNC eval (#31 vs #32)
  + cost=10 hypothesis** (primary fulfill-C source).
- `solution/readme/results.md:106-165` — fulfill-A/B mode matrix + SIM_SYNC oracle
  (the counter-evidence that perfect-sync isn't a pure win).
- `solution/readme/problem/submission.md:68,82-90,124` — per-submission fulfill-C
  history + #31/#32 ranking.
- `solution/readme/planners/planner_modes.md:533-851` — async predict-mismatch
  trace numbers (rand-A: rejF 21.2% async vs 2.2% sync).
- `solution/readme/planners/epibtx_vs_msepibtx.md` / `wiki/experiments/planner_mode_matrix.md`
  / `wiki/experiments/executor_in_step_matrix.md` — mode-by-family verdicts.
- `loop_ideas/scheduler_strack/03_warehouse_gap.md` — S-track (DEFAULT-planner)
  warehouse analysis incl. fulfill-C map facts (10000/cost10/3000ms/window4/25k
  ticks, `:42`); S-track-only, not the P-track STEP regression, but confirms map params.
- `solution/src/executor/executor_dispatch.cpp:1873-1957, 3260-3404` — gate bodies
  (verified the semantics/defaults quoted above directly from code).
