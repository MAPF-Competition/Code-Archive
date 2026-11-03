# Room/small-map eval config-space research (2026-06-23)

Goal: understand why we score lower on rooms in eval than on the farm. Distinguish
(Q1) overfitting — tricky configs we silently underperform on (clots/blockage) — from
(Q2) genuinely-hard configs where absolute throughput is low but we're fine *relatively*.
Plus (Q3) reverse-engineer how eval scores.

Harness: `scratchpad/room_research.py` on mevspace, OMP=1, 14-wide (1 core/sim).
Room runs **sequential FW** (200 agents < PARMIN 1800), so 1 thread is eval-faithful.
Metric: `numTaskFinished` + `blocked_wait%` (clot signal, via analyze_run.py --json).

## Q3 — how eval scores (from docs + leaderboard JSON)
- **11 DISCRETE scored instances** (room-A, room-B are two independent line items —
  NOT per-map averages). Per-instance score = `my_tasks / best_known_tasks` (best
  across all teams). Total = sum of 11.
- Tasks sampled **uniform-random** from reachable cells (no distance-weighting).
- Each instance = ONE fixed hidden config + seed; ±13% is run-to-run jitter.
- => room-A is one fixed config. If our code mishandles *that* config, we lose ratio
  directly. Overfitting to our proxy config is a real risk.

## Per-instance parameter axes (official ranges) and where they live
| param | range | JSON/CLI | our room proxy |
|---|---|---|---|
| team size | 50–10k | teamSize | 200 |
| max counter | 3–10 | agentCounter | **3** (low end) |
| delay magnitude | 1–200 | delayConfig.min/maxDelay | 10–30 |
| delay duration dist | unif/gauss | delayConfig.durationModel | uniform |
| delay probability | .0005–.02 | delayConfig.pDelay | 0.01 |
| delay event dist | bern/poisson | delayConfig.eventModel | poisson |
| sim length | 3k–60k | --simulationTime | 3k/10k |
| **min comm time** | **250–5000ms** | --planCommTimeLimit (-t) | **1000** |
| errands/task | 2–5 | .tasks loc-list length | **2** (low end) |
| task dist | rand/dist | task generation | uniform |
| (numTasksReveal) | — | numTasksReveal | 1.5 |

We calibrated at the LOW corner of counter/errands/comm — maximal room to be fragile above.

## THE FINDING — a scheduler timeout bug (Q1), not a mis-tuned cap

Several configs collapsed to **0 throughput** (not low — zero): errands≥4, reveal=2.0,
comm≤500. Confirmed genuine at the binary level and via SCHED_TIMING:
```
[sched r10] 66.4 ms (limit 66) free_agents_left=200 free_tasks=400 assigned=0  (every round)
```
Root cause (my_scheduler.cpp assignment dispatch): for ≤400 free agents AND tasks we
build a full `na×nt` Hungarian cost matrix. The build is O(na·nt·errand_cost). When it
exceeds the scheduler's wall-clock budget it times out and falls through to
`spatial_greedy(.., endtime)` — but **endtime is already exhausted**, so greedy assigns
nothing too → 0 every round → permanent 0 throughput.

Our shipped config (errands=2, reveal=1.5, comm=1000) builds its 200×300 matrix in ~66ms
= JUST under the 66ms limit (barely works, ~520 tasks). Three eval-plausible axes tip it
over the cliff:
- **errands ≥ 4** — longer APSP chains, ~2–3× cost/cell.
- **reveal → 2.0** — free_tasks hits exactly 400 (200×2.0), biggest matrix.
- **comm ≤ 500ms** — smaller scheduler slice (~16ms), can't build even 200×300.

Eval-relevant? matrix build + Hungarian are SERIAL, so eval's 30 cores don't help IF the
config crosses the cliff. **BUT it does NOT bite current eval** (verified against real
leaderboard data): our best sub (8.299) room ratios are room-A 0.73, room-B 0.78, maze-A
0.80, maze-B 0.72 — healthy, never 0. Eval's room/maze configs sit in the safe zone. So
this fix is a zero-downside DEFENSIVE patch, NOT the explanation for room scores and NOT a
score lever. (My initial "explains low room" claim was WRONG — corrected after pulling the
real per-instance eval numbers; room is mid-pack, our worst is fulfill-A 0.43 / iron 0.67.)

### The fix (validated, strictly Pareto-safe) — `rrb_09b30cc6c475`
Reserve a slice of the scheduler budget for greedy: build Hungarian against
`build_deadline = endtime - reserve` (reserve = max(5ms, budget/4)); on timeout greedy
runs within the reserved remainder (no budget overrun). Configs that complete Hungarian
(the common case) are byte-identical; only the 0-collapse configs are rescued. Affects
only ≤400-agent maps (room/maze) — large maps (na>400) never enter the block, so
iron/orz/fulfill are untouched. SCHED_TIMING after fix: `0.0 ms (limit 66)`, free agents
draining = assignments happening, no overrun.

A/B (buggy 258142 → reserve-fix 09b30):
| config | buggy | fixed | note |
|---|---|---|---|
| base (control) | 510 | 521 | unchanged (within noise) |
| reveal=2.0 | **0** | **609** | full recovery |
| comm=250 | **0** | **562** | full recovery |
| comm=500 | **0** | **520** | full recovery |
| errands=4 | **0** | **122** | recovered (lower = genuinely longer tasks) |
| errands=5 | **0** | **89** | recovered |
| mag=100–200 | 0 | 1 | still ~0 — genuinely hard (frozen by delays), NOT the bug |

## Clean landscape (fixed binary) — Q1 vs Q2 per axis
All configs now non-zero. blocked_wait stays moderate (14–36%) everywhere — **no runaway
clot/gridlock on any surviving axis** => the 0.55 cap + room semaphore stack do NOT
catastrophically overfit. The only catastrophe was the bug.

- **max counter** 3→10: 521→427→404→359→292→287→225; bw% 28→18. Smooth decline, bw FALLS
  = HARD (slow actions), not a clot. (Q2)
- **pDelay** .0005→.02: 686→672→603→521→388; bw ~31→22. Smooth = HARD. (Q2)
- **errands** 2→5: 521→242→138→98; bw 28→36→32. Steep but graceful (longer tours). (Q2)
- **reveal** 1.0→3.0: 409→521→565→743; bw 32→14. MORE reveal = better (more task options,
  less idle). Not our knob — instance-set. Low reveal hurts us; high helps.
- **delay magnitude** (1–20)→(100–200): 618→521→45→3; bw 29→0.4. HUGE sensitivity: long
  delays freeze agents for big fractions of the run → near-zero completions. Genuinely
  HARD, dominant difficulty axis, not fixable by us. (Q2)
- **delay event/duration model** (bern/pois × unif/gauss): 521/539/546/552 — NEUTRAL.
- **comm time**: non-monotonic on 1 thread (557/552/521/318/433 for 250/500/1k/2k/5k) —
  NOT eval-representative (eval's 30 threads buy ~30× planner compute per -t ms). Only the
  collapse/no-collapse fact transfers; ignore absolute comm ordering from the farm.

## Verdict (corrected against real eval data)
- **Room is NOT a problem child.** Real eval ratios (best sub 8.299): room-A 0.73, room-B
  0.78, maze-A 0.80, maze-B 0.72 — mid-pack and never 0. Our actual worst maps are
  fulfill-A (0.43) and iron (0.67). The farm>eval room gap is normal farm-overscore.
- Q1 (overfit/clots): the only catastrophic mode found is the Hungarian-timeout bug, but
  it does NOT trigger on eval's room/maze configs (they're in the safe zone). It's a
  LATENT robustness issue. No clot/cap overfit collapse otherwise (blocked_wait 14-36%).
- Q2 (hard): counter, pDelay, errands, delay-magnitude are genuine graceful difficulty.
- Action: the timeout fix is zero-downside but is a DEFENSIVE patch, NOT a score lever —
  don't expect a room jump, don't burn an eval slot on it alone. If chasing room's ~25%
  headroom (722→~950), that's the throughput-ceiling/oversaturation/planner-quality
  structural work, same class as iron/orz — not a config knob.
- Byproduct: mevspace farm + room_research.py harness now enable fast small-map config
  sweeps (16-wide, 1 core/sim, OMP=1 = eval-faithful for <PARMIN maps) whenever needed.
