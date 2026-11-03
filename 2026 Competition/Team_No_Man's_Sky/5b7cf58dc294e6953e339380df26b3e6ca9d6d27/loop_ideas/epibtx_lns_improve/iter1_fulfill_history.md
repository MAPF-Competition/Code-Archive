# iter1 — EPIBTX_LNS on WAREHOUSE/fulfill: history mining + code-verified ideas

Lens: FULFILL/WAREHOUSE + iteration history. Goal: concrete code-anchored ideas to
raise the one-step EPIBTX objective score EPIBTX_LNS achieves within the ~250-520ms
per-tick budget on warehouse (fulfill-A 10000 agents, fulfill-B 5000). EPIBTX_LNS is
the inner solver of the flagship-candidate `PEPIBTX_LNS` best-of-N portfolio.

All claims below were re-verified against the CURRENT code (not the stale .md). The
flagship default is actually `EPIBTX(3)` STEP (config.hpp kDefaults / solution/README.md
:24); `PEPIBTX_LNS` is the candidate this task targets and runs as a best-of-N portfolio
both in SYNC (`executor_dispatch.cpp:983`) and STEP (`async_step_planner.cpp:555-633`).

---

## CRITICAL CONTEXT — DO NOT GAME THE OBJECTIVE (read first)

The one-step objective is `update_score` (epibtx.cpp:1137-1140):
```
diff = get_smart_dist(r,0) - get_smart_dist(r,desired);   // dp lookup
cur_score += sign * diff * robot_power[r];
```
= Σ_r (smart_dist(r,0) − smart_dist(r,desires[r]))·robot_power[r]. All-WAIT = 0.

**This score is a crude, GAMEABLE proxy for throughput.** History proved this hard:
- `loop_ideas/epibtx_snap/iter1/THROUGHPUT_VERDICT.md`: enabling the consider-gate in
  the GREEDY build (`LORR_EPIBTX_SCORE_GATE_WAREHOUSE`, still in code at
  epibtx.cpp:1609-1660) RAISES one-step score (+1.8M on fulfill-A, fulfill-B 427k→805k
  in the snapshot stand, `iter1/RESULTS.md`) but COLLAPSES real throughput on warehouse
  (fulfill-B 34669→2400, −93%) and on tunnels (−95..−99%). Mechanism: PIBT needs
  sacrificial backward moves to unjam corridors; those look net-negative one-step but
  are necessary. Forbidding them (or rewarding their absence) freezes the fleet.
- The SAME consider() applied as a POST-greedy destroy/repair (which is exactly what
  `EPIBTX_LNS::try_build`+`consider()` does) gives +17% throughput on fulfill-B
  (29668→34712, THROUGHPUT_VERDICT.md). So one-step score is positively correlated with
  throughput ONLY when optimized as post-greedy refinement, never as a construction gate.

**Implication for this task:** "raise the one-step objective score EPIBTX_LNS achieves"
must mean: (a) give EPIBTX_LNS MORE budget/iterations to climb the existing objective
(the safe lever — more refinement of an already-good base), or (b) better LNS search
moves that find higher-score non-worsening repairs — NOT reshaping the score function to
reward dropping sacrificial moves. Pure "score up" experiments that are not validated by
real throughput are worthless here. Acceptance: any objective-reshape must be A/B'd on
real fulfill throughput via run_remote.sh, default-off, and must not regress sacrificial
corridor-clearing (tunnel −99% is the tripwire).

---

## A. THE BIGGEST WAREHOUSE INEFFICIENCY (new, never raised) — nested thread oversubscription

### Title + source
Nested `launch_threads` in the PEPIBTX_LNS portfolio → smart_dist_dp/robot_desires
rebuild oversubscribes the box by threads² on every boundary. NOT in any prior .md.

### Code anchor (VERIFIED present)
- `launch_threads` (`solution/src/utils/tools.hpp:12-21`): spawns `threads_num` RAW
  `std::thread`s and joins — no pool, no cap.
- STEP-portfolio (the flagship-candidate path), `async_step_planner.cpp`:
  - portfolio count `async_step_portfolio_n = max(1, get_config().threads)` for
    PEPIBTX_LNS (line 224-225). On fulfill we run `--threads 16` ⇒ **pn = 16**.
  - `launch_threads(pn, ...)` (line 581) spawns 16 portfolio threads; each thread calls
    `solver.solve(...)` (line 618) and, on reuse, `persistent_portfolio[thr]->clear(...)`
    (line 615).
  - `EPIBTX::clear()` → `init_smart_dist_dp()` (epibtx.cpp:2815) AND `init_robot_desires()`
    (epibtx.cpp:2822).
  - `init_smart_dist_dp()` itself calls `launch_threads(get_config().threads = 16)`
    (epibtx.cpp:2645-2654).
  - `init_robot_desires()` itself calls `launch_threads(get_config().threads = 16)`
    (epibtx.cpp:2727-2731).
- SYNC portfolio mode 2 (default) has the identical nesting: `run_portfolio`
  `launch_threads(get_config().threads)` (pepibtx_lns.cpp:65) → each thread builds
  `EPIBTX_LNS solver(local_robots, end_time, seed_desires)` (3-arg ctor, line 75) →
  ctor calls `init_smart_dist_dp` + `init_robot_desires` (epibtx.cpp:2565-2566) → each
  fans out `launch_threads(get_config().threads)`.

### Current behavior
On fulfill with `--threads 16`, the dp/robot_desires recompute spawns **16 (portfolio) ×
16 (inner) = 256 OS threads** competing for 16 cores, twice per boundary (smart_dist +
robot_desires), every boundary. `init_smart_dist_dp` is `O(N·|ops|·depth·HM-lookup)` and
is the dominant per-tick init cost on fulfill-A (N=10000) — improve_fulfill.md G3 and the
STEP-portfolio comment (async_step_planner.cpp:198-208) both flag dp-rebuild as the cost
the persistent-instance design was added to amortize. The inner fan-out turns a
16-thread job into a 256-thread thundering herd: context-switch + allocator contention
(each inner thread `smart_dist_dp[r].assign(...)`) eats the per-tick budget that should
go to LNS iterations.

### The fix
When already inside a portfolio worker thread, the inner `init_*` must run SERIALLY (or
with a tiny fixed fan-out), not re-fan to `get_config().threads`. Two clean options:
1. A thread-local "inside parallel region" depth guard read by `init_smart_dist_dp` /
   `init_robot_desires`: if depth>0 ⇒ `worker(0, n_agents)` single-threaded. Add a
   `thread_local int g_parallel_depth` incremented around the portfolio `launch_threads`
   and the inner sites branch on it. Env-gate `LORR_EPIBTX_NESTED_THREAD_GUARD` (default
   off → byte-identical; on → inner init serial). The outer 16-way portfolio already
   saturates the cores, so serial inner init is strictly better utilization.
2. Or pass an explicit `inner_threads` arg (default `get_config().threads`, portfolio
   passes 1) down the ctor/`clear` path.

### Why it raises one-step score within budget
It does NOT change any plan — it returns wall-clock time. Less oversubscription ⇒ the
dp/robot_desires phase finishes faster ⇒ each portfolio instance gets more of the
250-520ms window for its `EPIBTX::solve()` + LNS destroy/repair loop ⇒ more `try_build`
sweeps ⇒ higher non-worsening cur_score reached per instance ⇒ better best-of-N. This is
the cleanest "more iterations = higher score" lever on warehouse and is correctness-safe
(pure scheduling change). Plausibly the single largest budget reclaim on fulfill-A.

### Already-tried?
NO. Not in any loop_ideas doc. improve_fulfill.md D3 ("shared smart_dist_dp") addressed
the *redundant recompute across instances*, not the *thread oversubscription within the
recompute*. They are orthogonal — D3 was about MSEPIBTX (different family); the
STEP-portfolio mode-2 deliberately gives each instance its OWN dp (pepibtx_lns.cpp:36-40,
"own dp"), so D3-style sharing was rejected for diversity. The nesting bug stands
independent of that decision.

### Flag-gating plan / port cost / impact
Flag `LORR_EPIBTX_NESTED_THREAD_GUARD` default-off (byte-identical). Map-agnostic is
fine (it only changes thread fan-out, no plan change), so no `*_RANDOM_ONLY` needed; if a
conservative reviewer wants warehouse-only, gate the guard with WAREHOUSE since fulfill is
where N is huge and the herd is worst. **Port cost: S/M** (thread_local depth counter +
two branch sites). **Impact: High** (fulfill-A especially; directly converts budget to
LNS iterations / score; zero plan-quality risk). MUST be measured for real wall-clock
gain on fulfill via run_remote.sh.

---

## B. PROMISING-BUT-UNFINISHED: worst-contributor-first destroy order (warehouse-gated)

### Title + source
Worst-contributor-first LNS destroy order. Source:
`loop_ideas/epibtx_snap/iter1/lns-convergence.md §B` (primary, conf 8) +
`iter1/RESULTS.md` (snapshot A/B). **Code was reverted** (`epibtx_lns.cpp откатан к HEAD`,
RESULTS.md:78) so it is NOT in current code.

### Code anchor (where it WOULD go; current code VERIFIED to lack it)
`EPIBTX_LNS::solve` LNS loop (`epibtx_lns.cpp:258-268`):
```
while (!skip_loop && get_now() < end_time) {
    if (!no_shuffle) { std::shuffle(order.begin(), order.end(), rnd.generator); }
    call_epibtx();
    lns_iterations++;
    ...
}
```
The sweep order is a uniform `std::shuffle`. `call_epibtx` (epibtx_lns.cpp:233-249) walks
`order` and `try_build`s each unvisited agent. `grep` confirms NO `LORR_LNS_DESTROY_ORDER`
/ `contrib` / `worst` anywhere in epibtx_lns.cpp today.

### Current behavior
Each sweep visits agents in random order, so the budget is spent uniformly across all N,
most of whom are already fine. On fulfill the score-dragging agents are a minority; a
random sweep stumbles onto them late. The contribution per agent is trivially computable
from materialized members: `contrib[r] = (smart_dist_dp[r][0] - smart_dist_dp[r][desires[r]])
* robot_power[r]` (both `smart_dist_dp` and `robot_power` are live members; `desires` live).

### The fix
Before each sweep, build the visit order sorted by `contrib[r]` ASCENDING (most-negative
first) instead of (or alternating with) `std::shuffle`. O(N log N) — same cost class as
the shuffle, once per sweep. Modes: 1 = worst-first always, 2 = worst-first then
shuffle-alternate (avoids re-attacking the same unimprovable worst set). Flag
`LORR_LNS_DESTROY_ORDER` (0=shuffle default) + `LORR_LNS_DESTROY_ORDER_WAREHOUSE_ONLY`.

### Why it raises one-step score within budget
It reaches a higher non-worsening cur_score in the FIRST few sweeps by repairing the
biggest negative contributors immediately, instead of waiting for a random sweep. This is
pure refinement of the existing objective (each `try_build` is still `consider()`-gated →
monotone non-decreasing) — so it cannot game the score and cannot freeze the fleet (it is
the LNS post-greedy path, not a construction gate). On the snapshot stand (which measures
this exact one-step score) it was the single highest-value lever.

### Already-tried? + outcome
PARTIALLY. Snapshot-stand A/B (`iter1/RESULTS.md`):
- **STANDALONE worst-first vs baseline** (RESULTS.md:18-22, parallel=8):
  fulfill-A −84454→+667594 LNS@200 (**+88%**, and @50 climbs out of negative);
  fulfill-B −3%; rand-A/room-A −8% (spends budget on unimprovable worst agents on open
  maps) — hence the WAREHOUSE-only gate.
- It was then ONLY tested STACKED with the consider-gate (the throughput-killer), where it
  looked bad (RESULTS.md:71-78) and was reverted together with the gate. **Worst-first
  standalone was never tested in REAL throughput** (only snapshot stand) and never with
  the warehouse gate alone. This is the key unfinished thread: the +88% snapshot win on
  fulfill-A came from a path-quality improvement, not from gating sacrificial moves, so it
  may translate to real throughput where the gate did not.

### Flag-gating / port cost / impact
`LORR_LNS_DESTROY_ORDER={1,2}` + `_WAREHOUSE_ONLY`, default 0 → byte-identical (the
std::shuffle path untouched). **Port cost: S** (one reorder buffer, ~30 lines in
`EPIBTX_LNS::solve`). **Impact: High on fulfill-A, Med fulfill-B** (snapshot-validated
+88% on A); **Risk: Med** — must be re-validated on REAL fulfill throughput (snapshot
score ≠ throughput, and the snapshot harness forces `LORR_EPIBTX_DIJKSTRA_LAMBDA=0` so it
does NOT see the shipped congestion-Dijkstra the real flagship uses — RESULTS.md:97-101).
Re-implement clean (do NOT resurrect the consider-gate with it).

---

## C. PROMISING-BUT-UNFINISHED: extra score-gated base passes before the LNS loop (huge N)

### Title + source
LNS pre-passes. Source: `loop_ideas/epibtx_snap/iter1/lns-convergence.md §C` (conf 7).
Reverted (not in current code; grep confirms no `LORR_LNS_PRE_PASSES`).

### Code anchor (VERIFIED current)
`EPIBTX_LNS::solve` (epibtx_lns.cpp:198-202): exactly ONE base pass
`EPIBTX::solve();` then the destroy/repair loop. By contrast the STEP `EPIBTX` branch
(async_step_planner.cpp:639-661) runs up to `solve_passes` (=2, +op_inherit forces ≥2)
score-gated `EPIBTX::solve()` passes — a cheaper, higher-yield refinement than the first
few LNS sweeps on huge instances. `EPIBTX::solve()` re-enters WITHOUT clear() (clear is
separate), so calling it again is the same multi-pass — verified safe.

### Current behavior
On fulfill-A (10000 agents) the single base solve produces a weaker incumbent than the
multi-pass EPIBTX column; the LNS loop then spends its first sweeps recovering ground the
2nd base pass would have gotten more cheaply (a full build() re-run incl. the on-by-default
WAIT_RETRY post-pass).

### The fix
Between `EPIBTX::solve()` and the LNS loop, add up to `lns_pre_passes` extra score-gated
base passes (break when gain ≤ 1e-9). Flag `LORR_LNS_PRE_PASSES=N` (default 1 → no extra
pass → byte-identical, since the loop already does exactly one base solve).

### Why it raises one-step score within budget
Gives LNS the same strong starting incumbent the plain EPIBTX column enjoys → the
destroy/repair loop starts higher and climbs further within the budget. On fulfill where
the base solve dominates the early window this directly lifts the score the LNS reaches.

### Already-tried? + outcome
Snapshot stand only, and ONLY stacked with the consider-gate, where it HURT (it ate LNS
loop budget on top of the already-fixed base — RESULTS.md:58-65) and was reverted. It was
NEVER tested standalone (gate-off) in real throughput. Caveat from the author (conf 7):
pre-passes alone don't help fulfill-A's *negative* (the base passes are what produce it
without a gate) — but for the THROUGHPUT-validated flagship (which keeps sacrificial moves)
the value is "give LNS a stronger warm start", and on fulfill-B/dense it closed the
LNS-worse-than-EPIBTX-at-low-budget gap. Worth a clean standalone A/B.

### Flag-gating / port cost / impact
`LORR_LNS_PRE_PASSES=N` default 1 → byte-identical. **Port cost: S** (~8 lines).
**Impact: Med** (helps the warm-start on huge N; uncertain magnitude vs worst-first).
**Risk: Low-Med** (each pass is score-gated so it can't waste a converged pass; the only
risk is eating budget the LNS loop wants — measure). Stacks with B.

---

## D. ALREADY-TRIED ON rand-C, RE-TEST ON FULFILL: portfolio search-diversity knobs

### Title + source
B1 random-revisit + B2 stochastic-prune (per-instance LNS diversity). Source:
`loop_ideas/epibtx_snap/iter4/LNS_IMPROVEMENT_PLAN.md §B1/B2` and `iter4/iter1_results.md`,
`iter4/iter2_results.md`. **Implemented and present** in current code, default-off.

### Code anchor (VERIFIED present)
- B1: `LORR_EPIBTX_LNS_RAND_REVISIT=lo:hi` (epibtx_lns.cpp:53-74 cfg, 200-201/316-317
  sample `effective_revisit_`, used in try_build at epibtx_lns.cpp:140-142). Separator `:`
  (so `--env-sweep` doesn't split it).
- B2: `LORR_EPIBTX_LNS_PRUNE_PROB=p` (epibtx_lns.cpp:81-91 + 114-115 + 149-151): with prob
  p skip displacing the blocker (continue) before `remove_path(to_r)`.

### Current behavior / Already-tried outcome
On **rand-C ×3** (iter1_results.md, iter2_results.md): B1 alone −0.37%, B2 alone +0.15%,
combo +0.08% on replicas — ALL within ±0.5% noise. Diagnosis (iter1_results.md §A/B 3):
rand-C is SEARCH-SATURATED — greedy 20156 → single-LNS 24818 (+23%) → portfolio-12 25027
(+0.84%). best-of-12 already near the objective's ceiling on rand-C, so adding search
diversity does nothing. **These were NEVER tested on fulfill/warehouse.** improve_fulfill
.md and the iter4 diagnosis both note fulfill/dense have MORE headroom than rand-C
(congestion-Dijkstra gave +24%/+7% there vs +5% on rand). So B1/B2 may still pay on
fulfill where the portfolio is NOT saturated.

### Why it might raise one-step score on fulfill (not rand-C)
On fulfill-A (10000 agents, deep corridors) different revisit limits / prune branches make
portfolio instances explore genuinely different push-chain depths → wider best-of-N spread
→ the max-score instance is higher. The saturation that killed it on rand-C may not hold on
the larger, less-saturated fulfill search space.

### Flag-gating / port cost / impact
Already flag-gated default-off; just A/B `--env-sweep LORR_EPIBTX_LNS_RAND_REVISIT=off,2:20`
and `=off,4:24` and `LORR_EPIBTX_LNS_PRUNE_PROB=0,0.1,0.2` on fulfill-A/B (real
throughput). **Port cost: 0** (sweep only). **Impact: Low-Med** (prior on rand-C is noise;
fulfill untested — plausible but not high-confidence). **Risk: Low** (default-off, sweep).

---

## E. CONFIRMED-NOT-A-BUG / KNOWN DEAD-ENDS (so the loop doesn't re-propose)

### E1. "constructor-in-while-loop thrashing" (README/improve_fulfill.md id=05) — NO LONGER ON DEFAULT PATH
improve_fulfill.md A-table and README.md:62 cite `PEPIBTX_LNS(3)` on fulfill-B = 709
tasks, 1257 planner_errors, dead_tick 0.60, blaming a constructor inside a `while
(get_now()<end_time)` loop at "pepibtx_lns.cpp:38-51". **Status in current code:** the
default portfolio mode is **2** (`LORR_PEPIBTX_PORTFOLIO_MODE`, pepibtx_lns.cpp:42-47),
which does ONE `EPIBTX_LNS solver(...); solver.solve(seed)` per thread (pepibtx_lns.cpp:67-84)
— NO constructor-in-loop. The constructor-in-`while` only survives in the LEGACY mode 0
(`full_solve=false`, lines 86-96), which is NOT default. So the documented thrashing bug
is NOT present on the shipped/default path. **Could NOT confirm the bug in current default
code** — it was fixed by the iter4 B0 portfolio-mode rework. (Doc-staleness: README.md:62
and improve_fulfill.md §A row 05 / §A "Что точно НЕ работает" should be annotated as
fixed-by-mode-2.) NOTE: mode 0 still has the nested-thread issue from §A on top of the
per-tick re-construction; leave mode 0 as a dead A/B branch.

### E2. consider-gate in build_impl (`LORR_EPIBTX_SCORE_GATE[_WAREHOUSE]`) — CONFIRMED THROUGHPUT-KILLER
Present at epibtx.cpp:1609-1660. Raises one-step score massively but DESTROYS throughput
(THROUGHPUT_VERDICT.md: fulfill-B −93%, tunnels −95..−99%). The code comment itself
(epibtx.cpp:1614-1615) labels it "GAMEABLE-конфиг for anti-gaming validation". DO NOT
propose enabling it or any score-reshape that rewards dropping sacrificial backward moves.
This is the canonical "don't game the objective" trap for this task.

### E3. objective-reshape on rand-C (A2 arrive-bonus, dijkstra-λ retune) — SATURATED/NOISE
iter4 iter2_results.md: A2 arrive-bonus −0.14% on replicas; dijkstra_lambda sweep {3,6,12}
is a clean inverted-U peaking exactly at the shipped λ=6 (±0.6% either side). The main
"better metric" lever (congestion-Dijkstra REPLACE λ6) is ALREADY shipped in kDefaults
(config.hpp ~1455, dijkstra_warehouse=true) and optimally tuned. Remaining objective
headroom on rand-C is ~0. Re-test on fulfill only if a NON-saturated headroom is shown.

### E4. PEPIBTX_LNS2 master-budget cap (D1 from iter1/mt.md) — out of scope but noted
`mt.md §D1`: in `PEPIBTX_LNS2::solve_mt`, the master `EPIBTX::solve()` (WAIT_RETRY
multi-pass) can eat the whole budget so workers skip (`remaining_ms < min_worker_budget_ms()`
= 5ms, pepibtx_lns2.cpp:639-49). Proposed `LORR_PEPIBTX_LNS2_MASTER_BUDGET_FRAC` (N-gated,
default-off) to reserve worker budget. **Status: NOT implemented** (grep: only
`min_worker_budget_ms` exists, no master-budget knob). This is the MT wrapper, not
EPIBTX_LNS proper, but MT reuses the same try_build/consider loop and is the 3rd flagship
candidate — and MEMORY notes MT crashed on fulfill-B (project_pepibtx_lns2_state). Listed
for completeness; lower priority than §A which fixes the same "budget eaten before search"
disease at its most acute (the nested herd) for the portfolio path.

### E5. Other dead-ends (do not re-propose)
warm-start/op_inherit beyond what's shipped (forbidden by user constraints + already
shipped as scoring-bias); per-map planner dispatch (forbidden — map-gated flags OK);
follow_bonus convoy on tunnels (iter3 RESULTS −8.8%); path_progress λ on dense (iter3
noise); depth=2 (iter3 collapsed throughput); LNS scheduler on fulfill-B (improve_fulfill
id=24, −4.7%).

---

## F. SUMMARY — what is actually open for "EPIBTX_LNS score within budget on warehouse"

The objective itself is near-saturated and gameable; the real warehouse lever is BUDGET →
ITERATIONS, plus smarter (non-gaming) destroy ordering:

1. **§A nested-thread guard** — biggest, never-tried, pure budget reclaim (threads² herd
   on every boundary's dp/robot_desires rebuild). Highest EV, lowest risk. Bugfix-ish.
2. **§B worst-first destroy order (warehouse-only)** — +88% on fulfill-A in the snapshot
   stand standalone; only ever rejected when stacked with the throughput-killer gate;
   never validated in real throughput. Re-implement clean + A/B.
3. **§C LNS pre-passes** — stronger warm start on huge N; stacks with B; cheap.
4. **§D B1/B2 portfolio diversity on fulfill** — noise on rand-C (saturated) but fulfill
   untested and less-saturated; free sweep.

All default-off, byte-identical when off, validated on REAL fulfill throughput via
run_remote.sh (snapshot score is NOT a throughput proxy on dense warehouse and the
snapshot harness forces dijkstra λ=0, hiding the shipped congestion routing).
