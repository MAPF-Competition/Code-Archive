# Iter4 — escape coordination optimum (open-dense rand)

> Synthesizer pass over the "priority-perturb / swap-kick / lookahead-coord" findings
> batch. Every load-bearing claim re-verified against code on 2026-06-29 (file:line
> cited). Baseline to beat: dense d3 SYNC_STEP, 10k, real pDelay, fair A/B (flag flip
> only): **EPIBTX_LNS ≈ 110k finished**, dense TOTAL noise floor **~1.5% within-run**
> (iter2_results.md:55-62). Detectable lever must be **>2% on the rand-dominated
> total** (rand ≈ 71k / 110k).

---

## Verdict

**Probably no >2% escape in this batch — but ONE candidate is genuinely new and
attacks the right object, so it is worth a single A/B before closing the search.**

The decisive thing this batch got *wrong* and the prior iters never nailed: the findings
keep saying "perturb the PRIORITY/power so low-priority agents claim cells first to
break PIBT deadlock." **That mechanism is already a no-op in the LNS sweeps**, because:

1. **The LNS recursion does NOT enforce the priority gate by default.**
   `EPIBTX_LNS::try_build` gates a push on `robots[to_r].priority <= inheritance_priority`
   **only when `lns_priority_gate()` is true** (epibtx_lns.cpp:240-244) — and that flag is
   **default-off** (`LORR_LNS_PRIORITY_GATE`, epibtx_lns.cpp:45-48). So during LNS sweeps
   a low-priority agent can *already* push out a high-priority blocker; the recursion is
   bounded only by `visited`/`revisit` + the score gate. The PIBT priority pecking-order
   exists **only in the baseline seed** (`EPIBTX::solve()` → `build_impl`, which IS
   priority-gated at epibtx_build.cpp:342,510), not in the LNS that runs 30-40 sweeps on
   top of it. "Let low-priority agents claim first" = flip a gate the LNS already doesn't
   apply. **Findings #1, #2, #7-swap-lens reverse-priority, #9-lookahead reverse-priority
   are therefore NOT the escape they claim.**

2. **`priority` and `robot_power` are two different objects, and the findings conflate
   them.** `robots[].priority` = heuristic distance-to-goal, set once per boundary
   (bridge_state_convert.cpp:223 `robot.priority = d`), drives only the *seed* push-gate.
   `robot_power` = `((N−rank)/(N+1))^exp`, exp=3.0 (epibtx.cpp:761,786), and during LNS it
   feeds **only the score** (epibtx_score.cpp:664-665) + the op-value tiebreak
   (epibtx_build.cpp:563). So "perturb power mid-solve" changes the *objective being
   hill-climbed*, not *what is reachable*. That is a real lever — but it is a lever on the
   **acceptance test**, which leads to the one idea below.

**The true lock (verified, precise).** The LNS accepts a destroy/repair iff the
**power-weighted distance-progress does not decrease** (`consider()`:
`old_score - anneal_tol_ <= cur_score`, epibtx_lns.cpp:183-188; `cur_score = Σ_r
(smart_dist(r,0) − smart_dist(r,desired))·robot_power[r]`, epibtx_score.cpp:664-665). A
WAIT op scores `diff=0`. The coordinated move that escapes rand's plateau is inherently
**sacrificial**: one agent must step back / wait (negative weighted progress) so two+
others can flow. With exp=3.0 the tail-agent weights are ~0.001, so any "make a
high-power agent wait to unblock low-power agents" move is **score-negative and rejected
by `consider()`**. rand's plateau is not a *reachability* limit (LNS recursion can reach
those states) — it is an **objective limit**: the greedy weighted-progress objective
*penalizes* the very moves that raise throughput. iter3 already established the search is
not budget-bound (30-40 sweeps/boundary, recursion finishes). So the only credible escape
is **changing what the LNS is allowed to accept**, not how it searches.

This rules out the "search harder" half of the batch (cluster generalizations, ILS kicks,
swap operators reached via the same `consider()` gate) — they all funnel through the same
score test and will reject the same sacrificial moves cluster-destroy already could not
accept (iter2: within-noise on total).

---

## TOP candidate

### Throughput-surrogate acceptance: flatten the power weight in the LNS *accept* test only (`LORR_LNS_ACCEPT_FLAT_POWER`)

**Why this is the one.** It is the only idea in the batch that targets the *verified*
lock (the acceptance objective), is genuinely absent, and is cheap + reversible. It does
NOT change the seed, the search order, the push-gate, or `robot_power` used in the seed —
it changes the *yardstick `consider()` uses to accept an LNS move* so that a sacrificial
unblock (high-power agent waits, ≥2 tail agents advance) can be **net-positive and thus
accepted**, letting the hill-climb walk into the throughput basin it currently rejects.

**Concrete mechanism.**
- Keep the seed and `robot_power` exactly as today (byte-identical baseline when off).
- During LNS sweeps, track a *second* score `accept_score = Σ_r (smart_dist(r,0) −
  smart_dist(r,desired)) · w_accept[r]` where `w_accept[r]` is a **flattened** weight,
  e.g. `pow(base_power_linear[r], accept_exp)` with `accept_exp ∈ {0.0, 0.5, 1.0}`
  (0.0 = pure agent-count / throughput surrogate, 1.0 = linear). `consider()` accepts on
  `accept_score`; `cur_score` (the exp=3.0 objective) stays the *reported/return* score so
  the portfolio best-of-N selection is unchanged. (Or simpler v1: a single
  `accept_exp` recompute of a parallel weight vector, no second telescoping needed if you
  recompute `accept_score` from scratch per `consider()` — but per-call recompute is O(N);
  prefer the telescoped delta like `update_score`.)
- This makes "agent A (near goal, high power) waits one step so agents B,C (tail) each
  advance one cell" a **positive** `accept_score` move (2 tail gains × flat weight > 1
  high gain × flat weight), which the exp=3.0 `cur_score` rejects today.

**First step (do this exactly).** Add a default-0 env knob `LORR_LNS_ACCEPT_FLAT_POWER`
(an exponent, parsed like `lns_anneal_tol` at epibtx_lns.cpp:98-108; `<=0 or unset → 0 →
disabled → byte-identical flagship`). When set to a value `e>0`, in
`EPIBTX_LNS::consider()` (epibtx_lns.cpp:183) compare against an `accept_score` maintained
alongside `cur_score`. Maintain `accept_score` by mirroring `update_score`
(epibtx_score.cpp:663-665): wherever `cur_score += sign*diff*robot_power[r]` runs, also do
`accept_score += sign*diff*accept_power[r]`, with `accept_power[r] = pow((max_weight −
order_weight_scratch[r])/max_weight, e)` (the *linear* power before the exp=3.0, recomputed
once in `recompute_order_and_power`, epibtx.cpp:761 — that linear `power` is the natural
hook; store it in a new `accept_power` vector next to `robot_power`). Gate the same map
families as `robot_power_exponent` (SIMPLE/RANDOM/ROOM/MAZE, epibtx.cpp:774-779) so
warehouse/iron/eval stay byte-identical. Sweep `e ∈ {0.0, 0.5, 1.0}` on rand-A/C×2 (p64
t1, d3, SYNC_STEP, real pDelay, `--env-sweep LORR_LNS_ACCEPT_FLAT_POWER=0,0.5,1.0`),
2-run mean, compare rand finished vs flagship; >2% on the rand total clears the bar.

**Honest risk.** Medium-high it lands within-noise anyway: (a) `obj_uniform_power`
(epibtx.cpp:746-759, default-off) already flattens power to 1.0 for the *whole* objective
and is shipped-off — if uniform-power were a rand win it would likely already be on, so
flattening *acceptance* is a softer cousin of a knob that didn't ship (CHECK its rand A/B
history before burning a run; see Rejected note). (b) Loosening acceptance can let the LNS
drift the high-power objective down (more agents milling, fewer *completions*) — `obj_arrive_bonus`
(epibtx_score.cpp:726-734, default-off) exists precisely because "distance-progress ≠
completions", and flattening acceptance could *worsen* completions even as it raises
progress-spread. Net: this is a real, novel, on-target probe, but it is a **probe**, not a
likely submit — flagged as such.

---

## Ranked findings

Ranked by credible >2%-on-rand-total escape potential. Novelty assessed against the
verified architecture (LNS priority-gate default-OFF; `priority`≠`power`; lock = score
acceptance).

| # (lens) | finding | rank | novel vs existing? | >2% on rand? | verified note |
|---|---|---|---|---|---|
| **NEW (synth)** | **Flat-power LNS *acceptance* yardstick** (`LORR_LNS_ACCEPT_FLAT_POWER`) | **TOP** | **Yes** — no knob alters the `consider()` weight independently of the reported score; `obj_uniform_power` flattens the *whole* objective+selection, not just acceptance | **maybe** | Targets the verified lock (acceptance penalizes sacrificial unblocks). Distinct from `obj_uniform_power` (which also flattens selection/seed). Probe, not submit. |
| #3 (priority-perturb) | Multi-agent **power-skew destroy** (flatten power for the destroyed group during repair) | med | partially — group-local weight is new; but it's the same flat-power idea *scoped to a cluster*, riding the already-within-noise cluster-destroy path | unlikely | cluster-destroy itself is within-noise on total (iter2). Scoping the flat-power accept to the cluster is a strictly weaker version of the TOP idea. If TOP lands, this is the natural refinement; if TOP is within-noise, this is too. |
| #4 (priority-perturb) | Portfolio **per-instance power exponent variance** (thread 0→1.5 … 15→4.0) | low-med | partially — portfolio varies seed + own_dp (pepibtx_lns.cpp:66,73-77), never config; per-instance exp is unused | unlikely | Real un-used lever, BUT: (a) best-of-N picks the instance with highest `cur_score`, and `cur_score` is computed with *that instance's* exp — so instances with different exp are **not score-comparable** (best-of-N across heterogeneous objectives is ill-defined; you'd be picking "whoever's exp inflates score most", not "best plan"). Needs a common yardstick to be meaningful → collapses into the TOP idea's "report one score, accept on another". As written it's likely noise or worse. |
| #6/#10 (swap-kick / lookahead) | **Pairwise SWAP operator** (two mutual-blockers exchange cells) | low | mechanically new (no pairwise exchange in EPIBTX_LNS) | unlikely | Genuinely absent, BUT the swap is *accepted via the same `consider()` score gate* (any impl must call consider/score). A pure cell-exchange between two agents that both keep progress is already reachable by the gate-off recursion (epibtx_lns.cpp:250-264 swaps blockers in/out); a swap where one *loses* progress is rejected by the score, same as cluster-destroy's sacrificial moves were. So SWAP reaches no state the score will newly accept. Effort 80-150 lines for ~0 new acceptances. The msepibtx comment about "swaps unreachable single-agent" refers to *reachability*, which the gate-off LNS recursion already has. |
| #1 (priority-perturb) | Per-sweep **power exponent perturbation** (stochastic multiplier on low-power) | low | partially | no | Perturbs the score weight stochastically per sweep — but (a) it perturbs `cur_score`, which is *also* the best-of-N selection key → corrupts portfolio selection; (b) it's an unprincipled, noisier version of the TOP idea's principled flat-accept. Use TOP instead. |
| #5 (swap-kick) / #11-low (lookahead) | **ILS large random kick** (destroy 30-50%, reset to WAIT, re-converge) | low | yes (no macro restart; anneal+best_incumbent are micro/rollback) | no | iter3 verdict stands: rand is NOT budget-bound (30-40 sweeps converge). A big kick re-converges to **the same plateau** because the *objective* is unchanged — ILS escapes *search* basins, but rand's plateau is an *objective* basin (the score rejects the escape moves). Kicking and re-climbing the same hill lands on the same peak. Within-noise expected; also high regression risk (desire-reset must respect primitive locks, epibtx.cpp init_seed_desires). |
| #2 (priority-perturb) / #7 (swap-kick) / #9 (lookahead) | **Reverse / ascending-priority sweep** | reject | **No** | no | Three findings restate this; iter2_ideas.md:98,136-143 already proposed it ("Reverse-power sweep phase", rank 3, "likely within-noise"). AND it's doubly moot: (a) `shuffle` already destroys power-order symmetry every sweep (epibtx_lns.cpp:492); (b) the LNS push-gate is **off by default** so "low-priority repairs first" doesn't even change what pushes are legal — it only reorders processing, which shuffle randomizes anyway. No new acceptances. |
| #3 (lookahead) | **Two-agent mutual-conflict joint re-plan** (enumerate 2×2 top ops) | reject | partially (narrower than `multi_conflict`) | no | `multi_conflict` (epibtx_lns.cpp:265-291, default-off) already resolves an op blocked by ≥2 agents transactionally with a `consider()` gate. A 2-cycle is a special case; enumerating 2×2 still funnels through `consider()` and rejects sacrificial pairs. Same score-lock wall, more code. |
| #2 (lookahead) | **Forward mutual-blocking penalty in score** (0.5-1 depth lookahead in smart_dist tiebreak) | reject | yes (no forward sim in planner score) | no | Adds a *penalty* term to the score — but penalties make `consider()` **stricter**, not looser, so it can only reject MORE moves, never accept the sacrificial unblocks rand needs. Wrong direction for an *escape*. Also O(ops·depth·6) per op in the hot path (the proven-NEUTRAL/memory-bound `get_used` neighbourhood, project_epibtx_lns_speedup_occ_gate) → cost with no upside. |

---

## Rejected / factually-wrong claims (do not re-propose)

- **"Perturb priority so low-priority agents claim cells first to break PIBT deadlock"**
  (#1, #2, #3-priority, #7-swap, #9-lookahead — the spine of the batch): the LNS sweeps
  **do not apply the priority gate by default** (`LORR_LNS_PRIORITY_GATE` off,
  epibtx_lns.cpp:45-48,242). Low-priority agents can *already* push high-priority blockers
  during LNS. The PIBT pecking-order lives only in the *seed* (`build_impl`,
  epibtx_build.cpp:342,510). Flipping/perturbing the priority order changes only
  processing order, which `shuffle` already randomizes (epibtx_lns.cpp:492). **Not an
  escape mechanism.**
- **"`robot_power` perturbation lets low-priority agents claim contested cells"** (#1, #4):
  conflates `priority` (the gate object, = distance-to-goal, bridge_state_convert.cpp:223)
  with `robot_power` (the score weight, epibtx_score.cpp:665). Perturbing `robot_power`
  changes the *objective*, not reachability. The principled form of this is the TOP idea
  (flat *acceptance* weight); the raw "stochastic multiplier on cur_score" forms corrupt
  best-of-N selection (cur_score is the selection key).
- **Reverse-power / ascending-priority sweep** (#2, #7, #9): already in iter2_ideas.md
  (rank 3, "likely within-noise"); doubly moot given gate-off LNS + existing shuffle.
- **ILS macro-kick** (#5, #11): rand is not budget-bound (iter3, 30-40 sweeps converge);
  re-converging an unchanged objective returns to the same plateau.
- **Pairwise SWAP / 2-agent joint re-plan as an *escape*** (#6/#10-swap, #3-lookahead):
  reachability is not the limit (gate-off recursion already swaps blockers in/out,
  epibtx_lns.cpp:250-264); the score `consider()` is the limit, and a swap funnels through
  the same gate. Reaches no newly-acceptable state. (Still fine as a *diversification*
  operator, but iter2 cluster-destroy already showed multi-agent destroy is within-noise
  on the rand-dominated total.)
- **Forward-blocking penalty in score** (#2-lookahead): a penalty tightens `consider()`,
  the opposite of an escape; plus hot-path cost on the proven memory-bound get_used
  neighbourhood.
- **BEFORE running the TOP A/B, check `obj_uniform_power` rand history.** If
  `LORR_EPIBTX_OBJ_UNIFORM_POWER=1` was already A/B'd on rand and lost (it flattens the
  whole objective to 1.0, epibtx.cpp:746-759, and ships off), the flat-*acceptance*
  variant is a softer cousin and the prior on it landing >2% drops sharply — say so and
  consider not spending the run. (Grep `obj_uniform_power` in readme/planners/results.md /
  BENCHMARK_BASELINES.md first.)
