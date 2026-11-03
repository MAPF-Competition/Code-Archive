# EPIBTX_LNS — algorithm-internals idea mining (iter1)

> Lens: **search internals** of `EPIBTX_LNS::solve(seed)` — the inner solver that
> `PEPIBTX_LNS::run_portfolio` runs N times (best-of-N, `LORR_PEPIBTX_PORTFOLIO_MODE=2`,
> each thread = one independent full `solve(thr_seed)` with its own dp). Goal: raise the
> one-step EPIBTX objective each instance reaches within a fixed per-tick budget. Improving
> the inner search transitively improves the flagship PEPIBTX_LNS portfolio.
>
> Everything traced to code (read function bodies, not comments). HM-only snapshot replay
> (`DIJKSTRA_LAMBDA=0, STUCK_LAMBDA=0, OP_INHERIT=0`) → ideas must improve the LNS *search*,
> not the cross-tick layers. All proposals env-gated, default-off = byte-identical flagship.

---

## 0. How the search actually works today (verified by tracing)

### 0.1 Objective the LNS maximizes
`EPIBTX::update_score` (`epibtx.cpp:1176`):
```cpp
const int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);
cur_score += sign * diff * robot_power[r];
```
⇒ `cur_score = Σ_r (smart_dist_dp[r][0] − smart_dist_dp[r][desires[r]]) · robot_power[r]`.
`get_smart_dist(r,x)` = O(1) lookup into `smart_dist_dp` (`epibtx.cpp:1161`). All-WAIT = 0.
`robot_power[r] = power0^exp` ∈ (0,1] (`recompute_order_and_power:2144`, exp=3 on
{SIMPLE,RANDOM,ROOM,MAZE} else 2). On HM-only replay the optional addends
(tflow/dijkstra/stuck/congestion/follow/arrive/path_progress) are all OFF, so
`smart_dist = (compressed) HM(endpoint→target)·ops_size − op_index`.

### 0.2 The LNS loop (`EPIBTX_LNS::solve`, `epibtx_lns.cpp:198`)
```
solve(seed):
  rnd = Randomizer(seed);
  effective_revisit_ = RAND_REVISIT ? rnd.get(lo,hi) : 0;     // B1 (default off)
  EPIBTX::solve();                                            // 1 greedy base pass
  best_score = cur_score; best_desires = desires;            // only used if best_incumbent
  while (now < end_time):
     shuffle(order, rnd);                                     // full random order
     call_epibtx();   // for r in order: if visited[r]!=vc try_build(r)
     (best_incumbent off by default → no snapshot)
```
`call_epibtx` bumps `visited_counter`, then walks the *shuffled full order*, calling
`try_build(r)` on each not-yet-visited agent. One sweep = O(N·|ops|).

### 0.3 try_build — the destroy/repair (`epibtx_lns.cpp:102` + `:176`)
```cpp
void try_build(uint32_t r):                  // root entry, :176
  old_score = cur_score;
  remove_path(r);                            // DESTROY: tear down r's current op
  if (try_build(r,counter) != ACCEPTED) add_path(r);   // REPAIR or restore

RetType try_build(uint32_t r, counter):      // :102
  for (desired : robot_desires[r]) {         // r's ops, sorted by smart_dist ASC
     desires[r] = desired;
     to_r = get_used(r);
     if (to_r == -1) {                        // op feasible
        add_path(r);
        if (consider()) return ACCEPTED;      // accept iff non-worsening
        else { remove_path(r); restore; return REJECTED; }
     } else if (to_r != -2) {                 // single blocker to_r
        if (in_curr_chain || revisit_exceeded || priority_gate) continue;
        if (PRUNE_PROB && rnd…) continue;      // B2 (default off)
        remove_path(to_r); add_path(r);
        res = try_build(to_r, ++counter);      // RECURSE: re-home displaced agent
        if (res==ACCEPTED) return ACCEPTED;
        if (res==REJECTED) { undo; restore; return REJECTED; }
        remove_path(r); add_path(to_r);        // push failed, try next op
     }
     // to_r == -2 (≥2 distinct blockers): op is just SKIPPED (no multi-push in LNS)
  }
  return FAILED;
```
`consider()` (`epibtx_lns.cpp:95`): `old_score - 1e-6 <= cur_score`. The whole push-chain
is measured against `old_score` captured **once** at the root → a chain is accepted only
if the global score did not worsen. **Consequence: `cur_score` is monotone non-decreasing
across the entire LNS loop. It is a strict first-improvement hill-climb.**

### 0.4 Key structural facts (verified)
1. **No multi-blocker push in LNS.** `to_r == -2` → the op is silently skipped
   (`epibtx_lns.cpp` for-loop falls through). `build_impl` (base greedy) has an env-gated
   `multi_conflict` path, but `try_build` does not — so in dense pockets, any useful op that
   touches ≥2 reserved slots is unusable by the repair.
2. **WAIT (op 0) is not in `robot_desires` for free agents.** `init_robot_desires`
   (`epibtx.cpp:2676`) starts the loop at `desired=1`; op 0 is only force-added for
   in-primitive / in_delay agents. A displaced free agent **cannot choose to WAIT** during
   repair — it must move, even if every move worsens its own term. The repair can swap one
   moving op for another but can never "park" an agent.
3. **Root order is a uniform shuffle every sweep** — repair effort is spread uniformly over
   all agents, including already-optimal ones; the agents *dragging the score down* (or the
   agents that are blocked and waiting) are not prioritized.
4. **Each thread's `effective_revisit_` is sampled once per `solve`** and is the only
   per-instance behavioral diversity besides the shuffle seed. Without RAND_REVISIT all N
   portfolio instances run the *identical* deterministic hill-climb modulo shuffle order →
   best-of-N has limited spread (this matches the iter3 finding that portfolio best-of-N
   barely beat single, and rand-C between-run variance is ~2.5%).
5. **`best_incumbent` snapshot/restore is implemented and correct** (`epibtx_lns.cpp:255-295`)
   — it two-phase rebuilds `used_pos`/`used_edge` from `best_desires`. Today it is a near
   no-op because the loop is monotone. **It is the enabling safety net for any non-monotone
   move** (idea 1).

---

## 1. Prior history — what was already tried (do NOT re-propose blindly)

Verified against `loop_ideas/epibtx_snap/iter1..4/` + grep of current source.

| Idea | Flag | Status | Outcome |
|---|---|---|---|
| Worst-contributor-first destroy order | `LORR_LNS_DESTROY_ORDER` (1/2) + `_WAREHOUSE_ONLY` | **Implemented in iter1, then REVERTED** (epibtx_lns.cpp rolled back to HEAD) | snapshot bench: fulfill-A big win (+88%@200), but **dense rand-A/room-A −8%** (wastes budget re-attacking unimprovable worst agents on open maps); combined with score-gate it *hurt* (44268 vs 523118). **NOT in current code.** |
| LNS pre-passes (extra score-gated base passes) | `LORR_LNS_PRE_PASSES` | Implemented iter1, then refuted | extra base passes eat the LNS-loop budget on fulfill → LNS columns worse. Refuted twice. **NOT in current code.** |
| Strict consider (drop −1e-6 slack) | `LORR_LNS_STRICT_CONSIDER` | **Exists in current code** (`epibtx_lns.cpp:27,96`) | never A/B'd on real throughput; pure experiment knob. |
| best_incumbent on | `LORR_LNS_BEST_INCUMBENT` | Exists, default-off | ~no-op today (monotone loop); only valuable with a non-monotone move. |
| Random revisit per instance (B1) | `LORR_EPIBTX_LNS_RAND_REVISIT=lo:hi` | **Implemented, default-off, A/B PENDING** | not yet measured on real throughput. |
| Stochastic prune push-chain (B2) | `LORR_EPIBTX_LNS_PRUNE_PROB=p` | **Implemented, default-off, A/B PENDING** | not yet measured. |
| Base build_impl score-gate | `LORR_EPIBTX_SCORE_GATE[_WAREHOUSE]` | Committed (default-off) | fixes negative fulfill-A *base*; **GAMEABLE** (forbids sacrificial backward → tanks throughput on tunnels −99%, per MEMORY.md). For the *base*, not the LNS. |
| objective reshape (follow / path_progress / arrive / near-goal power) | various `LORR_EPIBTX_OBJ_*` | Implemented default-off; mostly noise | iter3: one-step endpoint score weakly correlates with throughput; aggressive optimization didn't help. **Branch A is low-EV; the task explicitly wants search improvements, not objective gaming.** |
| multi_conflict / bargaining in base | `LORR_EPIBTX_MULTI_CONFLICT` | Exists for `build_impl` only | not wired into LNS `try_build`. |

**Hard-excluded (project rules):** warm-start / horizon-memory / time-shifted seed; per-map
planner dispatch (map-gated FLAGS via `*_RANDOM_ONLY` are fine); objective gaming.

**Net takeaway for this iter:** the two *implemented* diversity knobs (B1, B2) are unmeasured;
worst-first/pre-passes are dead ends on dense; the genuinely *un-tried* search levers are
**(a) escaping the monotone hill-climb (plateau diversification / annealing)**,
**(b) multi-blocker repair inside try_build**,
**(c) focusing repair budget where the score is leaking instead of a uniform shuffle —
without the worst-first starvation that killed DESTROY_ORDER**, and
**(d) cheap per-instance behavioral diversity to make best-of-N actually pay.**

---

## 2. IDEAS (ranked; each anchored to code)

---

### IDEA 1 ★ — Plateau-escape: accept lateral (equal-score) repairs to diversify, guarded by best_incumbent

**Code anchor:** `EPIBTX_LNS::consider()` `epibtx_lns.cpp:95`; loop `epibtx_lns.cpp:258-295`.

**What it does now (quoted):**
```cpp
bool EPIBTX_LNS::consider() {
    if (lns_strict_consider()) { return old_score <= cur_score; }
    return old_score - 1e-6 <= cur_score;          // non-worsening only
}
```
The loop keeps shuffling and re-sweeping, but because every accept is non-worsening and the
base greedy already sits at a strong local optimum, after the first 1–2 sweeps the score
**plateaus**: subsequent sweeps almost never find a strictly-improving chain, so the
remaining budget (the bulk of 250–520ms) is spent re-deriving the same configuration. The
`-1e-6` slack lets *some* lateral churn through, but it is undirected.

**The change (concretely):** add a bounded *non-monotone* acceptance that lets the search
leave a plateau and explore a neighboring basin, with `best_incumbent` guaranteeing we never
return worse than the best seen.
- New flag `LORR_EPIBTX_LNS_ANNEAL=tol` (double, default 0 = off). When `tol>0`, `consider()`
  returns `old_score - tol <= cur_score` (accept chains that worsen by up to `tol`), AND the
  loop force-enables the existing `best_incumbent` snapshot/restore path (so the final result
  is the best score ever seen, never the last accepted).
- Variant `tol` as a fraction of a "typical agent term" (e.g. `tol = frac · median(|contrib|)`)
  so it is map-scale-robust; or a simple absolute `tol`.
- Optionally decay `tol` toward 0 as `now → end_time` (anneal): broad exploration early,
  pure hill-climb to lock in late. Cooling read from `(end_time-now)/(end_time-start)`.

**Why it raises the one-step objective within the same budget (search argument, not gaming):**
the current loop is a deterministic-modulo-shuffle first-improvement climb that **converges
and then idles**. The objective it could still gain is locked behind moves that require a
*temporary* 1-step regression (e.g. swap agent A to a slightly worse op so agent B can take a
much better op — a classic LNS "ruin & recreate" that a strict non-worsening gate forbids at
the root because `old_score` is captured once). Allowing bounded worsening + keeping the best
incumbent is the textbook way to convert idle budget into score on a plateau. Crucially this
is **not** objective gaming: we still *report and keep* the genuine max `cur_score`; we only
relax the *path* to reach it. The `best_incumbent` restore makes it strictly ≥ today.

**Risk / correctness + gating:** non-monotone acceptance without the incumbent guard could
return a worse plan — mitigated by forcing `best_incumbent` on whenever `tol>0` (the snapshot
code at `:255-295` is already verified to rebuild reservation tables correctly). Too large
`tol` → random walk that never converges → guarded by the incumbent (worst case = base score)
and by the cooling schedule. Default `tol=0` → `consider()` byte-identical, `best_incumbent`
untouched → flagship byte-identical. Per-instance diversity bonus: sample `tol` per portfolio
thread from `rnd` (like B1) so different instances explore different basins → best-of-N pays.

**Port cost:** **S** (modify `consider()` to read a per-instance `effective_anneal_tol_`, set
it in `solve(seed)` next to `effective_revisit_`, and OR the `best_incumbent` bool with
`tol>0` in the loop). ~25 lines, no new data structures.

**Confidence:** 7/10 that a tuned `tol` beats the monotone loop at fixed budget on dense
(where the plateau is reached early and budget is wasted). The iter3 caveat (one-step score
weakly tracks throughput) is about *objective reshape*; this is about *reaching a higher value
of the same objective*, which is exactly the task's brief.

---

### IDEA 2 ★ — Multi-blocker repair inside try_build (port `build_impl`'s multi_conflict to the LNS leaf)

**Code anchor:** `EPIBTX_LNS::try_build(r,counter)` `epibtx_lns.cpp:117-169`; reuse
`EPIBTX::collect_conflicts` (`epibtx.cpp:1452`), `can_inherit_all` (`epibtx.cpp:1516`),
`build_multi_conflict` (`epibtx.cpp:1541`).

**What it does now (quoted):** in `try_build`, the `else if (to_r != -2)` branch handles a
**single** blocker; the `to_r == -2` case (≥2 distinct blockers on the op's path) is **not
handled at all** — the for-loop simply moves to the next `desired`. So in any congested
pocket, the moment r's best op touches two reserved slots, that op is unusable by the repair,
and r falls back to a worse op or to no-op.

`build_impl` (the base greedy) DOES have a multi-blocker path
(`epibtx.cpp:1661-1712`, env-gated `multi_conflict_enabled_`): it collects all blockers
(bounded `multi_max_deps_=4`), checks `can_inherit_all`, and transactionally re-homes them
together via `build_multi_conflict` with an incremental undo journal. **This machinery already
exists and is correctness-tested; it is just not invoked from the LNS leaf.**

**The change (concretely):** in `try_build(r,counter)`, when `to_r == -2` and a new flag
`LORR_EPIBTX_LNS_MULTI=1` is set, run the same `collect_conflicts` → `can_inherit_all` →
`build_multi_conflict` sequence as `build_impl`, but with the **LNS `consider()` gate** at the
accept (so the joint re-home is accepted only if globally non-worsening, preserving the LNS
contract). On REJECTED/FAILED, fall through to the next `desired` exactly as today.

**Why it raises the objective within budget:** in dense rand and warehouse, the backlog
(`improvement_backlog.md §1.3`) and W-reasons diagnostics show ≥2-blocker conflicts are a
*major* source of forced WAITs ("almost any useful op in a dense column touches ≥2"). Today
the LNS repair can't resolve them at all, so those agents stay at WAIT (0 contribution) and
the score is capped. A consider()-gated joint re-home lets a cluster of agents move together
when no single-push chain can — a strictly larger repair neighborhood at the same per-iteration
cost class (bounded by `multi_max_deps_`/`multi_max_attempts_`).

**Risk / correctness + gating:** the transactional undo journal must restore `used_pos`/
`used_edge`/`desires`/`visited*` exactly on REJECTED (it does — `rollback_multi_undo`,
`epibtx.cpp:1419`, is the existing tested path). The LNS leaf currently has a **skipped_init
guard** the base path also has (`epibtx_lns.cpp:136-138`) — must keep `has_skipped_blocker`
handling. Recursion ×K under a tight budget → the existing `multi_max_attempts_=32` cap
applies; add the `counter%4` time-check the LNS already uses (`epibtx_lns.cpp:103`). Default
flag off → `to_r==-2` falls through as today → byte-identical. **Map-gate option:** dense pockets
are most common on RANDOM/warehouse; offer `LORR_EPIBTX_LNS_MULTI_RANDOM_ONLY` mirroring the
`*_RANDOM_ONLY` pattern if open-map cost regresses.

**Port cost:** **M** (wire 3 existing functions into one new branch; the hard part — the
transactional re-home — is already written). ~40-60 lines. The `consider()`-at-leaf adaptation
needs care so the joint accept measures against the root `old_score`.

**Confidence:** 7/10 it helps dense/warehouse where ≥2-blocker WAITs dominate; lower-risk than
it sounds because all the dangerous machinery already exists and is tested.

---

### IDEA 3 ★ — Blocked-agent-first repair order (focus budget on WAITing agents, not a blind shuffle), *without* worst-first starvation

**Code anchor:** the per-sweep `std::shuffle(order, …)` `epibtx_lns.cpp:259-262`; `call_epibtx`
`epibtx_lns.cpp:233-249`.

**What it does now (quoted):**
```cpp
while (!skip_loop && get_now() < end_time) {
    if (!no_shuffle) { std::shuffle(order.begin(), order.end(), rnd.generator); }
    call_epibtx();
    ...
}
```
Every sweep re-shuffles the **full** order and tries `try_build` on every agent. Agents that
are already on a good op and have no better alternative consume a full `get_used`+op-scan each
sweep for nothing; the agents that are *stuck at WAIT* (desires[r]==0, contributing 0) — the
only ones whose repair can *raise* the score — get the same 1/N share of attention.

This is distinct from the **reverted** `DESTROY_ORDER` (worst-contributor-first): that sorted
by *most-negative contribution* and re-attacked the same unimprovable far-from-goal agents
every sweep → −8% on dense (starvation). The fix here targets a *different, smaller, churning*
set: **agents currently at WAIT that have a non-WAIT op available** (`desires[r]==0 &&
!robot_desires[r].empty()`), which is exactly the set whose successful repair is guaranteed to
*increase* `cur_score` (WAIT term = 0, any accepted move term ≥ 0 under consider()).

**The change (concretely):** flag `LORR_EPIBTX_LNS_BLOCKED_FIRST` (default 0). When set, build
each sweep's visit order as: **[shuffled WAITing agents] ++ [shuffled rest]** (two partitions,
each internally shuffled to keep diversity). The WAITing partition is recomputed cheaply each
sweep (one O(N) pass over `desires`). This front-loads repair onto agents that can only help,
keeps the rest shuffled (no starvation — every agent still tried once per sweep via the
`visited` guard), and unlike worst-first never re-attacks unimprovable deep-negative agents
preferentially.

**Why it raises the objective within budget:** the score can only rise by moving a WAITing
agent or by a chain that nets positive; concentrating the *order* so WAITing agents (and the
chains they trigger) are tried first means the few strictly-improving moves available in a
sweep are found earlier and earlier sweeps capture more gain — converting the same number of
sweeps into more accepted improvements. Because both partitions are shuffled, it preserves the
diversification that plain worst-first destroyed.

**Risk / correctness + gating:** must still bump `visited_counter` and skip `skipped_init_`
agents (call_epibtx already does, `:242`). If almost no agents are WAITing (open maps), the
partition is tiny and behavior ≈ shuffle → safe + cheap. Default off → `std::shuffle` path
untouched → byte-identical. Could combine with idea 1/2.

**Port cost:** **S** (build a 2-partition order buffer in the loop, reuse `order` storage).
~20 lines.

**Confidence:** 6.5/10. It is the "right" half of the DESTROY_ORDER idea (focus on the agents
whose repair *raises* score) without the half that caused the dense regression (re-attacking
unimprovable worst-contributors). Honest caveat: the snapshot history shows ordering tweaks on
the LNS sweep are touchy on dense — needs the within-run rand-C A/B to confirm it is not noise.

---

### IDEA 4 — Per-instance op-candidate diversity: sample `robot_desires` order at the root (B1's twin, makes best-of-N pay)

**Code anchor:** `try_build(r,counter)` op-loop `epibtx_lns.cpp:117` (`for (const uint32_t
desired : robot_desires[r])`); `solve(seed)` instance setup `epibtx_lns.cpp:198-201`.

**What it does now (quoted):** every instance iterates `robot_desires[r]` in the **same**
smart_dist-ASC order and accepts the first non-worsening op. Combined with the deterministic
greedy base, the only inter-instance diversity is the shuffle seed and (if enabled) B1's
`effective_revisit_`. This is why best-of-N barely beats single (iter3): the N instances
mostly rediscover the same hill-climb.

**The change (concretely):** flag `LORR_EPIBTX_LNS_RAND_OP_TOPK=K` (default 0 = off). Per
instance (seeded by the thread's `rnd`), with small probability the root `try_build(r)` tries
r's ops in a *lightly perturbed* order — e.g. randomly permute the top-K of `robot_desires[r]`
(the K best-by-smart_dist ops), leaving the tail intact. Different instances thus prefer
different near-optimal ops for contended agents, exploring different basins; the consider()
gate keeps each instance's path non-worsening. This is the `B1.random-op-order` lever named in
the iter4 plan but **never implemented**.

**Why it raises the (portfolio) objective within budget:** best-of-N only pays if the N
explorations are *decorrelated*. Today they are nearly identical. Perturbing the op
preference for contended agents is a cheap, well-understood way to decorrelate LNS replicas
(standard in MAPF-LNS portfolios). Each instance is individually ≥ a valid hill-climb (gate
preserved); the *max* over instances rises because the spread widens. This directly targets the
"portfolio barely beats single" finding without touching the objective.

**Risk / correctness + gating:** must not break the `available_operation_depth` /
`get_operation_depth` filter (apply the permutation only among ops that pass the existing
filters, or permute indices and keep the filter check inside the loop). Permuting only the
top-K (not the whole list) bounds the quality loss per instance. Default K=0 → loop iterates
`robot_desires[r]` verbatim → byte-identical. Sample K (or the perturb probability) per
instance from `rnd` for extra spread.

**Port cost:** **S–M** (a small per-root reorder of the candidate list; care to keep the
depth/validity filters). ~25-35 lines.

**Confidence:** 6/10. Mechanism is sound and cheap; magnitude uncertain because the op pool at
depth=3 is small (tens of ops) so the top-K perturbation space is modest. Pairs naturally with
B1 (already implemented) — together they may finally make the portfolio spread measurable.

---

### IDEA 5 — Adaptive "drop the deaf agents": stop re-trying agents that haven't improved for K sweeps (reclaim budget)

**Code anchor:** `solve(seed)` loop `epibtx_lns.cpp:258-268`; `call_epibtx` `:233-249`.

**What it does now (quoted):** the loop runs `call_epibtx()` (full O(N·|ops|) sweep) every
iteration until `end_time`, re-trying *every* agent each sweep regardless of whether that agent
has produced any improvement in prior sweeps. On large instances (fulfill 5k–10k agents) a
single sweep can nearly consume the budget (`base-quality`/`lns-convergence` docs), so the
number of sweeps is small and every wasted `try_build` on a "deaf" agent (one with no
improving move given the current table) directly steals from the agents that could still gain.

**The change (concretely):** flag `LORR_EPIBTX_LNS_ADAPTIVE_SKIP=K` (default 0 = off). Track a
per-agent `no_improve_streak[r]`: increment when a `try_build(r)` does not raise `cur_score`,
reset on improvement. Once `no_improve_streak[r] >= K`, skip r in subsequent sweeps with a
growing probability (or hard-skip for the next few sweeps). This shrinks each later sweep to
the still-active frontier, so many more focused mini-sweeps fit in the budget.

**Why it raises the objective within budget:** the score is monotone, so a sweep's value is
entirely in the agents that *do* find an improving move; concentrating budget on the active
frontier (and not paying O(|ops|) per deaf agent every sweep) increases the number of
*productive* `try_build` calls per millisecond. On budget-bound maps (fulfill/rand-A 250ms)
this is the difference between 2 full sweeps and many partial ones over the agents that matter.

**Risk / correctness + gating:** an agent that is deaf now may become improvable after a
neighbor moves — so use a *soft* growing-probability skip (not permanent) and reset streaks on
any global improvement near it, or simply cap the skip duration. Must not skip an agent that is
WAITing with an available op (those are the high-value targets — exempt them, cf. idea 3).
Default K=0 → no streak tracking, full sweep → byte-identical. One `std::vector<uint16_t>`
streak buffer per instance.

**Port cost:** **S–M** (streak vector + a skip predicate in `call_epibtx`). ~30 lines.

**Confidence:** 5.5/10. Strong on huge budget-bound instances (fulfill); likely neutral on
small ones (loop already converges, nothing to reclaim). Honest risk: the soft-skip heuristic
has a tuning knob (K + decay) that needs the A/B to land; over-aggressive skipping could miss
late-unlocking moves. Named as `B3` in the iter4 plan but **never implemented**.

---

### IDEA 6 (lower priority) — Cheap "park to WAIT" escape for displaced agents in the repair

**Code anchor:** `try_build(r,counter)` op-loop `epibtx_lns.cpp:117`; root failure path
`epibtx_lns.cpp:171-186`; root cause `iter1/base-quality.md §1b`.

**What it does now (quoted):** because `init_robot_desires` omits op 0 for free agents
(`epibtx.cpp:2676`, loop starts at `desired=1`), a displaced free agent in the repair chain
**cannot pick WAIT** — its only options are moving ops, all of which may worsen its term. When
none yields a non-worsening chain, the whole root repair returns FAILED and `add_path(r)`
restores the *original* op (`epibtx_lns.cpp:183-185`). The "do no harm" option (park r at WAIT,
contribute 0, which is ≥ a negative moving op) is unavailable mid-chain.

**The change (concretely):** flag `LORR_EPIBTX_LNS_WAIT_FALLBACK=1` (default 0). In `try_build`,
after exhausting `robot_desires[r]` without acceptance, try `desires[r]=0` (WAIT) as an explicit
last candidate: `get_used(r)` for WAIT only checks vertex occupancy at r's own cell (no edges,
op[0]=W), so it is feasible unless someone reserved r's current cell; if feasible and
`consider()` holds, accept it. This gives the repair a genuine "park" move so a chain can be
unblocked by stepping r aside to WAIT instead of forcing it onto a costly op or failing.

**Why it raises the objective within budget:** it strictly enlarges the repair's move set with
the *safest possible* move (WAIT term = 0 ≥ any negative moving term). It lets chains that
currently dead-end ("the only re-home for the displaced agent worsens the score") complete by
parking the displaced agent — converting a FAILED repair (no change) into an ACCEPTED one that
frees the contended slot for a higher-value mover. Especially relevant on HM-only dense replay
where forced moving-ops are the documented score leak.

**Risk / correctness + gating:** WAIT for an agent that is *expected to move* could cascade into
a different blocking pattern — but it is only ever accepted under `consider()` (non-worsening),
so it cannot lower the global score. Must ensure WAIT's `add_path`/`remove_path` are symmetric
for op 0 (they are — op 0 reserves only the current cell across depth; cleanup mirrors it).
Must NOT enable for in-primitive/in_delay agents (their op set is already forced — but those
already have op 0 in `robot_desires`, so the explicit fallback would just duplicate; guard with
`desires already tried 0`). Default off → no extra candidate → byte-identical.

**Port cost:** **S** (one extra candidate attempt at the end of the op-loop + a "did I already
try 0" guard). ~15-20 lines.

**Confidence:** 5/10. Theoretically clean and cheap; uncertain magnitude because the base
WAIT_RETRY pass already recovers many WAIT agents post-hoc, so the marginal gain inside the LNS
repair may be small. Lowest-risk of the set (consider()-gated WAIT can never hurt the score).

---

## 3. Recommended A/B order (within-run rand-C ×3, `--env-sweep FLAG=0,X`, 10k ticks)

Per project protocol (`epibtx_snap/iter4` §0): rand-C is the stable signal (CV 0.5% within-run,
+1% distinguishable); always control+treat in ONE run via `--env-sweep`; dense (large N, low
relative noise) for measurement, not tunnels (±50% per-map). Pair the LNS knobs with
`LORR_PEPIBTX_PORTFOLIO_MODE=2` (the real best-of-N path) so portfolio diversity ideas (1,4)
actually show.

1. **Idea 1 (anneal/plateau-escape)** — most likely to convert idle plateau budget into score;
   cheap; the strongest *un-tried* lever. Sweep `tol` small (and incumbent forced on).
2. **Idea 2 (multi-blocker repair in LNS)** — reuses tested machinery; dense/warehouse focused.
3. **Idea 3 (blocked-first order)** — cheap; the "safe half" of the reverted DESTROY_ORDER.
4. **Ideas 4 + B1 (op-order + revisit diversity)** — together, to make best-of-N spread real.
5. **Idea 5 (adaptive skip)** — budget-bound large instances (validate on fulfill separately,
   `--parallel 1 --threads 16`).
6. **Idea 6 (WAIT fallback)** — lowest risk, lowest expected magnitude; bundle with 2/3.

Plus: **measure the already-implemented B1 (`LORR_EPIBTX_LNS_RAND_REVISIT`) and B2
(`LORR_EPIBTX_LNS_PRUNE_PROB`)** — they are in code, default-off, and have **never been A/B'd on
real throughput**. That is the cheapest first experiment of all (no new code).

## 4. Honest confidence notes / what I could NOT verify
- I traced `solve`, `try_build` (both overloads), `build_impl`, `build`, `update_score`,
  `get_used`, `consider`, `run_portfolio`, `init_robot_desires`, the op generator, and the
  prior-iter result docs. High confidence on the *mechanism* descriptions above.
- I did **not** run anything (project rule: builds/benches only via `run_remote.sh`). All
  "raises score" claims are search-quality arguments, not measured deltas. Every idea needs the
  rand-C within-run A/B before being called a win.
- iter3's central caveat — *one-step endpoint score correlates weakly with throughput* — means
  even a confirmed objective-*value* gain may not convert 1:1 to finished tasks. These ideas
  raise the value of the metric the LNS already optimizes (the task's literal brief); whether
  that lifts throughput is the downstream question the A/B answers. I did not re-verify the
  correlation study itself against its code.
- `best_incumbent` restore correctness (idea 1's safety net): I read the two-phase rebuild at
  `epibtx_lns.cpp:255-295` and it reconstructs `used_pos`/`used_edge` from `best_desires`;
  confidence 8/10 it is correct, but it has only ever run as a near-no-op, so a non-monotone
  mode would exercise it harder than it has been — worth a targeted check in implementation.
