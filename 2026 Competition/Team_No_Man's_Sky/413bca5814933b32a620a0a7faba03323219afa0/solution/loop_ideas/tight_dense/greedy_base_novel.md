# Tight-dense (TUNNEL/MAZE/ROOM) planner-internal levers — greedy-base + single-best-novel

> Lens C deliverable. Target: raise EPIBTX_LNS (and greedy-base EPIBTX) finished-tasks
> on the TIGHT / NON-RAND dense maps (tunnel, maze, room, simple). These are eval-scored
> (maze-A/B, room-A/B) so a real gain has submit value even though rand dominates dense-TOTAL.
> All ideas are PLANNER-INTERNAL, default-off, reversible, map-gated to {MAZE,ROOM}/{TUNNEL}
> via `get_map_type()`. Verified against the ACTUAL function bodies (not comments).

## Context verified by code (why tight maps are "bare")

`kDefaults` (config.hpp ~1866-2085): on tight maps the flagship has **none** of the
congestion machinery — all of it is RANDOM-only-gated:
- `dist_compress_random_only=true` → log1p compression OFF on maze/room/tunnel.
- `stuck_random_only=true` (λ=3) → movement-heatmap penalty OFF on maze/room/tunnel.
- `dijkstra_random_only=true` (λ=6) → congestion-Dijkstra OFF on maze/room/tunnel.
- `robot_power_exponent=3.0` IS active on {SIMPLE,RANDOM,ROOM,MAZE}.
- `wait_retry` (passes=10, push=2 escalation) IS active everywhere (solved tunnel column-deadlock +77%).

So on tight maps the planner is essentially: exact direction-aware HM + power^3 ordering +
priority-PIBT push-chain + WAIT_RETRY + a single force-rotate. Every scoring-shape technique
that helps rand HURTS tight corridors (dense_compression_and_family.md: log1p maze −29%, room
−39..−47%; whole EPIBTXn family = parity ±2% on dense). **The lever must be deadlock/corridor
structural, not scoring-shape.** That rules out almost everything in the backlog's
"dense-scoring" axis (verified low-EV in improvement_backlog.md §"maze-A/B... ИСЧЕРПАНА").

---

## IDEA 1 ★ (single-best-novel) — Force-rotate threshold + multi-agent budget per tick

**File anchors:**
- `src/planner/epibt/deadlock_force_rotate.hpp:43-48` — `compute_deadlock_force_rotate(...,
  all_wait_threshold = 5, per_agent_threshold = 100)`: the thresholds are **hardcoded
  defaults**, NOT exposed in config. Verified: `grep all_wait_threshold|per_agent_threshold`
  finds them ONLY in this signature.
- `src/planner/epibtx/epibtx_solve.cpp:288-303` — the ONLY EPIBTX call site. It passes
  `epibtx_deadlock_state()` with NO threshold args (→ defaults 5/100) and applies exactly
  **one** `decision.forced_agent` via `forced_first_action_override_[forced]`.
- `decision` is a single `forced_agent` (struct `DeadlockForceDecision`, line 36-39) — the
  function force-rotates **at most ONE agent per call**.
- Call frequency verified: EPIBTX_LNS flagship calls `EPIBTX::solve()` **exactly once per
  real tick** (planner_dispatch.cpp:895 → `solve(0xC0FFEEULL)` → epibtx_lns.cpp:302 one
  `EPIBTX::solve()`; LNS sweeps use `try_build`, not `solve()`). So `consec_wait_per_agent`
  is incremented 1×/tick and is reliable for the flagship.

**The two real defects this targets (both code-confirmed):**
1. **`per_agent_threshold=100` is far too conservative for tight maps.** An agent must
   WAIT 100 consecutive real ticks before force-rotate even considers it. In a maze/room
   where an agent is wedged facing a wall (needs a rotate to find a free F), it idles ~100
   ticks of pure throughput loss before the planner breaks the symmetry.
2. **Only ONE agent is unwedged per tick, globally.** In a maze with K simultaneously-stuck
   agents at distinct micro-deadlocks, resolution is throttled to 1/tick → O(K) ticks to
   clear, each costing throughput. Tunnel had this masked by WAIT_RETRY (which re-plans
   stuck agents), but WAIT_RETRY only finds an op among `robot_desires` that the reservation
   table allows — it CANNOT inject a rotate that breaks a 2-agent rotational symmetry where
   both agents' best ops keep colliding. Force-rotate is the only mechanism that does that,
   and it's rate-limited to 1.

**EXACT change (sketch):**

1. Add config fields (config.hpp `EpibtxConfig`, near `stuck_push_thr`):
```cpp
// Force-rotate (deadlock_force_rotate) tuning for tight maps. The library
// defaults (all_wait_thr=5, per_agent_thr=100) are conservative; on
// maze/room/tunnel a wedged agent idles ~100 ticks before symmetry-break, and
// only ONE agent is unwedged per tick. Map-gate via *_tight_only.
//   force_rotate_per_agent_thr: 0 → use library default (100). >0 → override.
//   force_rotate_max_per_tick:  how many distinct stuck agents to force-rotate
//     per solve() (default 1 = library behavior). >1 unwedges several micro-
//     deadlocks at once.
//   force_rotate_tight_only: apply overrides ONLY on {MAZE,ROOM,TUNNEL}.
uint32_t force_rotate_per_agent_thr;     // default 0 (off → lib 100)
uint32_t force_rotate_max_per_tick;      // default 1
bool     force_rotate_tight_only;        // default true
```
config.cpp kDefaults: `.force_rotate_per_agent_thr = 0u, .force_rotate_max_per_tick = 1u,
.force_rotate_tight_only = true`. Parse `LORR_EPIBTX_FORCE_ROTATE_PER_AGENT_THR`,
`_MAX_PER_TICK`, `_TIGHT_ONLY`.

2. Add a vector-returning variant in deadlock_force_rotate.hpp that takes
   `per_agent_threshold` + `max_forced` and returns up to `max_forced` decisions (loop the
   existing per-agent scan, picking the top-`max_forced` by `consec_wait`, applying the same
   `agent_forceable` + smart-CW/CCW-direction logic per agent; the existing single-agent body
   is the `max_forced==1` special case). Reset `consec_wait_per_agent[forced]=0` for each.
   Keep the existing single-decision function as a thin wrapper for MSEPIBTX callers (no
   behavior change there).

3. epibtx_solve.cpp:288-303 — gate the override:
```cpp
const auto &cfg = get_config().planner.epibtx;
const MapType mt = get_map_type();
const bool tight = (mt == MapType::MAZE || mt == MapType::ROOM); // TUNNEL: see note
const bool apply = !cfg.force_rotate_tight_only || tight;
const int64_t pa_thr = (apply && cfg.force_rotate_per_agent_thr > 0)
        ? static_cast<int64_t>(cfg.force_rotate_per_agent_thr) : 100;
const uint32_t max_forced = apply ? std::max(1u, cfg.force_rotate_max_per_tick) : 1u;
const auto decisions = compute_deadlock_force_rotate_multi(
        robots, first_actions, epibtx_deadlock_state(), 5, pa_thr, max_forced);
for (const auto &d : decisions) {
    if (d.forced_agent != static_cast<uint32_t>(-1)) {
        forced_first_action_override_[d.forced_agent] =
                static_cast<int8_t>(d.chosen_action);
    }
}
```

**Why it helps which map:** MAZE/ROOM (and the densest tunnel). Tight corridors create
rotational/facing micro-deadlocks that WAIT_RETRY's reservation-feasible re-plan cannot
escape (no op in `robot_desires` clears the symmetry without one agent first rotating to a
new heading). Lowering the per-agent threshold (e.g. 20-30) breaks them sooner; raising
max_per_tick (e.g. 2-4) clears several at once. force-rotate uses the side-channel override
that does NOT touch the reservation table (epibtx_solve.cpp:286 comment, verified) → it's the
ONE safe way to inject a symmetry-breaking move. Note Agent-3 (improvement_backlog §2) flagged
override is not collision-validated → cap max_per_tick low and rely on the smart CW/CCW + valid-F
check already in the function (lines 126-143).

**Predicted magnitude:** maze-A/B / room-A/B +2-6% (these are the maps where a handful of
wedged agents stall throughput; eval-scored). tunnel densest +3-10% on top of WAIT_RETRY.
Neutral elsewhere (gated tight-only). Confidence the *mechanism is real and untested*: high;
confidence the *sign is positive*: medium (threshold too low → premature rotates churn agents
off-backbone, so sweep {20,30,50}; max_per_tick → over-disruption, sweep {1,2,4}).

**RISK + edge cases:**
- Over-aggressive (thr too low / max too high) → agents rotate away from their backbone op
  every few ticks → throughput drop. Mitigate: sweep, keep tight-only gate.
- Two force-rotated agents could be forced into the SAME freed cell (override not validated).
  The smart-direction picks the lower-HM rotation per agent independently; ActionModel
  downgrades any resulting F-conflict to W (Simulator final resolve, verified
  improvement_backlog §0) → no crash, just a wasted tick. Cap max_per_tick to bound this.
- TUNNEL: `MapType` for the tunnel.domain test — verify `get_map_type()` returns TUNNEL (or
  whether tunnel.domain maps to SIMPLE/another type) before adding TUNNEL to the gate; if
  unsure, gate {MAZE,ROOM} first (clean) and add TUNNEL after confirming the enum.
- Plain-EPIBTX quirk (NOT this idea's fault, but flag it): EPIBTX calls `solve()` up to
  `solve_passes=4`×/tick (planner_dispatch.cpp:911-912), each calling
  `compute_deadlock_force_rotate` → `consec_wait_per_agent` over-increments ~4× for the
  greedy path. The flagship LNS path is clean (1×/tick). A stamp-gate (like the congestion
  block at epibtx_solve.cpp:314-315) on the force-rotate block would fix the greedy
  over-count, but is orthogonal — note it, don't bundle.

**Flag:** `LORR_EPIBTX_FORCE_ROTATE_PER_AGENT_THR` / `_MAX_PER_TICK` / `_TIGHT_ONLY`
(default 0/1/true → byte-identical flagship).

---

## IDEA 2 ★ (GREEDY-BASE) — Best-of-K free-leaf accept in build_impl (score-maximizing, not first-fit)

**File anchors:**
- `src/planner/epibtx/epibtx_build.cpp:184-206` — `build_impl` iterates
  `build_candidates(r)` (= `robot_desires[r]`, sorted best-first by smart_dist,
  epibtx.cpp:1354-1357). On the **first** op whose `get_used(r)==-1` it does `add_path(r)` and
  **immediately `return RetType::ACCEPTED`** (line 206). It never compares the resulting
  `cur_score` of alternative free ops.
- `update_score` (epibtx_score.cpp:663-665): `cur_score += sign·(smart_dist(r,0) −
  smart_dist(r,desired))·robot_power[r]`. So the score delta of accepting op `d` is
  `Δ(d) = (smart_dist(r,0) − smart_dist(r,d))·robot_power[r]` — a pure function of `d`,
  cheap to evaluate (smart_dist is the precomputed `smart_dist_dp` table, O(1) lookup).
- The candidate list is sorted by `get_smart_dist` ASC (epibtx.cpp:1355 `stable_sort` after
  reverse), but smart_dist is `dist·ops_size − desired` (+ optional gait/op-shape terms,
  epibtx_score.cpp:614-617) — so first-fit picks the lowest raw smart_dist among **free**
  ops, which is usually but NOT always the highest `Δ` once `robot_power` and the op-index
  tie-break (`−desired`) interact. More importantly, on tight maps the first free op is often
  a rotate/WAIT-ish op (the forward is blocked) whose `Δ` is small/zero, while a slightly
  worse-indexed free op might be a genuine side-step with positive `Δ` that keeps the agent
  productive.

**The defect:** first-fit accept is greedy on op-INDEX-order, not on score-contribution. On
open rand this barely matters (lots of room, first free op ≈ best). On tight maps, where most
forward ops are blocked and the agent must pick among a few awkward free ops (rotate-then-F,
side-step), choosing the free op with the **best resulting score** (most progress·power, i.e.
prefer a productive side-step over an idle rotate-in-place) is a different, structural choice.

**EXACT change (sketch):** in build_impl, when `LORR_EPIBTX_BEST_K_ACCEPT>0`, instead of
returning on the first free-leaf accept, scan the first K candidate ops, and among those that
are free (`get_used==-1`), pick the one maximizing `Δ(d)` (free-leaf only — push/chain ops
keep first-fit, since their score depends on the whole sub-chain and re-ordering them risks
the multi/journal invariants). Pseudocode replacing the free-accept branch:
```cpp
// Pre-scan first K candidates for the best-scoring FREE op (no push).
if (best_k_accept > 0) {
    int64_t best_delta = INT64_MIN; uint32_t best_op = UINT32_MAX;
    uint32_t scanned = 0;
    for (const uint32_t cand : build_candidates(r)) {
        if (scanned++ >= best_k_accept) break;
        desires[r] = cand;
        if (get_used(r) == static_cast<uint32_t>(-1)) {
            const int64_t delta =
                get_smart_dist(r, 0) - get_smart_dist(r, cand); // ×power monotone
            if (delta > best_delta) { best_delta = delta; best_op = cand; }
        }
    }
    desires[r] = old_desired;
    if (best_op != UINT32_MAX) {
        journal_desires(r); desires[r] = best_op;
        wbuf_push(best_op, 0, static_cast<uint32_t>(-1));
        add_path(r);
        if (score_gate_active && cur_score + 1e-6 < old_score) {
            remove_path(r); journal_desires(r); desires[r] = old_desired;
            // fall through to normal loop (push-chain) below
        } else {
            return RetType::ACCEPTED;
        }
    }
    // no free op in first K → fall through to existing loop (push-chain etc.)
}
```
Keep the existing loop intact below for the push/multi path and for K=0 (byte-identical
flagship). `robot_power[r]` is constant within a build, so comparing raw `Δ` (without ×power)
preserves the argmax — cheaper and avoids the multiply. `get_used` is the only added cost
(already the hot-path call; K small, e.g. 3-6).

**Why it helps which map:** MAZE/ROOM/TUNNEL. Where forwards are mostly blocked, first-fit
tends to take the lowest-index free op (often a rotate or near-idle), whereas best-of-K
prefers the free op that actually reduces HM-distance (a real side-step). This is the
greedy-level analogue of "prefer productive moves in a jam" — but unlike sacrificial-flatten
(which lowers near-goal blockers' weight and hurts tight maps) it does NOT touch robot_power
or the order; it only refines WHICH free op a given agent commits to.

**Predicted magnitude:** maze/room +1-4% on the GREEDY base (EPIBTX), smaller on LNS (LNS
already re-optimizes via sweeps, so the first-pass op matters less — but the LNS seed is the
EPIBTX::solve() pass, so a better seed can still help convergence). simple +1-3% (Agent-1
backlog estimated "best-of-K ... +2-5%" — note Agent-1 meant best-of-K by *resulting score*,
which is exactly this; it was never implemented, verified no `best_of`/`best_k` knob exists).
Confidence mechanism-untested: high. Confidence sign positive: medium (first-fit-by-smart_dist
is already a decent heuristic; the win is concentrated in tight maps where free-op choice is
constrained — sweep K {3,4,6} and gate tight-only if it hurts rand).

**RISK + edge cases:**
- Interaction with `score_gate` (epibtx_build.cpp:200-205): handle the gate inside the
  best-of-K branch (shown above) — if best_op fails the gate, fall through to the normal loop,
  don't double-accept (would hit ASSERT 315 double add_path).
- `wbuf` diagnostics (w_reasons): only push the chosen op's wbuf entry, skip the scanned-but-
  not-chosen ones (they're not "attempts" in the chain sense). Minor; default-off diag.
- Determinism: argmax with strict `>` keeps the FIRST (lowest-index) op on ties → deterministic
  and biased toward best-first order, preserving reproducibility.
- Must gate tight-only if rand regresses (open maps: first-fit already optimal, best-of-K is a
  no-op-ish but costs K×get_used → tiny perf). Flag `LORR_EPIBTX_BEST_K_ACCEPT_TIGHT_ONLY`.

**Flag:** `LORR_EPIBTX_BEST_K_ACCEPT=<K>` (0 = off → byte-identical), `_TIGHT_ONLY=0|1`.

---

## IDEA 3 (corridor-aware) — Mutual-push side-step detection in build_impl

**File anchors:**
- `src/planner/epibtx/epibtx_build.cpp:340-360` — the push-chain skip conditions. When op `d`
  is blocked by a single `to_r`, the agent skips if `curr_visited[to_r]==visited_counter` (to_r
  already in this chain), or revisit-exhausted, or `priority<=inheritance`. The
  `in_curr_chain` skip is the documented "root cause" of tunnel/maze mutual deadlock
  (stuck_resolution.md root-cause #1/#2): r wants to push to_r, but to_r is already trying to
  push r → both skip → both WAIT.
- WAIT_RETRY (epibtx_solve.cpp:173-228) partially addresses this by re-running with
  `g_force_top_inheritance` (inheritance=0) so a stuck agent can push a closer-to-goal
  neighbor. But it still cannot resolve a TRUE mutual-push symmetry where both agents' only
  productive ops collide head-on: neither can side-step because the side cell isn't in their
  best-first op order at a feasible reservation slot.
- This is the explicit untested item in stuck_resolution.md §"осталось": "MUTUAL_SIDE_STEP
  detection — два агента взаимно пытаются push'нуть друг друга; force одного сделать
  side-step" and Agent-3 #3 (improvement_backlog) "MUTUAL_SIDE_STEP detection tunnel +3-8%".

**EXACT change (sketch):** detect, during build_impl, when r's push to to_r is rejected
because `curr_visited[to_r]==visited_counter` (i.e. to_r is the very agent that pushed r into
this build — a 2-cycle). When `LORR_EPIBTX_MUTUAL_SIDE_STEP>0` and tight map, record the pair;
after the main solve loop (post-pass, like WAIT_RETRY), for each detected mutual pair pick the
agent with HIGHER priority value (further from goal) and force a side-step: try its ops that
move to a free perpendicular cell (any op whose `get_used==-1` and whose endpoint cell differs
from the head-on cell), committing the first feasible one. This is cheap: reuse `robot_desires`
+ `get_used`; no new search. Mark via `forced_first_action_override_` OR a normal add_path in
the post-pass (prefer add_path so the reservation table stays consistent — the side-stepping
agent's path must be reserved so its partner can then advance).

Detection hook (minimal, in the single-blocker skip branch, build_impl ~line 340):
```cpp
if (mutual_side_step && curr_visited[to_r] == visited_counter &&
    to_r == chain_root_pusher_) {   // to_r is who pushed us → 2-cycle
    mutual_pairs_.push_back({std::min(r,to_r), std::max(r,to_r)});
}
```
where `chain_root_pusher_` is the agent at depth-0 of the current chain (track it in `build()`
alongside `inheritance_priority`). Post-pass resolves `mutual_pairs_` once per solve.

**Why it helps which map:** TUNNEL/MAZE/ROOM. The narrow-corridor head-on standoff is THE
canonical tight-map deadlock; WAIT_RETRY mitigates queue-deadlock but not symmetric head-on.
Forcing the further-from-goal agent to yield into a side pocket lets the closer agent (who
will finish sooner → generate a new task) through — the throughput-correct choice.

**Predicted magnitude:** tunnel densest +3-8% (Agent-3 estimate; on top of WAIT_RETRY, so the
remaining standoffs WAIT_RETRY can't crack). maze/room +1-3% (fewer long corridors than
tunnel, but room doorways create the same head-on). Confidence mechanism-untested: high
(explicitly listed untried). Confidence sign positive: medium-low — this is the most complex
of the three (chain-root tracking + post-pass resolution + reservation consistency), and the
"pick a free perpendicular cell" step may find none in the tightest corridors (then it's a
no-op, falls back to WAIT_RETRY behavior). Highest implementation risk of the three.

**RISK + edge cases:**
- Reservation consistency: if the side-stepping agent's new path is added in the post-pass,
  its partner's already-committed desires may now conflict — must re-run the partner's build()
  after the side-step (like WAIT_RETRY's multi-pass). Bound to the detected pairs to keep it
  cheap.
- False positives: r and to_r in the same chain but NOT a true 2-cycle (to_r pushed by a third
  agent) → the `to_r == chain_root_pusher_` guard restricts to genuine 2-cycles; verify
  chain_root_pusher_ tracking against the recursion (build_impl is recursive — root is set
  once in build(), epibtx_build.cpp:649).
- If no free perpendicular cell exists (fully-packed corridor, e.g. tunnel-28 = 0 finished
  even with WAIT_RETRY) → no-op, correct fallback.
- Must gate tight-only (open rand: head-on is rare, the post-pass cost is wasted).

**Flag:** `LORR_EPIBTX_MUTUAL_SIDE_STEP=<N>` (0 = off → byte-identical), `_TIGHT_ONLY=0|1`.

---

## Dropped / already-present / dead (honesty)

- **"Add congestion/heatmap/Dijkstra to tight maps"** — DROP. Every congestion port is
  RANDOM-only-gated precisely because it regresses maze/room −29..−47% (dense_compression doc,
  config.cpp comments). Re-enabling on tight maps = known negative.
- **"sacrificial-flatten / uniform_power / power_floor / stuck_flatten on tight maps"** — DEAD
  (prompt + config: full-uniform hurts maze/room −14..−16%; these exist as
  `obj_uniform_power*`, `obj_power_floor`, `obj_stuck_flatten_thr`).
- **"multi-blocker push (-2 resolve)"** — already implemented (`LORR_EPIBTX_MULTI_CONFLICT`,
  multi_conflict_resolver.md) and CONFIRMED net-negative in all current modes (SYNC tunnel
  −1.4%, SYNC dense −3.4%, STEP tunnel −6.9%). Do not re-propose.
- **"WAIT_RETRY tuning / STUCK_PUSH / STUCK_TIEBREAK / N-phase / prepass / chain_depth_limit"**
  — all already exist as knobs (config.hpp); tunnel-tuned defaults already shipped. Re-tuning
  is incremental, not novel.
- **"gait_tiebreak / idle_tail / f_streak / early_hit / block_penalty"** — all exist
  (default-off scoring knobs). Scoring-shape axis; tight maps reject scoring-shape (parity).
- **"depth-decay inheritance reset"** (backlog 1.6) — plausible but Agent-flagged
  medium-high risk (aggressive decay → push chaos / planner_errors on large maps); it's a
  variant of the inheritance mechanism WAIT_RETRY's push=2 already exercises (inheritance=0).
  Lower-EV than Idea 1/3 which attack the un-addressed symmetry-break path directly. Not
  written up but noted.

---

## Terse summary (one line per surviving idea)

- IDEA 1 — Force-rotate threshold + multi-agent/tick — deadlock_force_rotate.hpp:43-48 +
  epibtx_solve.cpp:288-303 — MAZE/ROOM/TUNNEL — +2-6% maze/room, +3-10% tunnel densest
  (lower per-agent thr 100→~25, unwedge >1 agent/tick) — confidence 7/10 (mechanism
  certainly untested+real; sign needs sweep).
- IDEA 2 — Best-of-K free-leaf accept (score-max, not first-fit) — epibtx_build.cpp:184-206 +
  epibtx_score.cpp:663-665 — MAZE/ROOM/TUNNEL (greedy-base lever) — +1-4% greedy maze/room,
  +1-3% simple — confidence 6/10 (clean greedy-base lever; win concentrated where free-op
  choice is constrained).
- IDEA 3 — Mutual-push side-step detection — epibtx_build.cpp:340-360 + post-pass —
  TUNNEL/MAZE/ROOM — +3-8% tunnel densest, +1-3% maze/room — confidence 5/10 (explicitly
  untried; highest impl complexity + may no-op in fully-packed corridors).
