# Tight-map (tunnel / maze / room) congestion & deadlock levers — EPIBTX_LNS

Date: 2026-06-29. Lens A (corridor congestion / deadlock), planner-internal only.
All ideas default-off + reversible + map-gated. Every mechanism below was traced
against the **actual function body** (not comments). Baseline flagship = EPIBTX_LNS,
depth 3, SYNC_STEP on small maps, `f_edge_mask=51`, `wait_retry` ON (passes=10,
push=2), `multi_conflict=false`.

Acceptance threshold for "real win": delta must exceed dense within-run noise
(~1.5%) AND tight maps are eval-scored (maze-A/B, room-A/B) so a robust gain there
has submit value even though it barely moves dense-TOTAL (rand dominates volume).

---

## CONTEXT verified from code (so the ideas below are grounded)

1. **`f_edge_mask` axis is EXHAUSTED for tight maps — DROPPED, not proposed.**
   - `config.hpp:865-873`: default 51 = `0b110011` = move(0)+swap(1)+perp-EXIT-B(4,5),
     DROPS perp-ENTRY-A(2,3). Baked into `Graph::forward_edges` at build.
   - `readme/planners/results.md:256-340`: tight maps already at the sweet spot.
     Dropping perp-exit-B deeper (`from=2 mask=3`) gives **tunnel −59%, room −2÷10%,
     maze noisy** → tight maps NEED the perp reservation they currently have (it is
     clip-protection). Adding perp-entry-A back (mask 63) → **−4.8% small maps**.
     `swap`(bit 1) is critical everywhere (m1 → −95% head-on). So there is no free
     mask gain hiding for tight maps: they want MORE reservation than open rand, and
     they already keep exactly one perp pair. **No idea here.**

2. **Deadlock force-rotate IS wired into the flagship but with HARDCODED thresholds.**
   - `epibtx_solve.cpp:288-303`: after the whole solve (incl. WAIT_RETRY), the flagship
     calls `compute_deadlock_force_rotate(robots, first_actions, epibtx_deadlock_state())`
     with **default** `all_wait_threshold=5, per_agent_threshold=100`
     (`deadlock_force_rotate.hpp:43-48`). These are NOT exposed in config (verified:
     `grep LORR_EPIBTX … force|rotate|deadlock|all_wait|per_agent` in config.cpp is
     EMPTY). 100 consecutive WAIT ticks before an agent is nudged is very conservative.
   - `epibtx_deadlock_state()` (`epibtx_internal.hpp:446-449`) is a **process-wide
     static singleton** → `consec_wait_per_agent` accumulates correctly across ticks
     for SYNC (fresh solver each tick) AND persistent reuse. Robot index r is stable
     across ticks in lifelong (same agent id), so per-agent counters are coherent.
   - The override goes through a **separate channel** `forced_first_action_override_`
     (`epibtx_solve.cpp:289,300`; consumed in `get_actions()` epibtx.cpp:1630-1642 and
     `get_action_horizon()` 1644-1651). It does NOT touch used_pos/used_edge or desires,
     so it cannot corrupt the reservation tables / LNS state. It is **post-step**.
   - **Safety of ROTATE specifically**: a forced ROTATE keeps the agent on its own
     cell (no vertex move, no edge use) → it can NEVER cause a vertex/edge collision.
     That is exactly why the helper only ever forces ROTATE/COUNTER_ROTATE
     (`deadlock_force_rotate.hpp:151-156`), never FORWARD. The backlog's "override не
     валидируется → коллизия возможна" caveat (`improvement_backlog.md:176-178`) is
     overcautious for ROTATE; it would only bite for a forced FORWARD (which we avoid).
   - `agent_forceable` (`deadlock_force_rotate.hpp:82-92`) already requires: not
     disabled, not in primitive, not in delay, has a target, and target reachable
     (`get_hm().get(node,tgt)!=0`). Plus it requires a post-rotation orientation with a
     valid F-neighbor (`:126-143`) — so the rotated agent always faces somewhere it can
     subsequently step. The nudge is conservative-by-construction.
   - **Why this is a real lever and not moot**: WAIT_RETRY (`epibtx_solve.cpp:168-228`)
     resolves *solvable* stuck (it re-runs build with fresh visited + push escalation),
     and when it sets desires!=0 the agent's WAIT-streak resets next tick → force-rotate
     never fires on those. Force-rotate only matters for **genuine geometric deadlock
     that WAIT_RETRY cannot break** (a near-goal agent frozen in a 1-wide corridor with
     nowhere the *planner* will route it, because rotating it backward looks score-bad).
     On such cells WAITs pile up and `consec_wait` climbs — but with threshold 100 the
     escape is delayed ~100 ticks each time. Lowering the threshold on tight maps is the
     direct lever. This is the `tunnel.domain` failure mode documented in
     `stuck_resolution.md:18-46` (a0 stuck=217 ticks with a free cell below it).

3. **No coordinated/multi-agent escape exists.** `compute_deadlock_force_rotate`
   forces **exactly one** agent per tick (`deadlock_force_rotate.hpp:95-114`, single
   `forced`). MUTUAL_SIDE_STEP / coordinated column-flush / convoy have **no
   implementation** (verified: grep `mutual_side|side_step|coordinated.*move|
   column.?flush|convoy` in src/planner is EMPTY). They are predictions only in
   `improvement_backlog.md:173-176` (Agent-3 #2/#3), never tested.

---

## IDEA 1 — Map-gated deadlock force-rotate threshold (tunnel/maze/room) ★ TOP

**File anchor:** `src/planner/epibtx/epibtx_solve.cpp:297-298` (the call site) +
`src/utils/config.hpp` epibtx struct + `src/utils/config.cpp` env-parse + struct default.

**Mechanism (traced):** the flagship currently calls
```cpp
const auto decision = compute_deadlock_force_rotate(
        robots, first_actions, epibtx_deadlock_state());   // defaults 5 / 100
```
`compute_deadlock_force_rotate`'s 4th/5th params `all_wait_threshold=5`,
`per_agent_threshold=100` (`deadlock_force_rotate.hpp:47-48`) gate when the single
most-stuck forceable agent is nudged ROTATE-toward-better-HM. 100 is enormous for
a 5×8 tunnel or a tight maze.

**EXACT change (sketch):** add two knobs, pass them in, map-gate the *value* (one
flagship, effect map-gated — not a dispatch):
```cpp
// config.hpp (epibtx struct, near wait_retry_*):
uint32_t deadlock_force_per_agent_thr;   // default 100u  (== current hardcoded)
uint32_t deadlock_force_all_wait_thr;    // default 5u    (== current hardcoded)
bool     deadlock_force_tight_only;      // default false

// config.cpp env-parse:
cfg.planner.epibtx.deadlock_force_per_agent_thr =
    parse_positive_uint_env("LORR_EPIBTX_DEADLOCK_FORCE_PER_AGENT_THR",
                            cfg.planner.epibtx.deadlock_force_per_agent_thr);
cfg.planner.epibtx.deadlock_force_all_wait_thr =
    parse_positive_uint_env("LORR_EPIBTX_DEADLOCK_FORCE_ALL_WAIT_THR",
                            cfg.planner.epibtx.deadlock_force_all_wait_thr);
cfg.planner.epibtx.deadlock_force_tight_only =
    parse_bool_env("LORR_EPIBTX_DEADLOCK_FORCE_TIGHT_ONLY",
                   cfg.planner.epibtx.deadlock_force_tight_only);

// epibtx_solve.cpp at the call site:
uint32_t per_agent_thr = cfg_epibtx.deadlock_force_per_agent_thr;
uint32_t all_wait_thr  = cfg_epibtx.deadlock_force_all_wait_thr;
if (cfg_epibtx.deadlock_force_tight_only) {
    const MapType mt = get_map_type();
    const bool tight = (mt == MapType::MAZE || mt == MapType::ROOM ||
                        get_test_type() == TestType::TUNNEL);  // tunnel shares MapType::SIMPLE
    if (!tight) {                       // outside tight maps keep the conservative defaults
        per_agent_thr = 100u; all_wait_thr = 5u;
    }
}
const auto decision = compute_deadlock_force_rotate(
        robots, first_actions, epibtx_deadlock_state(),
        static_cast<int64_t>(all_wait_thr), static_cast<int64_t>(per_agent_thr));
```
Default (`deadlock_force_tight_only=false`, thresholds 5/100) → **byte-identical
flagship** (same numeric args the call passes today). To test: set
`LORR_EPIBTX_DEADLOCK_FORCE_TIGHT_ONLY=1 LORR_EPIBTX_DEADLOCK_FORCE_PER_AGENT_THR=20`
(sweep 12/20/30/50).

**Target maps + why:** TUNNEL / MAZE / ROOM. These are the maps where a near-goal
agent in a 1-wide corridor genuinely deadlocks (no planner-acceptable yield), WAITs
pile up, and the only escape is a physical rotation that the score function won't
pick on its own. Lowering the per-agent threshold makes the escape fire ~5× sooner
(20 vs 100 ticks of dead time per deadlock event). Open RANDOM is excluded because
it rarely hard-deadlocks (open cells; WAIT_RETRY/objective already free it) and a
trigger-happy rotation could waste a tick.

**Predicted magnitude:** tunnel +3–8% (the `stuck_resolution.md` failure mode is
exactly stuck agents above threshold; faster escape compounds over 10k ticks),
maze/room +1–4% (eval-scored — submit value). Confidence the *mechanism is real*: 8.
Confidence the *win materializes net* (WAIT_RETRY may already mask most of it): 5–6.

**Risk / edge cases:**
- If WAIT_RETRY already resolves nearly all stuck before consec_wait reaches even 20,
  effect ≈ 0 (the honest downside; that's why confidence-net is mid). Quick falsifier:
  run with `LORR_EPIBTX_DIAG_STATS=1` and watch `agents_with_wait_final` on tunnel —
  if it's ~0, this lever is moot and should be dropped.
- Too-low threshold (e.g. 3) can rotate an agent that was *correctly* waiting one tick
  for a neighbor to pass → churn. Sweep upward from 12, not below.
- `last_forced_agent` round-robin (`:106-114`) only matters for the all-wait branch;
  the per-agent branch picks global max-stuck, so lowering per_agent_thr can fire on a
  *different* agent each tick → good (spreads nudges), no starvation.
- Determinism: state is a process-wide singleton; under `--parallel` each scenario is a
  separate process, so no cross-scenario contamination.

**Flag:** `LORR_EPIBTX_DEADLOCK_FORCE_PER_AGENT_THR` / `_ALL_WAIT_THR` /
`_TIGHT_ONLY` (default 100 / 5 / false → byte-identical).

---

## IDEA 2 — Coordinated corridor evacuation: force-rotate a VECTOR of stuck agents (tight only)

**File anchor:** new gated branch in `src/planner/epibtx/epibtx_solve.cpp:288-303`
(the post-solve force block) — does NOT modify the shared
`deadlock_force_rotate.hpp` helper (that helper is used by EPIBTX_TICK/MSEPIBTX too;
keep it intact). Reuses `epibtx_deadlock_state().consec_wait_per_agent` +
`get_hm()` + `get_graph()`.

**Mechanism (traced):** today the post-solve block forces **one** agent
(`epibtx_solve.cpp:299-302`, single `decision.forced_agent`). In a tunnel/maze, a
deadlock is a *line* of agents nose-to-tail; nudging one per tick is slow (it takes
N ticks to perturb an N-agent jam, and the singleton may keep re-picking the same
global-max). Idea: when many agents are simultaneously WAIT-stuck above a threshold,
force ROTATE on **all of them that are `agent_forceable`** in one tick. Because each
forced action is a pure ROTATE (no cell move, no edge), forcing many at once is still
collision-free — rotations never conflict with each other (each agent stays on its
own distinct cell). This is the safe subset of `improvement_backlog.md:174` (Agent-3
#2 column-flush) — we only do the ROTATE part, never a forced FORWARD (which would be
unsafe).

**EXACT change (sketch):** behind a flag, replace the single-agent override with a
multi-agent one for tight maps:
```cpp
// after the existing single-agent decision block, gated:
if (cfg_epibtx.deadlock_evac_thr > 0u) {
    const MapType mt = get_map_type();
    const bool tight = (mt == MapType::MAZE || mt == MapType::ROOM ||
                        get_test_type() == TestType::TUNNEL);
    if (tight) {
        const auto &stuck = epibtx_deadlock_state().consec_wait_per_agent;
        if (stuck.size() == robots.size()) {
            for (uint32_t r = 0; r < robots.size(); r++) {
                if (stuck[r] < static_cast<int64_t>(cfg_epibtx.deadlock_evac_thr)) continue;
                // mirror agent_forceable + smart-direction (CW vs CCW by HM, require
                // post-rotation valid-F) inline from deadlock_force_rotate.hpp:82-156,
                // pick action, write forced_first_action_override_[r] = action.
                // (only overwrite if currently -1, so the singleton's pick stands.)
            }
        }
    }
}
```
`deadlock_evac_thr=0` (default) → block skipped → byte-identical. Note the rotated
agents still WAIT-streak-reset next tick via the same `first_actions` accounting (next
tick their op[0] will be R, executed → consec_wait resets), so no runaway.

**Target maps + why:** TUNNEL primarily (line jams), MAZE/ROOM secondarily. A
simultaneous rotation of a whole stuck column breaks the symmetric standoff in ONE
tick instead of N — exactly the `stuck_resolution.md` tunnel pathology where a column
of 8 agents all WAIT. Open RANDOM excluded (no column structure; mass rotation = pure
waste).

**Predicted magnitude:** tunnel +2–6% on top of Idea 1 (faster jam-break), maze/room
+0–3%. Confidence mechanism-correct (collision-free rotations): 8. Confidence net-win:
5 — overlaps with Idea 1 (both attack the same stuck pool); if Idea 1 already empties
the WAIT pool, this adds little. **Test Idea 1 FIRST; only pursue Idea 2 if Idea 1
helps but leaves residual tunnel stuck.**

**Risk / edge cases:**
- Mass rotation when the jam is about to clear on its own = a wasted tick for many
  agents (small regress). Mitigate with a higher threshold than Idea 1 (e.g. evac_thr
  = 1.5× per_agent_thr) so it only fires on entrenched jams.
- Must NOT overwrite the singleton's pick blindly — guard `== -1` first (the singleton
  already chose the global-max; this fills in the rest).
- Re-implementing the smart-direction inline duplicates ~30 lines from the helper. To
  avoid drift, prefer refactoring the helper to optionally return a *vector* of
  decisions (clean), but that helper is shared by 4 planners — keep the inline version
  behind the flag to avoid touching their behavior, or add a NEW
  `compute_deadlock_force_rotate_multi(...)` next to it (additive, no behavior change
  to existing callers). The latter is cleaner.
- Keep it tight-gated: forcing rotations on open maps is documented-bad intuition
  (rotation wastes the agent's turn when it had a real move).

**Flag:** `LORR_EPIBTX_DEADLOCK_EVAC_THR` (default 0 → off).

---

## IDEA 3 — `obj_arrive_bonus` gated ON for tight maps (endgame throughput) 

**File anchor:** `src/planner/epibtx/epibtx_score.cpp:726-735` (the `obj_arrive_bonus`
block in `update_score`) + config (the knob already exists: `config.hpp:935`,
`config.cpp` parse). The ONLY new code is a map-gate; the bonus itself is implemented.

**Mechanism (traced — this is an EXISTING knob, default 0):** `update_score`
(`epibtx_score.cpp:663-736`) adds, per accepted op, `sign·diff·robot_power[r]` where
`diff = smart_dist(0) − smart_dist(desired)` (pure distance reduction). The throughput
metric is *task completions*, but under pure distance-reduction an agent that ends its
op 1 cell from goal scores almost identically to one that *reaches* goal — yet only the
arriver generates a new task. `obj_arrive_bonus` (`:726-735`) adds an explicit bonus
when an op's endpoint actually reaches the goal (`get_hm().get(arrive_path.back(),
target)==0`, with `not_at_goal_now` guard so parking on an already-reached goal isn't
rewarded). It is **gate-safe** (WAIT scores 0; can't be gamed by dropping moves) and
**telescopes byte-exact on rollback** (pure function of (r,desired)) — verified from
the comment AND the body (target/HM/positions are static across build+LNS).

**Why tight maps specifically:** in a 1-wide corridor / maze, the *last cell* before a
goal is the most contended resource, and the agent occupying it is the one whose
arrival unblocks the whole queue behind it. Pure distance-reduction under-prioritizes
"take the final step into the goal" vs "make a near-goal agent yield" — the same
near-goal-blocker dynamic that defines tight-map congestion. An explicit arrival bonus
biases the LNS toward *finishing* near-goal agents, which both scores a completion AND
frees the chokepoint. This is a DIFFERENT mechanism than sacrificial-flatten (which
lowers the blocker's weight); here we raise the *value of arriving*, which is exactly
what tight corridors reward (get the front agent out) and is NOT the counterproductive
"make near-goal agent yield" that full-uniform does on maze/room.

**EXACT change (sketch):** the bonus already fires whenever `obj_arrive_bonus > 0`. The
only addition is an optional tight-map gate so we can ship it for tight maps without a
global default change (mirrors `obj_path_progress_random_only`):
```cpp
// config.hpp: bool obj_arrive_tight_only;  // default false
// epibtx_score.cpp:726, change condition:
const bool arrive_gate = !cfg_epibtx.obj_arrive_tight_only ||
        get_map_type() == MapType::MAZE || get_map_type() == MapType::ROOM ||
        get_test_type() == TestType::TUNNEL;
if (obj_arrive_bonus > 0.0 && robot_power[r] > 0.0 && arrive_gate) { ... }
```
Default (`obj_arrive_bonus=0`) → block never runs → byte-identical. To test:
`LORR_EPIBTX_OBJ_ARRIVE_BONUS=0.5 LORR_EPIBTX_OBJ_ARRIVE_TIGHT_ONLY=1`
(sweep 0.25/0.5/1.0/2.0). NB: `arrive_scale = ops·32` (`:732`) makes λ≈O(1)
comparable to one HM-cell of progress — start λ≤1 to avoid overpowering backbone.

**Target maps + why:** MAZE / ROOM / TUNNEL (front-agent arrival = chokepoint relief).
Could also help simple. Open RANDOM probably neutral (arrivals aren't chokepoint-gated
there) — gate it out to avoid unknown rand interaction (rand is captured; don't perturb).

**Predicted magnitude:** maze/room +1–4%, tunnel +1–5%. This is the cheapest idea (no
new algorithm, just enabling+gating an existing, rollback-safe scoring term) and the
*least overlapping* with the deadlock ideas (it shapes the LNS objective, not the
post-step escape) → best candidate to compound with Idea 1. Confidence mechanism-real:
7. Confidence net-win: 5–6 (arrive bonus has never been A/B'd on tight maps per
results.md; could be neutral if near-goal arrivals already happen).

**Risk / edge cases:**
- λ too high inverts ordering (an agent 1 step from goal outscores an agent that could
  free 3 others) → over-greedy endgame, possible regress. Sweep from low.
- Interaction with `dist_compress` (off on tight maps already, gate `random_only`) and
  `early_hit_bonus` (default 0): arrive bonus is additive in score space, early_hit is
  in distance space — orthogonal, no conflict, but worth checking combined.
- Must keep `not_at_goal_now` guard (already in code) or agents camp on goals.

**Flag:** `LORR_EPIBTX_OBJ_ARRIVE_BONUS` (exists) + new `_OBJ_ARRIVE_TIGHT_ONLY`
(default false → current all-map gate, i.e. byte-identical when bonus=0).

---

## DROPPED / not proposed (honest)

- **f_edge corridor-swap / per-map mask (LENS A #1):** dead — tight maps are already at
  the tuned sweet spot (mask 51, one perp pair + swap); they need MORE reservation than
  rand, and every direction tried (mask 63, deep-drop) regresses tunnel/room
  (`results.md:256-340`). No win hiding.
- **depth-4 / deeper revisit for tight maps (LENS A #3):** `revisit=10` default; backlog
  (`improvement_backlog.md:165,196`) explicitly lists `avoid: depth4/5,
  CHAIN_DEPTH_LIMIT≤4, depth2 catastrophe`. Deeper push chains already unlimited
  (`g_max_chain_depth=-1`, `chain_depth_limit=MAX`). Not a lever.
- **bargaining / multi_conflict ON for tight maps:** both default-off and the existing
  WAIT_RETRY already extracts the tight-map stuck win (+77% tunnel). multi_conflict is a
  separate heavy axis with its own EPIBTX2 lineage (campaign-neutral at best); out of
  scope for a cheap tight-map lever.
- **stuck-side objective levers (obj_power_floor / stuck_flatten):** victim-side, already
  on the dead-list (per STATE), and harm tight maps when un-random-gated.

---

## SUMMARY (one line per surviving idea)

- IDEA 1 — Map-gated deadlock force-rotate threshold — `epibtx_solve.cpp:297` (+config) — tunnel/maze/room — tunnel +3–8% / maze-room +1–4% — confidence 6
- IDEA 2 — Coordinated corridor evacuation (vector ROTATE, tight-only) — `epibtx_solve.cpp:288-303` (additive helper) — tunnel(+maze/room) — +2–6% tunnel on top of #1 — confidence 5
- IDEA 3 — `obj_arrive_bonus` enabled + tight-gated — `epibtx_score.cpp:726` (+config gate) — maze/room/tunnel — +1–5% — confidence 6 (cheapest, least-overlapping with #1)

Recommended order: **IDEA 1 first** (direct, lowest-risk, exposes hardcoded thr), then
**IDEA 3** (orthogonal objective shaping, cheap), then **IDEA 2** only if residual
tunnel stuck remains after #1. All three are default-off byte-identical; #1 and #3 are
~20-line ports, #2 is ~50 lines (additive `_multi` helper).
