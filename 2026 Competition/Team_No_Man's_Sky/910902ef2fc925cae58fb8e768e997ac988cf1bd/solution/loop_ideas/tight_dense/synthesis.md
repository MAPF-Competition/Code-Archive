# Synthesis / adversarial review — tight-dense (TUNNEL/MAZE/ROOM) planner-internal levers

Date 2026-06-29. Role: synthesizer + adversarial reviewer over the three lens deliverables
(`tight_congestion.md`, `reservation_objective.md`, `greedy_base_novel.md`). Every claim below
re-verified against the ACTUAL function bodies, not the lens text or code comments.

Baseline = EPIBTX_LNS flagship, depth 3, SYNC_STEP small maps, `f_edge_mask=51`, **WAIT_RETRY
SHIPPED ON** (`wait_retry_cap=INT_MAX`, `passes=10`, `push_mode=2` escalation — config.cpp:2033-2035),
`stuck_push_thr=0` / `stuck_tiebreak=false` / `wait_retry_stuck_sort=false` (all off — config.cpp:399-401),
force-rotate active with **hardcoded** thr 5/100.

---

## Acceptance threshold (declared up front)

- **rand within-run noise ~1.5%** (STATE). **maze per-cell noise ±7-14%, room ±2.5-5%**
  (results.md:19-20) — tight-map per-scenario noise is FAR higher than rand. The eval *aggregate*
  maze-A/B / room-A/B is more stable (the shipped SYNC win read as eval maze-A/B +15.8% / room +9.1%
  off a +6.8%/+1.6% per-cell SYNC delta — results.md:19-20).
- For a tight-map lever to count as a real win it must move the **eval-aggregate** maze-A/B or
  room-A/B (or tunnel-total) clearly beyond per-cell noise across the size sweep, not a single cell.

---

## Verified-against-code findings (the load-bearing facts)

### F1. Force-rotate thresholds ARE hardcoded and unexposed — TRUE.
`compute_deadlock_force_rotate` (deadlock_force_rotate.hpp:43-48) signature defaults
`all_wait_threshold=5, per_agent_threshold=100`. The EPIBTX call site (epibtx_solve.cpp:297-298)
passes **only 3 args** → defaults in force. `grep force_rotate|per_agent|all_wait|deadlock_force`
over config.{hpp,cpp} = EMPTY (only unrelated comment hits). So the 100-tick / 1-agent-per-tick
throttle is genuinely un-tunable today. Confirmed by all three lenses; I reconfirmed independently.

### F2. The override is reservation-safe and ROTATE is provably collision-free — TRUE.
`forced_first_action_override_` (epibtx_solve.cpp:289,300) is a separate channel; it does NOT
touch used_pos/used_edge/desires (the comment at :286 says so AND the code path confirms — it only
writes the override vector after solve). The helper only ever emits ROTATE/COUNTER_ROTATE
(deadlock_force_rotate.hpp:151-156), and a ROTATE keeps the agent on its own cell → no vertex/edge
conflict possible. It additionally requires a post-rotation orientation with a valid F-neighbor
(:130-143) or it bails (returns no-force). So lowering the threshold cannot introduce a collision
or an off-graph wedge. Safe.

### F3. WAIT_RETRY drains most of the WAIT pool BEFORE force-rotate sees it — TRUE, and this is the
**central risk to the deadlock levers.** `consec_wait_per_agent` is incremented from `first_actions`
= op[0] of the FINAL desires (deadlock_force_rotate.hpp:74-80), and WAIT_RETRY runs *before* that
(epibtx_solve.cpp:168-228 vs force-rotate at :288-303). So any agent WAIT_RETRY rescues has its
counter RESET and force-rotate never fires on it. Hard data: WAIT_RETRY shipped took tunnel
2719→4811 (+77%) and drove **fulfill-A stuck% → 0.0** (stuck_resolution.md). The residual force-rotate
can act on is the small set WAIT_RETRY's reservation-feasible re-plan cannot crack — real on the
densest tunnel sizes (t-24/t-26 still 224/145 finished, far below ceiling) but **unmeasured on
maze/room** (the whole stuck-resolution doc is tunnel/warehouse; there is NO code or bench evidence
maze/room even hit a force-rotate-relevant deadlock).

### F4. There are ALREADY three shipped-but-default-off `consec_wait` ORDER levers — none is force-rotate.
- `wait_retry_stuck_sort` (epibtx_solve.cpp:190) — sort retry order by stuck desc.
- `stuck_tiebreak` (epibtx.cpp:829) — promote stuck agents within `order` ties.
- `stuck_push_thr` (epibtx_build.cpp:641-646) — inheritance=0 for stuck agents in main loop.
Plus `obj_stuck_flatten_thr` (epibtx.cpp:809, victim-side, dead-listed). These are ORDER/priority
manipulation; force-rotate is a PHYSICAL rotation injection — a genuinely different mechanism, so
IDEA 1 is not a duplicate. BUT it means the "promote/re-order the stuck agent" design space is
already wired (and `stuck_tiebreak` was rated only "+1-3% fulfill, low confidence" and never
confirmed — results_step_lns.md:161). Order-side deadlock levers have weak priors.

### F5. The objective-reshape family is documented near-saturated — kills the obj_* tight ideas.
`obj_arrive_bonus`, `obj_follow_lambda`, `congestion_lambda` all exist, default-0 (config.hpp:504,
933-935; kDefaults 1891,2045-2047). I read all three bodies (epibtx_score.cpp:102-108 congestion,
675-712 follow, 726-735 arrive) — they are correctly implemented, telescope byte-exact, gate-safe.
BUT: **OBJ_ARRIVE was tested rand-C −0.14% and ideas.md:187,196 concludes the entire objective-reshape
family (OBJ_ARRIVE/OBJ_PATH_PROGRESS) is "near-zero on saturated maps; objective is near-saturated."**
`obj_follow` / `congestion` were NEVER benchmarked at all, but they live in the same near-saturated
objective family and are un-gated (risky on open maps). Adding a map-gate is cheap, but the prior
that an objective term moves tight-map throughput beyond ±7-14% maze noise is weak. These are
honest confidence-4 ideas — not noise-clearing bets.

### F6. f_edge mask axis is comprehensively swept and DEAD for tight maps — TRUE.
Both lens A and lens B independently confirmed via results.md:246-340: tight maps already sit at the
optimum (move+swap+one perp pair = mask 51); tighter → tunnel −59%/room −10%, looser (63) → −4.8%
small. Correctly dropped by all lenses. I did not re-verify the sweep numbers line-by-line but the
two independent reads agree and the conclusion ("tight maps need MORE reservation, not less") is
consistent with the EPIBTX2 collision-relaxation failure (maze −88%/room −66%/tunnel −99.6%,
results.md planning-13). Confidence DEAD: high.

### F7. build_impl first-fit accept — TRUE premise, weak lever.
build_impl returns on the FIRST free op (epibtx_build.cpp:206 `return RetType::ACCEPTED`), never
comparing alternative free-op scores. BUT `build_candidates(r)` is already sorted best-first by
smart_dist (epibtx.cpp:1354-1357), so "first free" ≈ "best free" in the common case. The win exists
only where a higher-index free op scores strictly better — which the lens itself rates as
"concentrated where free-op choice is constrained, sign uncertain." On the LNS flagship the seed op
matters even less (sweeps re-optimize). Plausible greedy-base lever, but low expected magnitude and
it competes with everything the LNS already does.

---

## Per-idea verdict

| # | Idea (source lens) | Verdict | Why |
|---|---|---|---|
| A1/C1 | **Force-rotate threshold (+map-gate) + multi/tick** | **SURVIVES — winner** | Mechanism real & untested (F1), reservation-safe (F2), attacks the residual WAIT_RETRY can't crack on densest tunnel. THE single highest-confidence "mechanism is real, only sign needs a sweep." |
| A2/C1b | Multi-agent vector force-rotate (column flush) | SURVIVES (merge into winner) | Same channel; collision-free to rotate many at once. Strictly an extension of A1 — fold `max_per_tick` into the same flag so one experiment tests both. Backlog Agent-3 #2 prediction "fulfill +4-10%", never tested. |
| B1 | Convoy/follow objective (tight-gated) | WEAK (F5) | Near-saturated objective family; un-benched but same family as OBJ_ARRIVE (rand ~0). Honest conf-5. Could over-cluster even in corridors. Not a noise-clearing bet on its own. |
| A3/B3 | obj_arrive_bonus (tight-gated) | WEAK (F5) | EXISTS, tested rand −0.14%, family "near-saturated." Sparse signal on depth-3. Cheapest port but lowest expected effect. |
| B2 | Congestion-EMA penalty (maze/room) | WEAK | Un-benched; tight maps have little reroute room (maze too tight, room maybe). Cost-penalty ≠ relaxation so EPIBTX2 doesn't directly damn it, but reroute-room is make-or-break and the prior is poor. conf-4. |
| C2 | Best-of-K free-leaf accept (greedy-base) | WEAK (F7) | True premise but "first free ≈ best free" already; win uncertain & small, matters less under LNS. |
| C3 | Mutual-push side-step detection | RISKY | Backlog prediction (tunnel +3-8%), never built; highest impl complexity (chain-root tracking + post-pass + reservation re-consistency); may no-op in packed corridors. Not the cheap first bet. |
| — | f_edge mask refinement (all lenses) | **DEAD (F6)** | Comprehensively swept; tighter −59% tunnel, looser baseline. |
| — | congestion-via-relaxation / EPIBTX2 | **DEAD** | maze −88%/room −66%/tunnel −99.6% (planning-13). |
| — | deeper revisit / depth-4-5 / chain_depth_limit≤4 | DEAD/avoid | revisit already 10; depth4 regresses simple −6.7%; chain_limit≤4 cuts useful chains (stuck_resolution.md). |
| — | stuck-flatten / power_floor / uniform-no-RO | DEAD | victim-side (compound_uniform iter2 NEGATIVE) / hurts maze-room −14..-16%. |
| — | multi_conflict ON tight | DEAD | confirmed net-negative everywhere (multi_conflict_resolver.md). |

---

## WINNER — Map-gated, tunable force-rotate (per-agent threshold + per-tick budget)

Combines A1 (threshold) and A2/C1b (multi-per-tick) into ONE reversible, default-byte-identical
change. It is the single best because:
1. **Mechanism is verifiably real and the ONLY un-exposed knob in a hot tight-map path** (F1) — every
   other surviving idea is in a documented-near-saturated family (F5) or has "first≈best" dilution (F7).
2. **Eval-relevant**: tunnel is scored (TestType::TUNNEL) and the densest tunnel sizes have the
   largest documented residual headroom (t-24/t-26 far below ceiling); maze-A/B/room-A/B are scored
   and gated-in for upside (low cost to include since the gate is map-typed).
3. **Cheapest correctness story**: ROTATE is collision-free (F2), override never touches reservations
   — the only failure mode is a *wasted tick* if it rotates an agent that didn't need it, bounded by
   the threshold sweep and the tight-only gate. No crash surface.
4. **Reversible**: default `per_agent_thr=0 → lib 100`, `max_per_tick=1`, `tight_only=true` reproduces
   the exact `(5,100,one-agent)` call the flagship makes today → byte-identical.

### Implementation spec (coder can execute directly)

**Files:** `src/planner/epibt/deadlock_force_rotate.hpp`, `src/planner/epibtx/epibtx_solve.cpp`,
`src/utils/config.hpp`, `src/utils/config.cpp`.

**1. config.hpp** — in the EpibtxConfig struct, near `wait_retry_*` (line ~911):
```cpp
uint32_t force_rotate_per_agent_thr;   // 0 → library default (100). >0 → override.
uint32_t force_rotate_max_per_tick;    // default 1 (== library: one agent/tick). >1 = column flush.
bool     force_rotate_tight_only;      // default true → overrides apply only on {MAZE,ROOM,TUNNEL}.
```

**2. config.cpp** — kDefaults (in the epibtx block, near wait_retry ~2035):
```cpp
.force_rotate_per_agent_thr = 0u,
.force_rotate_max_per_tick  = 1u,
.force_rotate_tight_only    = true,
```
env-parse (near line 377):
```cpp
cfg.planner.epibtx.force_rotate_per_agent_thr =
    parse_nonneg_uint_env("LORR_EPIBTX_FORCE_ROTATE_PER_AGENT_THR", cfg.planner.epibtx.force_rotate_per_agent_thr);
cfg.planner.epibtx.force_rotate_max_per_tick =
    parse_positive_uint_env("LORR_EPIBTX_FORCE_ROTATE_MAX_PER_TICK", cfg.planner.epibtx.force_rotate_max_per_tick);
cfg.planner.epibtx.force_rotate_tight_only =
    parse_bool_env("LORR_EPIBTX_FORCE_ROTATE_TIGHT_ONLY", cfg.planner.epibtx.force_rotate_tight_only);
```

**3. deadlock_force_rotate.hpp** — add an ADDITIVE `_multi` variant; leave the existing
`compute_deadlock_force_rotate` untouched (MSEPIBTX/EPIBTX_TICK callers keep byte-identical
behavior). The multi version returns up to `max_forced` decisions:
```cpp
inline std::vector<DeadlockForceDecision> compute_deadlock_force_rotate_multi(
        const Robots &robots,
        const std::vector<ActionType> &first_actions,
        DeadlockForceState &state,
        int64_t all_wait_threshold = 5,
        int64_t per_agent_threshold = 100,
        uint32_t max_forced = 1) {
    // Reuse the exact counter-update + agent_forceable + smart-CW/CCW + valid-F body.
    // Difference from the scalar fn: collect ALL forceable agents with
    // consec_wait_per_agent[r] > per_agent_threshold, sort by stuck desc, take top
    // max_forced; for each run the SAME cw/ccw/valid-F selection; reset its counter.
    // If none exceed per-agent thr, fall back to the single all-wait pick (unchanged).
    // ROTATE-only invariant preserved → all returned actions collision-free.
}
```
Keep the scalar `compute_deadlock_force_rotate` as a thin wrapper (`return _multi(...,1).front-or-empty`)
OR leave it standalone — either way DO NOT change its observable result for the 3-arg call.

**4. epibtx_solve.cpp:288-303** — replace the single-decision block with the gated multi call:
```cpp
{
    forced_first_action_override_.assign(robots.size(), -1);
    std::vector<ActionType> first_actions(robots.size(), ActionType::WAIT);
    for (uint32_t r = 0; r < robots.size(); r++) {
        const auto &op = get_operations()[desires[r]];
        if (!op.empty()) { first_actions[r] = op[0]; }
    }
    const auto &cfg_fr = cfg_epibtx;
    const MapType mt = get_map_type();
    const bool tight = (mt == MapType::MAZE || mt == MapType::ROOM ||
                        get_test_type() == TestType::TUNNEL);   // tunnel shares MapType::SIMPLE
    const bool apply = !cfg_fr.force_rotate_tight_only || tight;
    const int64_t per_agent_thr = (apply && cfg_fr.force_rotate_per_agent_thr > 0u)
            ? static_cast<int64_t>(cfg_fr.force_rotate_per_agent_thr) : 100;
    const uint32_t max_forced = apply ? std::max(1u, cfg_fr.force_rotate_max_per_tick) : 1u;
    const auto decisions = compute_deadlock_force_rotate_multi(
            robots, first_actions, epibtx_deadlock_state(), 5, per_agent_thr, max_forced);
    for (const auto &d : decisions) {
        if (d.forced_agent != static_cast<uint32_t>(-1)) {
            forced_first_action_override_[d.forced_agent] =
                    static_cast<int8_t>(d.chosen_action);
        }
    }
}
```
Default (thr=0, max=1, tight_only=true) → per_agent_thr=100, max_forced=1 → identical single-agent
`(5,100)` behavior as today → **byte-identical flagship**.

### Test plan
- **Falsifier FIRST (one cheap run):** `LORR_EPIBTX_DIAG_STATS=1` on tunnel + maze + room, watch
  `agents_with_wait_final` (epibtx_internal.hpp:277/391 — the counter already exists). If it is ~0 on
  maze/room after WAIT_RETRY, force-rotate cannot fire there → drop maze/room from the gate, keep
  tunnel only. This is the single most important check: it decides whether maze/room are even in play.
- **A/B sweep (tunnel scored, maze/room scored):** `run_remote.sh --scenarios tunel maze-A maze-B
  room-A room-B --parallel 64 --threads 1` (10k ticks), env-sweep
  `LORR_EPIBTX_FORCE_ROTATE_PER_AGENT_THR=0,20,30,50` with `LORR_EPIBTX_FORCE_ROTATE_TIGHT_ONLY=1`,
  then a second sweep `LORR_EPIBTX_FORCE_ROTATE_MAX_PER_TICK=1,2,4` at the best threshold.
- **Regression guard:** confirm rand/simple/fulfill byte-identical with the flag default (they are,
  by construction — tight_only gate + thr=0).

### Predicted effect (honest)
- **tunnel densest (t-22..t-26): +2-8%** — there IS documented residual deadlock WAIT_RETRY leaves
  (t-26 = 145 vs ceiling), and faster/wider physical unwedging is the right mechanism. Medium
  confidence the sign is positive.
- **maze-A/B / room-A/B: 0 to +3%, likely within noise.** The maze-A/B+room axis is documented
  EXHAUSTED (improvement_backlog.md:18) and there is NO evidence force-rotate even fires there. The
  falsifier will likely show ~0 WAIT on maze/room and force the gate to tunnel-only.
- Net realistic outcome: **a tunnel-localized win, eval value via TUNNEL, marginal/none on maze-room.**

---

## Honest overall verdict

**This is NOT a confident broad-dense win.** The rand axis is exhausted; the objective-reshape axis
is documented near-saturated (F5); the f_edge / relaxation axes are dead (F6); the maze-A/B+room axis
is documented exhausted (improvement_backlog.md:18). The ONE genuinely-unexposed, mechanism-real,
correctness-clean lever left is **force-rotate tuning**, and even it is throttled by WAIT_RETRY having
already drained the easy stuck (F3) — its realistic reach is the **residual densest-tunnel deadlock**,
not maze/room. So the winner is a *legitimate tunnel-targeted lever worth one benchmark* (cheap,
reversible, the falsifier is one DIAG run), but the honest expectation is a **localized tunnel gain,
not a dense-broad breakthrough**. If the falsifier shows `agents_with_wait_final ~0` on tunnel too
(WAIT_RETRY already empties it), then **dense planner-internal is genuinely exhausted** and the
correct move is to pivot off planner-internal entirely (the compound_uniform iter2 doc already points
to "greedy-base half / other part of the task"). I rank force-rotate #1 not because it's likely to
clear noise broadly, but because it is the only remaining lever whose *mechanism is real and untested*
and whose *cost to falsify is one run* — exactly the bet to take before declaring exhaustion.
