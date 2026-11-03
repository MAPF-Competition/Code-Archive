# LENS A — Root cause of negative base EPIBTX score on fulfill-A + how to floor it

Verified end-to-end against code (epibtx.cpp, epibtx_lns.cpp, heuristic_matrix.hpp,
tools/epibtx_replay.cpp, config.{hpp,cpp}). This supersedes the open magnitude
question left in `ROOT_CAUSE.md`.

## Metric recap (verified)
`tools/epibtx_replay.cpp::run_planner` for `EPIBTX`: `solver.solve()` then up to
`solve_passes-1` (=3) more score-gated `solve()` passes (stop when gain <= 1e-9),
return `get_score()`.
`get_score()` (epibtx.cpp:3127) = `cur_score`.
`cur_score` is mutated ONLY in `update_score` (epibtx.cpp:1137-1140), called from
`add_path` (+1) and `remove_path` (-1):
```
diff = get_smart_dist(r,0) - get_smart_dist(r,desired);   // smart_dist_dp[r][.]
cur_score += sign * diff * robot_power[r];
```
All-WAIT (every desire = op 0) ⇒ each term `smart_dist(r,0)-smart_dist(r,0)=0` ⇒
`cur_score == 0`. **Negative ⇒ plan strictly worse than standing still.**

## (a) Can a chosen op endpoint be kInvalidDist (unreachable) ⇒ huge negative term?
YES it CAN, but it is NOT what produces the observed −163557. Two separate facts:

1. `validate_path` (epibtx.cpp:526-531) only checks the FIRST step is on-grid:
   `get_poses_path(node, desired)[0] > 0`. It does NOT check endpoint reachability.
   So an op whose endpoint cell is unreachable-to-target passes the filter and enters
   `robot_desires[r]` with a huge `smart_dist`.
2. `get_smart_dist_IMPL` (epibtx.cpp:591) `dist_hm = get_hm().get(path.back(), target)`.
   Warehouse uses Lazy HM (replay comment + harness pre-builds the union rows). For a
   built-but-unreachable cell, Lazy `get()` returns `matrix_[row][source_node]` =
   `kInvalidDist = 65535` (heuristic_matrix.hpp:104, 305). (Only the *empty-row*
   fallback returns `manhattan*max_weight`, hp.hpp:289-303 — not our case, harness
   pre-syncs all rows.) On WAREHOUSE compression is OFF (`dist_compress_random_only=true`,
   WAREHOUSE != RANDOM, gate at epibtx.cpp:765-766) ⇒ `base = 65535`,
   `raw = 65538`, and after the final scaling `dist = raw*ops_size - desired`.

BUT: `robot_desires[r]` is sorted ascending by smart_dist (init_robot_desires:2517-2523),
so a 65535-endpoint op is LAST and only chosen if every productive op is blocked.
**Magnitude check rules it out as the driver:** one such term contributes
`≈ (65535)·ops_size·power`. With ops_size≈30-40 (depth=3: 4^3=64 minus invalid
trailing-rotation / RC|CR / WC / RRR ops; ~30-40 survive verify_operation) and
power∈(0,1], a SINGLE kInvalidDist pick is on the order of millions. The bench shows
−163557 over 10000 agents = **−16.4/agent** — five-to-six orders of magnitude too small
to be dominated by kInvalidDist terms. ⇒ kInvalidDist endpoints are a **latent worst-case
risk** (would make a tick catastrophically negative), not the cause of the steady −16/agent.

## (b) Is dist_compress applied on WAREHOUSE? NO.
`dist_compress_random_only = true` (config.hpp:1395 default; config.cpp:332 env).
Gate (epibtx.cpp:765-766): `gate_ok = !random_only || map==RANDOM`. WAREHOUSE ⇒
`gate_ok=false` ⇒ `dist = raw` (linear HM). So on warehouse `smart_dist` = raw HM dist
(+depth) scaled by ops_size. No log1p softening of far agents.

Also note: the replay harness FORCES `LORR_EPIBTX_DIJKSTRA_LAMBDA=0`
(epibtx_replay.cpp:188). So in the stand the congestion-Dijkstra REPLACE that the real
flagship uses on warehouse (`dijkstra_lambda=6`, `dijkstra_warehouse=true`,
config.hpp:1455/1470) is OFF. The stand therefore measures **pure-HM PIBT with no
congestion routing** — exactly the unguided greedy that drives agents backward under
density. (Implication: the flagship's actual warehouse quality leans heavily on
Dijkstra-DHM, which this stand cannot see. Worth flagging separately.)

## (c) Does the PIBT push force an agent into a strongly-negative op with no WAIT fallback?
YES — this is the driver. `build_impl` (epibtx.cpp:1467-1795) is greedy priority PIBT:
- Agent `r` iterates `robot_desires[r]` (asc by smart_dist). First op with no conflict ⇒
  ACCEPT (line 1507-1519).
- On a single-blocker conflict it PUSHES the blocker `to_r` (remove_path(to_r),
  add_path(r), recurse build_impl(to_r)), and if the recursion returns ACCEPTED the push
  is taken **immediately** (line 1730-1749) — `cur_score` already reflects both the
  +diff for `r` and whatever (possibly negative) diff the displaced `to_r` had to take.
  **There is NO check that the net global Δscore ≥ 0.** Pure priority.
- The displaced `to_r` then runs the same loop: if its best ops are all blocked it
  accepts a worse (further-from-goal) op. Net one-step progress for the chain can be
  negative. Op 0 (WAIT) is NOT specifically preferred as a fallback inside a forced
  chain — `to_r` takes the first FEASIBLE op in its asc-sorted list, which after the
  reservation churn may be a backward move rather than WAIT.
- Under fulfill-A density (10000 agents) this happens at scale; default flagship has
  WAIT_RETRY ON (passes=10, push=2 escalation, epibtx.cpp:2854-2945) which re-runs
  stuck (desires==0) agents WITH `g_force_top_inheritance=true` so they push neighbors —
  adding MORE forced displacement. The retry loop's only guard is `score_improved`
  computed at the WHOLE-pass level (line 2933), and it STILL commits an entire pass of
  builds before checking; individual builds inside a pass are not score-gated.

Net effect: the final multi-pass plan has many agents 0..1 HM-step backward; each
backward HM step costs `≈ ops_size·power ≈ 30..40·power`. A net average of ~half a
power-weighted backward step per agent ⇒ ≈ −16/agent ⇒ −163557 total. Consistent.

## Why LNS floors it to +416585 (the fix already exists in LNS)
`EPIBTX_LNS::try_build` (epibtx_lns.cpp:57-120) does the SAME destroy/repair but accepts
ONLY if `consider()` (epibtx_lns.cpp:50-55) = `old_score - 1e-6 <= cur_score`
(non-worsening). `try_build(r)` snapshots `old_score=cur_score`, removes r's path, and
if the rebuild doesn't pass `consider()` it ROLLS BACK (add_path original). So
`cur_score` is monotonic non-decreasing across the LNS loop. LNS starts from the SAME
negative `EPIBTX::solve()` baseline (epibtx_lns.cpp:146) then climbs. Even LNS@10/@50 on
fulfill-A are positive (33302 / 30106) — a SINGLE non-worsening repair sweep already
floors the negative; @200 reaches +416585. ⇒ The missing ingredient in base EPIBTX is a
**global-score acceptance gate**.

## Where a floor is FEASIBLE (verified)
- Free agents that end with `desires[r]==0` (WAIT) are already at the floor — nothing to
  revert. The problem is agents pushed to a backward NON-zero op.
- Reverting a free agent to WAIT is feasible: WAIT op 0 keeps the agent in its current
  cell; if that cell-on-all-depths is free in used_pos (it usually is, since the agent
  currently occupies it) the revert is conflict-free. `remove_path(r); desires[r]=0;`
  then re-add WAIT if `get_used(r)==-1`. Skipped_init agents and in-primitive/in-delay
  forced agents must be left alone (their first action is physically locked;
  reserve_skipped_full / Pass1 — epibtx.cpp:2204-2331). A WAIT-revert that fails
  `get_used` must be abandoned (leave the agent as-is) to avoid breaking reservations.
- A revert raises `cur_score` iff the agent's current op has `diff<0` i.e.
  `smart_dist(r,desired) > smart_dist(r,0)` (backward). Reverting it to WAIT removes a
  negative term, so the floor pass is monotone-safe IF reverts are applied in a way that
  doesn't free a cell another agent's path depends on — hence revert must go through
  remove_path/add_path and re-check get_used (no blind desires=0).

## Proposed flag-gated fixes (all default-off / no-op, flagship byte-identical)

### Idea 1 (PRIMARY): score-aware push acceptance gate in build_impl
At the push-accept site (epibtx.cpp:1730, `res == ACCEPTED`), before committing, check
the net Δ since this build's root: reject the push if `cur_score < old_score - eps`
(or `< old_score - threshold·power_root`). `old_score` is already snapshotted per build
(epibtx.cpp:1819). On reject, fall through to the existing rollback path (remove_path(r),
add_path(to_r), try next op — already the FAILED branch at 1776-1777). This makes base
EPIBTX never commit a net-worsening chain — directly mirrors LNS `consider()` but inside
the greedy. Gate by `LORR_EPIBTX_PUSH_SCORE_GATE` (bool, default false) +
`*_WAREHOUSE_ONLY` map-gate so dense/simple/tunel stay byte-identical and only warehouse
(the negative case) is touched. Risk: over-rejection could increase WAIT count and
deadlock on tight maps — hence warehouse-only + threshold knob.

### Idea 2 (SAFETY NET): final score-floor WAIT-revert pass
After the solve loop (epibtx.cpp:~2946, before diag), iterate non-forced agents with
`desires[r]!=0` whose per-agent term is negative
(`get_smart_dist(r,desires[r]) > get_smart_dist(r,0)`), and revert each to WAIT via
`remove_path(r); desires[r]=0; if get_used(r)==-1 add_path(r); else restore`. Monotone
non-decreasing in cur_score by construction. Gate `LORR_EPIBTX_SCORE_FLOOR` (bool,
default false). This is a strict floor: guarantees final score ≥ the all-WAIT-of-those
agents lower bound, so fulfill-A can never ship negative. Lower risk than Idea 1 (only
removes provably-bad terms, never blocks a good push) but coarser (doesn't redirect to a
sideways-productive op, just parks). Apply warehouse-gated.

### Idea 3 (LATENT-RISK GUARD): exclude kInvalidDist-endpoint ops from selection
In init_robot_desires (epibtx.cpp:2510-2519) drop candidate ops whose
`get_smart_dist(r,desired)` corresponds to `dist_hm==kInvalidDist` (endpoint
unreachable). Keep WAIT/short ops. Gate `LORR_EPIBTX_DROP_UNREACHABLE_OPS` (bool, default
false). Won't move the −16/agent average much (kInvalidDist isn't the driver) but
eliminates the catastrophic-tick tail risk on multi-component / transiently-blocked
warehouse cells, and is cheap & safe (only removes never-useful ops; if it would empty
the list, keep op 0). Best as a stacking guard, not the main lever.

### Idea 4 (CHEAP, BROAD): WAIT-preferring fallback inside forced chains
When a displaced `to_r` exhausts productive ops and would accept a backward op, prefer
op 0 (WAIT) first if it is conflict-free at that point. Concretely: in build_impl, before
the asc-sorted loop commits a backward op (smart_dist(desired) > smart_dist(0)), try
desire 0; if `get_used(r)==-1`, accept WAIT instead. Gate
`LORR_EPIBTX_CHAIN_WAIT_FALLBACK` (bool, default false). This reduces backward
displacement at the source rather than reverting after the fact. Risk: a parked agent can
re-block the chain → tune with warehouse-gate. Note WAIT (op 0) is currently NOT in
robot_desires for free agents (loop starts at desired=1, epibtx.cpp:2510), so this needs
an explicit op-0 probe.

## Acceptance threshold for this lens
Goal: fulfill-A base EPIBTX `avg_replay_score` flips from −163557 to ≥ 0 (ideally
approaching the LNS@200 +416585) with the flag ON, AND simple/tunel/dense unchanged with
flags OFF (byte-identical) and not regressed with the warehouse-gated flag ON (they don't
hit the warehouse gate at all). Each idea independently testable via its env flag on the
snapshot stand.
