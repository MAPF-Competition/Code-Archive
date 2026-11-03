# S-track orz gap — mechanism analysis (code-verified)

**Date:** 2026-06-11. **Scope:** Why our scheduler extracts only 2825–3202 tasks on
S-track orz (DEFAULT planner forced) while the competitor extracts ~7678–8892.
Every claim below is tied to a file:line read from the actual source, not from
README/comment prose. Where I could not verify in code I say so explicitly.

---

## 0. The map / scenario facts (verified)

- `example_problems/game.domain/orz.json`: `teamSize: 4000`, `mapFile:
  maps/orz900d.map`, `numTasksReveal: 1.5`, `agentCounter: 3` (action cost 3),
  `pDelay: 0.001`.
- `maps/orz900d.map` header: `height 656`, `width 1491` → 977 k cells, of which
  **~97 259 are free** (`tail -n+5 … | tr -cd '.GSW\n' | wc -c`). Agent density
  ≈ 4000 / 97 259 ≈ **4.1 %** — low average density, but the topology is
  room/corridor "game" map with hard chokepoints (orz900d from MAPF benchmarks).
- `solution/readme/problem/test_system.md` row 10: orz = N 4000, sim 40000 ticks,
  action cost 3, **plan budget 3000 ms**, ticks/call 30, actions/call 10, 1334
  plan calls.
- `numTasksReveal = 1.5` ⇒ pool is held at `1.5·N = 6000` revealed tasks
  (`test_system.md` §"Пул задач"). **Surplus of 0.5·N = 2000 tasks always
  unassigned.** orz is NOT task-starved — the binding constraint is movement /
  assignment quality, not task availability.

**S-track ground truth** (`solution/readme/problem/submission.md` row 72, the orz
row across all submissions):
- #14 plain `TOPK_HUNGARIAN_GREEDY` (DEFAULT planner): **2825 / 0.235**.
- #35 `TOPK_HUN BG+reassign` (DEFAULT planner): **3202 / 0.267**.
- Pinned competitor S-track: **7678 / 0.639** (row 155); leaderboard orz max has
  ranged 7680→9479 (rows 180, 652). The prompt's 8892 is in that band.
- Our 12015 / 1.000 LH (#25, row 155) is **NOT** S-track — it is our own EPIBTX
  planner on the full track (`SYNC STEP`). So "orz is solvable at 12 k" is true
  only with *our* planner; it says nothing about what the DEFAULT planner can do.
  The valid comparison is **2825–3202 (us) vs ~7678–8892 (competitor), same
  DEFAULT planner** → the delta is purely the scheduler.

---

## 1. The single most important structural fact

**On orz the flagship Hungarian path NEVER runs. The "TOPK_HUNGARIAN_GREEDY"
scheduler degenerates to plain edge-first greedy heap.**

Evidence — `topk_hungarian_greedy_scheduler.cpp:743-750` (`solve`):
```cpp
const uint32_t n = static_cast<uint32_t>(free_robots.size());
if (n > 0 && n < threshold) {          // threshold = 2000 (config.hpp:1371)
    stats.mode_used = 1;
    solve_topk_hungarian(end_time);
} else {
    stats.mode_used = 0;
    solve_greedy_heap(end_time);       // <-- orz lands here, ALWAYS
}
```
orz has N=4000 agents. At t=0 nearly all are free; even in steady state free
robots routinely exceed 2000 (and with `enable_reassign=true` *more* tasks
re-enter the free pool each tick — see §3, `update` lines 402-422 release every
non-taken owned task back to `free_tasks`/`free_robots`). So `n ≥ threshold`
holds every tick → `solve_greedy_heap` only. The Jonker-Volgenant Hungarian
(`hungarian_min_sum`, lines 489-558) and the sparse top-K matrix
(`solve_topk_hungarian`, lines 561-680) are dead code on orz.

Consequence: on orz, #14 "TOPK_HUN" ≡ `GreedyScheduler` with `source_weight=5`,
plus the dispatch wrapper. `solve_greedy_heap` (lines 683-723) is the *same
edge-first min-heap* as `GreedyScheduler::solve` (greedy_scheduler.cpp:386-414):
push `(dp[r][0], r, 0)` for every free robot, pop global-min `(dist,r,idx)`,
assign, advance that robot's pointer. This is why submission.md row 72 shows
GREEDY (#5, 1295) and TOPK_HUN (#14, 2825) in the *same low band* on orz — they
run the same algorithm class there, differing mainly in `source_weight` (1 vs 5,
config.hpp:1328 vs 1370) and the reassign/BG wrapper.

**This invalidates the prior doc's headline hypothesis.**
`greedy_vs_default_scheduler.md:124-131` argues "weight 5 misfires inside the
Hungarian on orz." There is no Hungarian on orz. The weight-5 effect is real but
it acts inside the greedy heap, not the Hungarian (see §2-hyp-A).

---

## 2. The cost metric — what `get_dist` actually optimizes (verified)

`topk_hungarian_greedy_scheduler.cpp:100-128` (`get_dist`), with lookahead off
(`lookahead_k=0`, config.hpp:1373) and `stability_bonus=0` (config.hpp:1378), the
live formula on orz is exactly:

```
dist(r,t) = source_weight · hm(robot.node → t.targets[0]) + task_metric[t]
          = 5 · hm(r → first_waypoint) + Σ_{i>0} hm(targets[i-1] → targets[i])
```
(`source_weight=5`; `task_metric[t]` precomputed in `update`, lines 440-459.)

Three properties of this metric, each a candidate failure mode:

- **No congestion / no path-overlap term.** Each (r,t) pair is scored in
  isolation against a static heuristic `hm`. Nothing penalizes two robots whose
  shortest paths share the same corridor cell. On a chokepoint map this is the
  core blind spot.
- **`hm` is the static distance heuristic**, the same `HeuristicMatrix` the
  EPIBT planner uses (`get_hm().get(node, target)`), congestion-agnostic.
- **`source_weight=5` over-weights "who is nearest to *a* task" vs "who finishes
  *the whole* task soonest."** On a large map the first segment `hm(r→wp0)` can
  be hundreds of cells; ×5 dwarfs `task_metric`. The greedy heap then matches by
  proximity-to-start, not by completion time. (Prior doc framing, but it applies
  to the greedy heap here, not Hungarian.)

The DEFAULT scheduler (`default_planner/scheduler.cpp:64-80`) uses
`Σ get_h(c_loc → loc)` over the errand chain — i.e. **source_weight = 1, honest
makespan, no congestion term either.** So the metric *families* are close; the
big behavioral divergence between our scheduler and DEFAULT is (a) `sw=5` vs 1,
(b) edge-first global-min heap vs agent-first hash-order, (c) reassignment. None
of the three is congestion-aware. The competitor must be doing something the
metric/ordering here structurally cannot (see §6).

---

## 3. BACKGROUND + reassign — why #35 barely moves orz (+377 over #14)

Flagship default is `mode=BACKGROUND, enable_reassign=true, bg_reassign_guard=6,
reassign_cap=3000` (config.hpp:1314, 1424-1428).

- **reassign releases tasks back to the free pool.** In `update`
  (topk_…:402-422) every task with `!is_taken && agent_assigned!=kNoRobot` is
  freed (`robots[owner].task_id = kNoTask; task.agent_assigned = kNoRobot`) and
  pushed to `free_tasks`; its owner falls into `free_robots`. With reassign on,
  "taken" only means `idx_next_loc>0` OR Manhattan≤2 to wp0
  (`scheduler_dispatch.cpp:127-161`, `prepare_robots_and_task_pool:233-287`). On
  orz, where corridor travel to wp0 is long, **most owned tasks stay
  reassignable every tick** → free_robots stays huge → keeps us in
  `solve_greedy_heap`, and re-solves the same near-greedy assignment from
  scratch each window.
- **`reassign_cap=3000`** (config.hpp:1428) pins the closest-to-wp0 reassignable
  tasks back to owners so the BG worker's `rebuild_dp` can finish
  (scheduler_dispatch.cpp:278-287). It caps churn but does not add any
  congestion logic.
- **BG delta-apply + about-to-open guard** (`scheduler_dispatch.cpp:582-655`)
  is purely anti-oscillation plumbing — it decides *which* of the worker's
  changes to apply against the live env, not *what* to assign.

Net: BG+reassign lets a robot swap to a *closer* task when one appears, which is
why orz nudges 2825→3202 (+13 %). But it's still edge-first greedy by source
distance with zero congestion awareness, so it cannot approach 8 k. The +377 is
consistent with "marginally better proximity matching," not a regime change.

Caveat (confidence 6): I did not instrument an orz S-track run to confirm
free_robots ≥ 2000 every tick — it's inferred from N=4000, the reassign release
logic, and the `n<threshold` gate. A single run with `LORR_SCHED_LOG=1` reading
`mode=` in the `[sched]` line (topk_…:67) would confirm `mode=GREEDY` on every
orz tick. High structural confidence, but unmeasured.

---

## 4. How the DEFAULT planner consumes the schedule (verified)

`default_planner/planner.cpp`:
- Per agent it takes `env->goal_locations[i].front()` as the active goal
  (lines 130, 204) and builds a per-goal heuristic table `init_heuristic(...,
  goal_loc)` (lines 114-121).
- It then runs a bounded Frank-Wolfe traffic-flow pass (`frank_wolfe`, line 190;
  `update_traj`, line 178) over the assigned goals, then multi-step PIBT
  (`run_multistep_pibt_once`, line 227+).

Key point: **the planner does NOT re-pick goals.** It congestion-optimizes
*routing to whatever goals the scheduler handed it*. Frank-Wolfe can spread
*paths* but cannot change *destinations*. So if the scheduler funnels many agents
toward goals behind one chokepoint, FW + PIBT must still drive them all through
it — congestion the planner cannot dissolve because the demand (goal set) is
fixed upstream. This is the mechanism by which a congestion-blind scheduler
caps DEFAULT-planner throughput on a chokepoint map: **bad assignment manufactures
demand collisions that no downstream router can undo within budget.**

This is the crux of the paradox. Our EPIBTX flagship hits 12015 on orz because
*it* re-derives goals/horizon jointly with motion (STEP mode). The DEFAULT
planner has no such freedom — it is at the mercy of the scheduler's destination
choice. So on S-track the scheduler's congestion-blindness is fully exposed.

---

## 5. Per-tick budget at 4000 agents (verified mechanism, unmeasured magnitude)

`solve()` and `rebuild_dp()` are deadline-bounded (`get_now() >= end_time`
checks: topk_…:705, 336-340). Plan budget is 3000 ms, **shared** with the
planner. On the synchronous seed path the scheduler is handed `time_limit_ms`
and HM-sync takes half (`scheduler_dispatch.cpp:665-667`). In BACKGROUND the
worker runs off the critical path with a 1000 ms budget
(`background_time_limit_ms`, config.hpp:1315; AsyncScheduler, scheduler_dispatch
.cpp:483-487).

At N=4000 with free_robots ~thousands and free_tasks ~6000, `rebuild_dp` is
O(free_robots · free_tasks · log) sorting — it can blow the window and exit via
`exit_deadline` with stale `dp[r]` rows (the priority is "stalest dp[r] first",
topk_…:314-317). A stale/partial dp produces a worse heap matching. This *can*
degrade orz, but: (a) BG removes it from the critical path, (b) the reassign_cap
was tuned precisely to keep rebuild_dp finishing. So I rate budget-starvation a
**secondary** contributor on orz, not the primary gap driver. Confidence 6;
unmeasured. A `[sched]` log reading `rdp_exit_deadline` vs `rdp_exit_no_work`
(topk_…:353-354) on orz would settle it.

---

## 6. Ranked mechanism hypotheses (by confidence)

### H1 — Congestion-blind cost metric on a chokepoint map (confidence 9)
`get_dist` (topk_…:100-128) has **no path-overlap / congestion term**; it scores
each (r,t) independently against static `hm`. On orz's narrow corridors the
greedy heap repeatedly assigns multiple agents to tasks whose shortest paths
funnel through the same chokepoints. The DEFAULT planner (§4) cannot re-pick
goals, so Frank-Wolfe/PIBT must push all of them through, creating jams that cap
throughput. This is the dominant gap: the competitor almost certainly scores
assignments with a congestion/zone-load penalty so demand is spread across
chokepoints. **Tie:** topk_…:100-128 (no congestion), planner.cpp:114-190 (goals
fixed before FW), `CongestionGreedyScheduler` already implements exactly this
penalty (congestion_greedy_scheduler.cpp:151-206) but is **not submitted**
(config default type = TOPK_HUNGARIAN_GREEDY, config.hpp:1308).

### H2 — Hungarian disabled at N=4000 ⇒ pure greedy, no global optimization (confidence 9)
`solve():744` `n<threshold(2000)` is false on orz, so `solve_greedy_heap` runs,
never `solve_topk_hungarian`. We pay for a "Hungarian" scheduler that is plain
edge-first greedy on the one map. Edge-first greedy is myopic: early global-min
edges grab tasks, late robots get whatever's left, often far/behind chokepoints.
**Tie:** topk_…:743-750, 683-723. This is structural fact, not a guess.

### H3 — source_weight=5 over-weights proximity-to-start vs completion time (confidence 7)
`dist = 5·hm(r→wp0) + task_metric` (topk_…:117-118, config.hpp:1370). On a large
map the ×5 first segment dominates → matches "nearest robot to some task" not
"who finishes soonest," and ignores corridor cost differences between candidate
tasks. config.hpp:1321 itself notes sw=5 is a "КАТАСТРОФА" (min ratio 44 %) on
maze-B; the GREEDY default deliberately uses sw=1 (config.hpp:1328). orz with
sw=1 historically did better for plain GREEDY (improve.md:91-95: "w=2 best on
orz"). So sw=5 is likely a net negative on orz specifically. **Counter-experiment:
** A/B `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT=1` vs 5 on S-track orz.

### H4 — Reassignment churn / re-solve-from-scratch wastes the gains (confidence 6)
reassign keeps free_robots huge (§3), so every window re-greedy-matches near-
identical state; combined with congestion-blindness it can thrash agents between
corridors. #35's mere +377 over #14 (submission.md row 72) is consistent with
"reassign helps proximity a little but does not change the regime." Not a
*loss* on orz (3202 > 2825), so this is a missed-opportunity, not active harm.
**Tie:** update():402-422, prepare_robots_and_task_pool:233-287.

### H5 — Per-tick budget starvation at 4000 agents (confidence 5, unmeasured)
rebuild_dp can exit on deadline with stale dp rows (topk_…:336-340). BG +
reassign_cap were tuned to mitigate this; likely secondary. Needs a `[sched]`
log to confirm. **Tie:** topk_…:306-360.

### H6 — Endpoint/next-task placement ignored (confidence 5)
`get_dist` does not consider where a robot *ends up* after a task relative to
future task density (lookahead_k=0, config.hpp:1373; improve.md §C). On a map
with spatially clustered task generation, agents finishing deep behind a
chokepoint must traverse it again empty. Plausibly material on orz; unverified
whether orz tasks cluster. **Tie:** topk_…:106-118 (offset only used when
lookahead on, which it isn't).

---

## 7. Concrete scheduler changes that could close the orz gap

Ordered by expected impact / effort. All are single-scheduler-class changes (no
map_type dispatch — forbidden per CLAUDE.md / MEMORY).

1. **Submit / fix congestion-aware scoring (addresses H1, the big one).**
   `CongestionGreedyScheduler` already computes a zone-load penalty over each
   candidate path and re-pushes the heap as load accumulates
   (congestion_greedy_scheduler.cpp:151-206, 480-528). It is fully implemented
   and **never submitted on S-track**. Action: run it on S-track orz (and the 8-
   scenario sweep) at its default `congestion_weight=4, zone_size=16`
   (config.hpp:1343-1347), then sweep `congestion_weight ∈ {2,4,8,16}` and
   `zone_size ∈ {8,16,32}`. The zone grid (16×16 over the map) is coarse for a
   1491-wide map — orz may want a finer grid or HM-segmented path zones rather
   than the linear-interpolation `path_zones_between` approximation
   (lines 98-136), which only straight-lines between waypoints and can miss the
   actual corridor a path takes. Risk: it's an O(path_zones) factor on top of
   greedy; verify it fits the 3000 ms budget at N=4000 (run in BACKGROUND).

2. **Fold a lightweight congestion term directly into the flagship `get_dist`
   (addresses H1+H2 without a separate class).** Add
   `congestion_weight · zone_load[zone(target/path)]` to topk_…:117-118, default
   `congestion_weight=0` (no-op, reversible). This makes `solve_greedy_heap` on
   orz congestion-aware without touching the Hungarian path used by smaller maps.
   The re-push-on-stale-penalty trick from CongestionGreedy (lines 506-512) is
   needed since load changes as assignments are made.

3. **Raise `threshold` so Hungarian actually runs on orz, OR add zone-decomposed
   Hungarian (addresses H2).** threshold=2000 < 4000. Option (a): bump to e.g.
   5000 and confirm the anytime JV (topk_…:508 row-boundary deadline) keeps the
   budget — risky, full JV on 4000×6000 is heavy even anytime. Option (b)
   (improve.md §D "decomposition по зонам", not implemented): partition agents
   into spatial zones, run honest Hungarian within each zone where N_zone ≪
   threshold, in parallel. This gives near-optimal matching *and* localizes
   assignment so cross-chokepoint demand drops out naturally. Higher effort.

4. **Set `source_weight=1` for the greedy-heap regime (addresses H3).** Cheap
   A/B. The honest-makespan metric (sw=1) matches what DEFAULT scheduler uses and
   historically helped orz/warehouse (improve.md:91-95). Could be gated so small-
   N Hungarian keeps sw=5 if that's where sw=5's wins live — but that's two
   regimes of one class, allowed. Lowest effort, test first.

5. **Endpoint-aware / lookahead placement (addresses H6).** Turn on `lookahead`
   (lookahead_k>0 or lookahead_pct) so a robot's *finishing position* feeds task
   selection (topk_…:106-118, 147-217). Already implemented; sweep on orz.
   Medium confidence it helps; verify orz task spatial distribution first.

**My ranking of what to try first:** (1)/(2) congestion-aware scoring — it is the
only change that attacks the verified dominant mechanism (H1) and the
infrastructure already exists. Then (4) sw=1 as a free A/B. (3) zone-Hungarian is
the highest-ceiling but highest-effort.

---

## 8. Honest confidence / what I did NOT verify

- **Verified in code:** the threshold gate ⇒ greedy-only on orz (H1/H2); the
  cost formula has no congestion term; reassign releases tasks each tick; the
  DEFAULT planner takes goals as fixed and only routes (FW+PIBT); config defaults
  (sw=5, threshold=2000, reassign on, BG on); orz scenario params (N=4000,
  budget 3000 ms, reveal 1.5, ~97 k free cells).
- **NOT verified (inferred / unmeasured):** that free_robots ≥ 2000 *every* orz
  tick (structurally near-certain, but no `[sched]` log read); the exact
  budget-exit behavior of rebuild_dp on orz (H5); whether orz tasks cluster
  spatially (H6); the competitor's actual algorithm — I only infer "congestion-
  aware assignment" from the fact that a congestion-blind scheduler on a fixed-
  goal planner *cannot* dissolve chokepoint demand (§4). The 8892 figure from the
  prompt is not in our docs (our pinned competitor record was 7678–9479) but is
  within band and does not change any mechanism conclusion.
- **Correction to existing docs:** `greedy_vs_default_scheduler.md:124-131`
  attributes the orz loss to "weight 5 inside the Hungarian / long HM." There is
  no Hungarian on orz (N>threshold). The weight-5 effect is real but lives in the
  greedy heap. The doc's congestion intuition (§"Общий паттерн") is correct and
  is exactly H1; its mechanism attribution (Hungarian) is wrong. Recommend
  updating that section.
