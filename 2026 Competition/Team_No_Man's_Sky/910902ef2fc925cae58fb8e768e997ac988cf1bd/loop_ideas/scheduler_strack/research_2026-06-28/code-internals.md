# S-track scheduler — deep code-internals analysis (2026-06-28)

Lens: heavy end-to-end read of the scheduler family. Every claim below is tied to a
function body I opened this pass (file:line). Where I infer rather than verify, I say so.
Goal: find concrete algorithmic weaknesses + improvements implementable inside
`DpScheduler` / `TopkHungarianGreedyScheduler`, plus flag any correctness smells.

Files read end-to-end this pass:
- `solution/src/scheduler/dp_scheduler.{hpp,cpp}` (base pipeline)
- `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.{hpp,cpp}` (flagship)
- `solution/src/scheduler/greedy/greedy_scheduler.cpp`, `greedy/multi_task_greedy_scheduler.cpp`
- `solution/src/scheduler/lns/lns_scheduler.hpp`
- `solution/src/scheduler/scheduler_dispatch.cpp` (reassign / BACKGROUND / apply)
- `default_planner/scheduler.cpp` (stock baseline)
- `solution/src/utils/config.hpp` (defaults, lines 1092-1276, 1970-2140)
- `solution/src/environment/dynamic_heuristic_matrix.hpp`, `movement_heatmap.hpp`
- `solution/src/executor/executor_dispatch.cpp` (heatmap collector) + git history of deleted
  `congestion_greedy_scheduler.cpp` (commit 6a3c778)

---

## 0. The exact algorithm of the flagship in the greedy-regime (big maps)

On the big S-track maps (orz N=4000, fulfill-B N=5000, fulfill-A/C + iron N=10000, bos N=2000)
the flagship `solve()` takes the `else` branch:

`topk_hungarian_greedy_scheduler.cpp:911-918`
```cpp
const uint32_t n = static_cast<uint32_t>(free_robots.size());
if (n > 0 && n < threshold) {           // threshold = 2000 (config.hpp:2057)
    topk_.mode_used = 1;
    solve_topk_hungarian(end_time);
} else {
    topk_.mode_used = 0;
    solve_greedy_heap(end_time);         // ← big maps land here
}
```

`solve_greedy_heap` (`:664-730`) is an **edge-first global min-heap**:
1. push `(heap_key(r,0), r, 0)` for every free robot (`:705-710`),
2. pop global-min, if its task is still free → `add(r,task)`, else advance that robot's dp
   pointer and re-push (`:712-729`).

The cost driving `dp[r]` is `get_dist` (`:90-111`), in the greedy-regime (lookahead off,
stability_bonus 0, congestion inactive) exactly:
```
dist(r,t) = source_weight · hm(robots[r].node → task_target[t]) + task_metric[t]
          = 5 · hm(r→wp0) + Σ_{i>0} hm(wp_{i-1}→wp_i)
```
`source_weight=5` (config.hpp:2056); `task_metric[t]` precomputed in `update()` (`:425-445`).
`dp[r]` is built once by `rebuild_dp` (`dp_scheduler.cpp:107-116`, `row[i]={get_dist(r,t),t}`,
sorted) and **never re-priced inside solve** — so the heap optimizes a frozen, congestion-blind,
per-pair-isolated table.

NB — nuance the prior docs got slightly wrong: bos N=2000 is **not** always greedy-heap. The
gate is `n < 2000`; bos is greedy-heap only on a tick where all ~2000 are free (cold start /
mass-free). In steady state with most agents busy, `free_robots` on bos can be < 2000 → bos
*does* hit `solve_topk_hungarian` some ticks. The hard greedy-only maps are orz/fulfill/iron
(N≥4000). bos sits on the boundary (this is consistent with bos being our one clear win).

---

## 1. Verified weaknesses of the greedy-regime, ranked

### W1 — `source_weight=5` is the wrong regime for the greedy heap on big maps (HIGH confidence)
`get_dist` multiplies ONLY the robot→wp0 leg by `sw` (`:101-102`). At `sw=5` on a large map the
first leg (hundreds of cells) dominates `task_metric`, so the global min-heap matches
"who is nearest to *some* pickup", not "who finishes the whole errand soonest". The stock
scheduler uses the honest makespan with `sw=1` (`default_planner/scheduler.cpp:69-72`:
`dist += get_h(c_loc,loc)` chained, no source weighting). config.hpp's own greedy comment
calls sw=5 a "КАТАСТРОФА" (min ratio 44% on maze-B, line 2012) and the GREEDY default is
sw=1 (line 2019). We picked sw=5 because it was best on the *Hungarian-regime* 8-scenario
sweep — but the big maps never run Hungarian. **This is the cheapest, highest-confidence
recovery for the fulfill-A/C regression vs stock (we lose −0.116 / −0.054).** Fully reversible:
a separate `greedy_source_weight` field consulted only in the `n≥threshold` branch (or in
`get_dist` when `mode_used==0`), default = current 5, large-regime sweep {1,2,3}. Small maps
(Hungarian) keep sw=5 untouched → no risk to rand/room/maze. This is N-regime gating of one
class, explicitly allowed.

### W2 — Cost is congestion-blind AND the heap is congestion-blind within a tick (HIGH confidence, the big prize)
Two distinct blindnesses, both real:
- **cross-pair**: every (r,t) is scored in isolation against static `hm` (`get_dist :90-111`);
  no path-overlap / corridor-load term.
- **same-tick self-induced funneling**: `solve_greedy_heap` assigns from the *frozen* `dp`. If
  200 robots' cheapest task funnels through one chokepoint, all 200 get sent there because each
  individual pick looks cheap; the heap never sees the jam it is creating
  (`large_map_congestion_dispersion.md:36-45`, verified against `:664-730` — dp is read, never
  re-priced mid-solve). The stock DEFAULT planner takes `goal_locations.front()` as a FIXED goal
  and only congestion-*routes* (FW+PIBT, `default_planner/planner.cpp:130,204`) — it cannot
  re-pick destinations, so a funneled assignment manufactures demand the router cannot dissolve.
  This is the orz paradox: stock 2947 ≈ us 2825, competitor 8586.

There are TWO infrastructures for this in-tree, and the distinction is decisive on S-track:
- (a) **scheduler-DHM** (`dhm_lambda>0`, `recompute_congestion :160-229`, `dyn_or_hm :130-138`):
  a congestion-weighted Dijkstra field built from `MovementHeatmap`. **It is a no-op on S-track**
  — see the BLOCKER in §3. Cross-tick history, fed by the heatmap.
- (b) **within-solve zone-load dispersion** (the deleted `CongestionGreedyScheduler` mechanism):
  same-tick, stamps `zone_load[z]` along each assigned path and lazily re-prices the heap. **Does
  NOT need the heatmap** — it is self-contained in one solve. This one *can* work on S-track. It
  was deleted (commit 6a3c778) as buggy because `path_zones_between` used a straight-line
  Bresenham interpolation (git 6a3c778~1, `:85-112`) that crosses zones the agent never enters on
  wall-heavy maps (orz corridors / warehouse shelves). The fix is to walk the **real** route
  (descend the HM gradient from robot→wp0) instead of a straight line. This is the single
  highest-ceiling S-track-viable congestion idea and the distinguishing insight vs the dead-end.

### W3 — Edge-first greedy is myopic; regret order is implemented but unmeasured (MEDIUM)
Plain edge-first greedy lets early global-min edges grab tasks; a robot with one good task and
many bad ones can have its good task stolen by a robot for which it's interchangeable. The
flagship already has `greedy_regret_order` (config.hpp:2081, default 0; `heap_key :693-701`):
key = `kRegretKeyMax - (dp[r][index+1] - dp[r][index])` so high-regret robots are served first,
single-option robots (last index) get key 0 (served first). It's RMCA-style and is the most-cited
guess for what the 2024 winner ("GRAND") does. **Never benched on S-track.** O(1) per pop (dp is
pre-sorted). Cheap, reversible, default-off → a clean A/B on orz/fulfill/iron.

### W4 — `task_metric` uses dir=0 source approximation in the inter-waypoint chain (LOW-MED)
`update()` builds `task_metric[t]` as `Σ dyn_or_hm(get_node(Position(src,0)), dst)`
(`:434-441`) — it hardcodes orientation 0 at each intermediate waypoint. HM is multi-source over
all 4 orientations; dir=0 is a systematic bias in the inter-leg cost (also flagged for the
lookahead head/waypoint paths at `:117` `hm_from_cell` which *does* min over 4 dirs — so the
helper exists but `build_task_caches` doesn't use it). Small per-task bias, but it tilts which
task looks cheapest on multi-stop warehouse errands. A `min-over-4-dirs` in the chain is a tiny,
near-byte-identical correctness fix; bundling it with W1/W2 sharpens their signal.

### W5 — `refine` (bounded LNS) is implemented, default-off, unmeasured on S-track (MEDIUM)
`refine()` (`:736-892`) is a real local search: top-K-worst assigned free robots, REPLACEMENT
(r1: t1→t') and 2-opt SWAP (r1↔r2) over `dp[r1]` top-k_topk candidates, strictly SUM-decreasing,
bounded by `refine_iters`/`refine_k` (config.hpp:2077, both 0 = off). LNS beats TOPK on maze-B
+12% historically. This recovers some LNS quality without swapping the flagship. But note it
optimizes raw SUM — which on big maps is exactly the congestion-blind objective; refine on a
SUM objective will not disperse traffic (it'll just shave total distance). Lower-priority than
W1/W2/W3; useful mostly on medium-N maps (room/maze) where it can run to local opt in budget.

### W6 — dp[r] sorts ALL free_tasks per free robot (scalability, fulfill-B)
`rebuild_dp_row_default` (`dp_scheduler.cpp:107-116`) builds and sorts a row over **all**
free_tasks for every free robot. On fulfill (|free_tasks| up to ~15-25k, pool=1.5·N) this is
`n_free · |free_tasks| · log` work; under a tight budget rebuild_dp exits on deadline with stale
rows (`dp_scheduler.cpp:157-169`, oldest-first), degrading the heap. The flagship's K=100 only
prunes *inside* solve_topk_hungarian (`:557-570`) — the greedy-heap path consumes the full
sorted row. A spatial candidate cap (keep K-nearest tasks per robot before sort, via a coarse
zone bucket) is pure speed/robustness, top-K unchanged. Defensive; helps fulfill-B headroom.

---

## 2. The dead Hungarian path — is raising threshold worth it?

On orz/fulfill/iron the JV Hungarian (`hungarian_min_sum :471-539`, `solve_topk_hungarian
:542-661`) never runs (n≥2000). Raising `threshold` is **not** the answer:
- the JV inner loop is `O(n·m'·(n+m'))` with `m' = |union top-K|` ≤ n·k (`:499-528`); at
  n=4000,k=100 that's tens of thousands of columns → the anytime cutoff (`:485-489`, row-boundary
  deadline every 8 rows) trips early and rows i..n fall to greedy fallback (`:637-660`). So a
  higher threshold buys a *partly-greedy* result at much higher cost. Verified by reading the
  double-loop; matches `03_warehouse_gap.md:104-110`.
- **Better**: a *zone-decomposed* Hungarian — partition free robots+tasks into spatial cells
  with N_zone ≪ threshold, run honest JV per zone in parallel. This both gives near-optimal local
  matching AND localizes assignment so cross-chokepoint demand drops out naturally (a structural
  congestion benefit, unlike global JV). Higher effort, no impl exists. Medium-high ceiling.
  Risk: zone boundaries can split a robot from its best task; needs a halo / boundary-task share.

---

## 3. CRITICAL S-track constraint — the movement_heatmap is empty on S-track (NEW, code-verified)

The DHM congestion field is fed exclusively by `MovementHeatmap`, which is populated only by:
- `collect_movement_heatmap_from_execution(env)` — defined in **our** `executor_dispatch.cpp:437`
  and called from **our** `Executor::next_command` (`executor_dispatch.cpp:4347`), and
- the EPIBTX planner's `epibtx_solve.cpp:355-392`.

On the S-track the eval forces the **stock `src/Executor.cpp`** (which has ZERO heatmap/straple
references — verified by grep) and the **stock planner** (not EPIBTX). Neither ever calls the
collector. Therefore `get_movement_heatmap()` stays empty → `recompute_congestion` builds a
Dijkstra field with `penalty = round(λ·norm(0)·scale) = 0` everywhere → **DHM ≡ plain HM, a
no-op, for any `dhm_lambda`** on S-track. The whole `dhm_*` knob set (config.hpp:2069-2074) and
the `dyn_or_hm` branch (`:130-138`) cannot help on S-track as currently wired.

Implication: **any DHM/heatmap-based congestion idea is blocked on S-track** unless we add an
S-track-internal congestion signal that does NOT depend on our executor/planner. Two clean
sources that ARE available on S-track:
1. the **within-solve zone_load** (W2b) — self-contained, no heatmap needed; or
2. a **scheduler-side congestion estimate** built from the assignment itself: stamp the planned
   robot→wp0→…→back routes of all *currently-assigned* tasks into a per-cell/zone load array
   inside `update()` (we have all assignments + HM), then feed that into either a DHM recompute
   or directly into `get_dist`. This re-creates a congestion field from the schedule, not from
   execution telemetry — so it works on S-track. (Confidence 7 it's buildable cheaply; the load
   model is exactly the deleted scheduler's `zone_load`, just stamped from the global assignment
   at update-time rather than incrementally in solve.)

This is the most important code-level finding of this pass: it explains why "just turn on DHM"
would silently do nothing on S-track, and it redirects the congestion effort to the
heatmap-free zone-load route.

---

## 4. BACKGROUND + reassign on the stock planner — keep OFF for S-track (verified)

kDefaults ship `mode=BACKGROUND` (config.hpp:2005) + `enable_reassign=true` (`:2126`) +
`bg_reassign_guard=6` + `reassign_cap=3000`. The apply path (`scheduler_dispatch.cpp:699-841`)
is a careful two-pass delta-apply: pass 1 pins must-keep tasks (opened, or all-if-reassign-off,
or within about-to-open guard), pass 2 applies only the worker's conscious changes
(`latest_out != latest_in`). This is correct anti-churn plumbing, but it changes the goal set
every window. The stock planner is window-based PIBT+FW committing a multi-step rollout to the
*current* goal; goal-flapping wastes partial progress, forces PIBT re-route through the same
aisles, and staleness compounds. Result recorded in `02_s_track.md`: #35 BG+reassign regresses
on all three fulfill maps vs #14 plain TOPK_HUN under the DEFAULT planner (the +18/28/63%
breakthrough was EPIBTX synergy). So for an S-track submission the right base is
`LORR_SCHEDULER_MODE=DEFAULT LORR_SCHEDULER_REASSIGN=0`. This is config-only, not a code idea —
but every S-track A/B below must be measured against that base, not the combined-track default.

---

## 5. Stock scheduler — what we're actually beating, and a structural lever it has

`default_planner/scheduler.cpp:25-100`:
- persistent `free_agents`/`free_tasks` **across ticks** (`:33-34`),
- per free agent in hash order, pick the free task with min chained makespan (`:57-80`),
  assign, **never reassign** (`:83-87`), single-threaded, sw=1.

Key structural difference from us: the stock scheduler only ever matches *newly-freed* agents to
the *running* free-task set incrementally — it does **not** globally re-solve every tick. It is
agent-first hash-order (a de-facto randomization that accidentally spreads congestion). Our
edge-first global min-heap is a *better matcher* but a *worse disperser* — it deterministically
piles the globally-cheapest edges into the same hot region. On a chokepoint map, the stock's
hash-random tie-breaking is an accidental congestion control we removed. This argues for W2
(explicit dispersion) and W3 (regret order) over pure matcher quality, and explains why GREEDY
historically *lost* to stock on narrow maps despite better matching (04_strack_history.md:192).

---

## 6. Correctness smells / bugs found (flag separately)

- **B1 (smell, latent): `solve_greedy_heap` ASSERT 512 path under `greedy_regret_order` + queue
  preclaim.** `heap_key` is re-evaluated on pop and asserted equal (`:717`). With
  `greedy_regret_order>0`, the key depends on `dp[r][index+1]-dp[r][index]`; that's stable per
  (r,index) so the assert holds. But the queue-preclaim branch (`preclaim_queue_chains :297-324`)
  marks `task_to_robot` for reserved tasks and the greedy path skips them via `task_still_free`
  (`:673-675`) — OK. However if `greedy_regret_order` and queue_depth≥2 were ever combined, the
  regret key uses `dp[r][index+1]` which may point at a preclaimed task; the key math is still
  consistent (it's just a number), so no assert, but the *semantics* (regret vs a task that's
  already reserved) are wrong — regret should be computed against still-free options. Latent
  (both flags default-off, queue≥2 is a lab feature) but worth a guard if either ships.
- **B2 (doc drift, not a bug): `01_scheduler_inventory.md` and `strack_gap_analysis.md` say the
  flagship `get_dist` has "no congestion term" and that `CONGESTION_GREEDY` exists.** Code truth:
  (a) the flagship DOES have a congestion term via `dyn_or_hm`/`recompute_congestion` (default-off,
  and a no-op on S-track per §3); (b) `CONGESTION_GREEDY` was **deleted** (commit 6a3c778) — its
  enum/dispatch are gone from `make_scheduler` (`scheduler_dispatch.cpp:424-435`). Docs that point
  readers to "submit CONGESTION_GREEDY" are stale; the live path is the flagship's DHM (blocked)
  or a fresh zone_load port.
- **B3 (smell): `recompute_congestion` reads `task_pool[...].is_taken` to pick targets (`:185`)
  but runs in `before_solve`, BEFORE `update()` recomputes is_taken** for this tick. So the DHM
  targets are based on the *previous* tick's taken-state (the snapshot's). On S-track moot (DHM
  no-op), but if a schedule-derived congestion source is added (§3 option 2) it must stamp loads
  from the *current* assignment, computed in/after `update()`, not in `before_solve`.
- **B4 (minor): `dp_rebuild_deadline(end_time, 0)` returns `end_time`** (`dp_reuse.hpp:23-30`),
  i.e. budget 0 = unlimited, not zero. Correct per the comment, but the field name
  `persist_dp_rebuild_budget_ms=0` reads like "no time" — easy to misread. No action.

---

## 7. Ranked recommendations (implementable in DpScheduler/TopkHungarian, S-track-aware)

1. **Greedy-regime source_weight** (W1). N-regime-gated `sw` for the `mode_used==0`/`n≥threshold`
   branch, default 5, sweep {1,2,3} on fulfill-A/B/C + orz + iron. Cheapest, highest-confidence;
   directly targets the −0.116/−0.054 fulfill regressions vs stock. ~30 lines, reversible.
2. **Within-solve zone-load dispersion, real-route stamping** (W2b). Port the deleted
   `zone_load`+lazy-reprice into `solve_greedy_heap` behind `LORR_TOPK_HUNGARIAN_GREEDY_ZONE_WEIGHT`
   (default 0 = byte-identical), but replace straight-line `path_zones_between` with an HM-gradient
   walk so stamped zones follow the actual corridor. Heatmap-free → works on S-track. Biggest
   ceiling (orz + warehouse). Watch solve_ms at N=10000; cap path length / zone count.
3. **Regret-ordered greedy** (W3). Sweep the existing `greedy_regret_order` on orz/fulfill/iron.
   ~0 new code, the most-cited competitor hypothesis. Pair with #1.
4. **Schedule-derived congestion field for get_dist** (§3 option 2). Build a per-zone load array
   from all current assignments in `update()`, add `cong_w·load[zone(wp0)]` to `get_dist` (default
   0). The S-track-viable cousin of DHM; lighter than #2 (no per-pop reprice), gives global
   matching + endpoint spreading. Medium confidence, reversible.
5. **min-over-4-dirs in task_metric chain** (W4). Replace `get_node(Position(src,0))` in
   `build_task_caches`/`update` with the existing `hm_from_cell` (mins over 4 dirs). Near
   byte-identical correctness fix; bundle with #1/#4 to de-bias the cost.
6. **Bounded refine on medium-N maps** (W5). Sweep `refine_iters`/`refine_k` on room/maze under
   the stock planner; gate to small/medium N so big-map budget is untouched. Recovers LNS-style
   gains without swapping the flagship. Note: SUM objective won't disperse — value is on
   small maps only.
7. **(higher effort) zone-decomposed Hungarian for n≥threshold** (§2). Honest JV per spatial
   zone in parallel; structural congestion benefit + near-optimal local matching. No impl; biggest
   build cost. Only after #1-#4 are exhausted.

What NOT to do: do not "just enable DHM" on S-track (§3, no-op). Do not raise `threshold` to force
global Hungarian on big maps (§2, anytime-truncation + O(n³)). Do not ship BACKGROUND+reassign for
S-track (§4). Do not re-add a straight-line zone path (the exact reason CONGESTION_GREEDY was
deleted).
