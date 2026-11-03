# Review — Scheduler algorithmic-improvement ideas (`ideas-algo.md`)

Reviewer lens: verify every claim against the actual code (`topk_hungarian_greedy_scheduler.{cpp,hpp}`,
`scheduler_dispatch.cpp`, `config.{hpp,cpp}`, `heuristic_matrix.{hpp,cpp}`, `graph.cpp`,
`motion_metrics.cpp`) and the raw loop CSVs. Numbers re-derived, not trusted from prose.

**Verdict summary**: the analyst's data work is unusually accurate — every headline number I
re-computed matched to ≤0.1% (the +5.62% aggregate, the per-group splits, the room-A collapse, the
queue/offset deltas, the baseline congestion/idle/service numbers). The mechanism analysis (§0.1) is
exact. Two findings need correction: **A5's verification metric is dead (reassignment_rate ≡ 0 in
every build, with a known root cause)**, and that same root cause **partially undercuts A5's premise**.
A3 and A1 are solid; A2's "base=1 never swept" is verified true.

---

## Finding-by-finding

### 1. "A claim wastes the claimed task for one full scheduler tick" — **CONFIRMED** (importance 4)

Traced end-to-end and every line cite is accurate:
- `solve()` fallback loop `cpp:711-720`: `if (r < is_lookahead.size() && is_lookahead[r]) continue;` — lookahead robots are skipped in the free-task mop-up, and the `while (... task_to_robot[*it] != kNoRobot) ++it;` skips any task already claimed.
- `cpp:727-732`: after `validate()`, every `lookahead_pool` robot has `desires[r] = robots[r].task_id` restored.
- `get_schedule()` `cpp:738-740` returns `desires` only; `task_to_robot` is private scratch, never read by the dispatch.
- `schedule_impl` `dispatch.cpp:399-408`: writes back only entries where `input_task_id != output_task_id`.

Net: a claimed task ends the tick with `task_to_robot[t]=r` (a busy robot) but `desires[r]` pointing
elsewhere, so **no free robot gets `t` this tick**. The "hard claim for one tick" framing is precisely
correct, and it is genuinely the load-bearing argument for the margin gate (A1) and the high-pct
collapse. This is the strongest, most-verified finding in the doc.

### 2. A1 — margin-gated claim — **CONFIRMED** (importance 4)

- No `claim_margin` field exists anywhere (`config.hpp:606-644` struct, `config.cpp:349-356` env parse) — A1 is genuinely unimplemented, so the `margin=0 ⇒ byte-identical` reversibility claim is honest.
- High-pct collapse number is **exact**: `lookahead_highpct_freetasks.csv` room-A pct0→pct100 = **1424 → 1125** (analyst wrote 1424→1125). Monotone decline 1424→1477→1378→1411→1336→1322→1268→1216→1125 across pct{0,30..100}.
- Release path (`task_to_robot[t]=kNoRobot` then a short greedy re-pass before the `cpp:727` restore) is feasible in ~30 lines; the existing fallback guard at `cpp:711-720` already enforces no-double-assign, and `validate()` (`cpp:245-258`) will catch a mistake under `ENABLE_ASSERT`.

Caveat the analyst already flags and I endorse: the expected "+1-3% over pct=20" is a hypothesis, not
data — must clear the 3-run-median bar (§8). Importance 4 (top idea, mechanism-grounded, but unproven).

### 3. congestion_share is structural ~0.93 — **CONFIRMED** (importance 3)

`baseline_9sched_fulfillA.csv`, verified cell-by-cell:

| sched | finished | idle_share | congestion_share | service_ticks |
|---|--:|--:|--:|--:|
| DEFAULT | 9792 | 0.3817 | 0.9483 | 4918.3 |
| GREEDY | 9585 | 0.0086 | 0.9303 | 4430.7 |
| TOPK_HUNGARIAN_GREEDY | 9835 | 0.0085 | 0.9308 | 4389.8 |
| HUNGARIAN_GREEDY | 9565 | 0.0085 | 0.9312 | 4426.5 |
| LNS / LNS2 | 9502 / 9392 | 0.0083 / 0.0084 | 0.9307 / 0.9316 | 4416.7 / 4412.7 |

Analyst's rounded 0.948/0.930/0.931/0.931 and idle 0.008→0.382 are correct. The service-ticks win
channel is also verified from `lookahead_confirm_medians.csv` (medians of 3): rand-A 1735→1636,
rand-C 1191→1112, tunnel-16 625→518 — all exact. The conclusion "stop targeting congestion_share from
the scheduler cost; the lever is service_ticks (latency) or free-agent rebalancing (A6)" is sound.
Note this is a single-run baseline table (test id 0..8), but the ~0.93 clustering is so tight across
9 schedulers it is clearly structural, not noise.

### 4. A3 — direction-0 lookahead head bug — **CONFIRMED** (importance 3)

Real modeling bug, verified at three levels:
1. `cpp:169`: `lookahead_source_node[r] = get_graph().get_node(Position(endpoint_cell, 0))` — direction hardcoded 0. (Same dir-0 hardcode also at `cpp:215` in `preclaim_queue_chains`, and at `cpp:149/413` for the *task-internal* waypoint metric — those last two are arguably a separate instance of the same pattern.)
2. `Graph::get_node(pos,dir)` indexes `pos_to_node[pos][dir]` (`graph.cpp:182-186`) — direction-encoded node.
3. `HeuristicMatrix::build_row` runs a **multi-source BFS seeded from all 4 orientations of the *source*** (`heuristic_matrix.cpp:867-868, 881-882, 922-923`), and rows store per-(source-node) distances. So the distance from a dir-0 node genuinely differs from the true arrival-direction node by up to the rotation cost. The head systematically assumes "finishes facing dir 0".

Important refinement to the analyst's fix: `HM.get(source_node, target_pos)` already takes the
**min over the 4 orientations of the *target*** (confirmed by the ALT-kind comment at
`heuristic_matrix.hpp:200-202` describing the shared Precomputed/Lazy semantics). The bias is only on
the **source** side. So the proposed `min over 4 source dirs` fix is the right and admissible repair
(lower bound on true cost). Magnitude is small per claim (a rotation is a few ticks vs HM 50-200 on
rand), so its standalone throughput effect is genuinely uncertain (analyst's conf-6 on independent
movement is right) — its real value is sharpening the A1 margin comparison. Bundle with A1.

### 5. queue_depth≥2 and offset_weight>1 net-negative — **CONFIRMED** (importance 2)

Every delta re-computed from the raw CSVs (sum of finished over all 29 scenarios, vs the depth-1 /
ow-1 baseline within the same file):

- `queue_depth_x_pct.csv`: p10_d2 **−2.8%**, p10_d3 **−7.1%**, p20_d2 **−2.3%**, p20_d3 **−8.2%** — **exact** match to the analyst.
- `offset_weight_sweep.csv`: ow2 **−3.8%**, ow4 **−2.0%**, ow8 **−3.1%** — **exact** match.

The nuance (ow>1 helps maze/room, kills rand) is also verified per-scenario:
maze-A ow2/4/8 = +0.8/+3.3/+3.5%, maze-B = +14.3/+5.8/+14.0%, room-A = +1.5/+3.8/+2.3%, but
rand-A = −4.6/−1.4/−7.2%, rand-C = −9.2/−1.1/−6.4%. So the analyst's "viable only as a RANDOM_ONLY-gated
negative term" reading is data-backed. One caveat the analyst should have flagged: `offset_weight_sweep.csv`
is a **single run** (one row per scenario×ow), so maze-B's +14% is inside the maze-A/B+room-A/B+rand-A/B/C/D variance band (§8) —
the *direction* is consistent but the *magnitude* on maze-A/B+room-A/B+rand-A/B/C/D/maze is not trustworthy from this file.

### 6. A4 — regret-ordered claim selection (RMCA) — **CONFIRMED (literature) / CORRECTED nuance** (importance 2)

The literature citation is fine and the idea is coherent. **One correction**: the analyst's caveat that
"our per-tick match is already globally optimal on the sparse matrix" is **overstated**. The Hungarian is
run **anytime** with a deadline (`cpp:588-589`, `LORR_SCHED_ANYTIME_HUNGARIAN` default ON), and on budget
overrun it breaks at a row boundary and dumps the rest to **greedy fallback** (`cpp:621-638`). On large/
cold-start ticks (all-free cold start is explicitly called out in `hpp:170-172` as "perelетает бюджет на
~2с") the match is **not** globally optimal — it is Hungarian-on-completed-rows + greedy. That actually
*strengthens* A4 slightly (there is real sub-optimality to attack on the big ticks where it matters), but
the framing should be corrected. Still correctly conf-low; require 3-run median (the ~1% claim is inside
noise).

### 7. A5 — port stability_bonus — **CORRECTED** (importance 2, downgraded)

Two parts:

**(a) Premise — partially CONFIRMED:** `stability_bonus` exists for `HungarianGreedyConfig`
(`config.hpp:580-597`, env `LORR_HUNGARIAN_GREEDY_STABILITY_BONUS` at `config.cpp:348`) and is **absent**
from `TopkHungarianGreedyConfig` (`config.hpp:606-644`; no stability env in `config.cpp:349-356`).
maze-B as biggest driver (+17.9%) with flat service_ticks (785→788) is **exact** from
`lookahead_confirm_medians.csv`. So "maze-B win is churn-not-latency" is well-supported.

**(b) Verification metric — REFUTED:** the analyst says "confirm via `scheduler.reassignment_rate`".
**That metric is identically 0.0000 in every row of all 9 CSVs.** Root cause (verified, and independently
documented by the sibling `integration.md` §3.1–3.2): `motion_metrics.cpp:402` computes it as
`reassign_direct / real_assignments` from the post-hoc `actualSchedule` (real→real transition with no idle
gap, `cpp:310-329`), but `prepare_robots_and_task_pool` (`dispatch.cpp:228-242`) **unconditionally
re-marks every task in `curr_task_schedule` as `is_taken=true` and pins `agent_assigned`** before the
matcher runs. So no in-flight task is ever preempted → reassignment_rate is structurally zero. **A5 cannot
be validated with this metric** as written.

**(c) Deeper problem the analyst MISSED — the pin also undercuts the stability_bonus itself:** the bonus
fires for the pair `(r, t)` where `t == robots[r].task_id`. But a robot that *holds* a task has that task
pinned `is_taken=true` (`dispatch.cpp:228-242`), so `t` is **not** in `free_tasks` and **not** a column
in the matrix. The only robots in the matcher are (i) genuinely free robots whose `robots[r].task_id` is
the `no_task_sentinel` (`dispatch.cpp:220`), for whom there is *no previous desire to stabilize*, and
(ii) lookahead robots (whose claimed task is exactly what A5's own adversarial note says to *exclude*).
So among free robots the stability_bonus has almost nothing to bite on in this build — the churn it would
fix has already been emergently eliminated by the pin. **This is the load-bearing objection to A5** and
the analyst did not surface it. Net: A5 as framed is unlikely to do anything; if maze-B churn is real it
lives at the *executor/TPG* level or in the lookahead-claim handoff, not in free-robot reassignment.
Downgraded to importance 2, and the verification plan must change (measure maze-B churn directly, not via
the dead metric).

### 8. Single-run maze-A/B+room-A/B+rand-A/B/C/D variance ±15% — **CONFIRMED** (importance 3)

Verified: `lookahead_highpct_freetasks.csv` rand-C ranges **11683 (pct0) ↔ 13676 (pct100)** and
rand-D 8368↔9132 with no monotone trend; `queue_depth_x_pct` pct10_d1 total **43510 > pct20_d1 42667**
while `lookahead_adaptive_pct_freetasks` pct10 total **41881 < pct20 45146** — the two single-run sweeps
genuinely disagree on the pct10-vs-pct20 direction. The headline +5.6% used 3-run medians
(`lookahead_confirm_medians.csv`, `dummy_rep ∈ {1,2,3}` = the 3 repetitions) — I re-derived the aggregate
as **+5.62%** (pct0 40548 → pct20 42825 summed median-finished over 29 scenarios), with **simple +0.60%,
tunel +5.99%, maze-A/B+room-A/B+rand-A/B/C/D +5.69%, all positive** — matching the task's headline exactly. This methodology bar is
correct and should gate A1/A4/A8.

---

## Additional findings the analyst MISSED (algo lens)

### M1 — The `is_taken` pin makes the whole reassignment policy dead, which constrains the *design space* (importance 3)
Beyond breaking A5's metric (above), the pin at `dispatch.cpp:228-242` means **the scheduler never
preempts an in-flight assignment** — `free_tasks` only ever contains truly-unowned tasks (plus the rare
`idx_next_loc==0 && far` task, which the data says is ~never). Algorithmic consequence: any idea framed as
"reassign a busy robot to a better task" (a chunk of the RMCA/2024-winner literature) is **architecturally
inert here** — only the lookahead *claim* mechanism (which does NOT write back) can influence busy robots.
This is exactly why lookahead is the only working lever and why A1 (gate the claim) is the right next step
rather than "enable reassignment". Worth stating explicitly so future ideas don't propose dead designs.
(Note: `LORR_SCHEDULER_ENABLE_REASSIGN` is ON by default per `CMakeLists.txt:312`, so the Manhattan≤2
branch *compiles in* — but is overwritten by the pin. The flag is misleading.)

### M2 — A3-class dir-0 bug is broader than the head (importance 2)
The same dir-0 hardcode appears in **three** places, not one: the lookahead head (`cpp:169`), the
queue-chain re-seed (`cpp:215`), and — more interestingly — the **multi-waypoint task metric**
(`cpp:149` in `build_lookahead_pool` remaining-path, and `cpp:413` in `update()`'s `task_metric`). The
latter two compute intra-task waypoint-to-waypoint distance from `Position(prev_wp, 0)`, i.e. they assume
the robot arrives at each waypoint facing dir 0. This biases the *remaining-path ranking* (which busy
robots are "soonest to finish") and the *task cost*, not just the head. If A3 is implemented as a
`min-over-4-dirs` helper, it should be applied at all four sites for consistency. Affects the lookahead
candidate selection directly, so it is more than cosmetic.

### M3 — A2's `clamp(k_max)` vs `base=1` are NOT equivalent and should both be tried (importance 2)
The analyst presents `base=1` (K = pct%·free_robots) and `clamp(eff_K, k_min, k_max)` as two routes to the
same fulfill fix. They differ: `base=1` makes K scale with the *current free-slot count* (`free_robots.size()`
read at `cpp:124-127`, before lookahead robots are appended at `cpp:179` — ordering verified, the analyst's
adversarial note §"A2 base switch" is correct), which is ~40-50 on fulfill *and* on maze-A/B+room-A/B+rand-A/B/C/D; a `k_max` clamp
on the `free_tasks` base caps fulfill but leaves maze-A/B+room-A/B+rand-A/B/C/D's small-base behavior unchanged. On the confirmed
winner, maze-A/B+room-A/B+rand-A/B/C/D free_tasks is ~50-200 so pct20 → K=10-40 there, whereas base=1 → K≈8-10 — i.e. **base=1 would
shrink K on the maze-A/B+room-A/B+rand-A/B/C/D maps that drive the +5.6%**, risking the cross-map win. The clamp preserves maze-A/B+room-A/B+rand-A/B/C/D and
only caps fulfill. So `base=1` is *not* obviously safe for cross-map; the analyst's conf-7 on "base=1 lifts
cross-map" is too high — it may *lower* it. Recommend: sweep both independently, do not assume equivalence.
(`base=1` is verified never-swept: no CSV planner-type label contains `lookahead_base`.)

---

## Ranking after review

| # | idea | verdict | importance | note |
|---|---|---|--:|---|
| 1 | one-tick claim cost (mechanism) | confirmed | 4 | bedrock; verified end-to-end |
| A1 | margin-gated claim | confirmed (unproven upside) | 4 | top pick; needs 3-run median |
| A3 | dir-0 head bug | confirmed (real bug) | 3 | bundle w/ A1; fix all 3 sites (M2) |
| 3 | congestion structural | confirmed | 3 | sets the objective = service_ticks |
| 8 | variance bar | confirmed | 3 | gates A1/A4/A8 |
| A2 | adaptive pct / cap | confirmed; conf-corrected | 3 | clamp ≠ base=1 (M3); cap safer |
| 5 | queue/offset rejected | confirmed | 2 | offset only RANDOM_ONLY-gated |
| A4 | regret ordering | lit; "optimal" overstated | 2 | anytime+greedy ⇒ not always optimal |
| A5 | stability_bonus | corrected (premise undercut) | 2 | pin kills the metric AND the lever |
| M1 | pin ⇒ reassignment dead | new | 3 | constrains design space |

## Recommended sequence (revised)
1. **A3 (all 4 sites) + A1**, single bench `pct=20 × margin{0,10,20,50}`, dir-correct head on. Highest-confidence push past +5.6%.
2. **A2 as a `k_max` clamp on the free_tasks base** (the safe cap) — and **separately** the `base=1` sweep (zero code) but treat it as *possibly cross-map-negative* (M3), not a free win.
3. Skip A5 unless maze-B churn is first measured by a *live* signal (the reassignment_rate metric is dead, M1); deprioritize.
4. A4 after A1 (3-run median only).
5. A6 = research track (unchanged).
