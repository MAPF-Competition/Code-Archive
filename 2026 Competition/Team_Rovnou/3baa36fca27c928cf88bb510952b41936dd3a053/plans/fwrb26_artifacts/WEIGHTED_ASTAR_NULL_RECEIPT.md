# Weighted-A* on orz FW — NULL receipt (documented dead-end)

Status: measured NULL. Not shipped. Preserved as a dead-end per the campaign
discipline ("kill is a receipt, not a failure").

## Goal and hypothesis

Target: 2x orz throughput on remote. Hypothesis chain (from the C0a/C0b/diagnosis
receipts): orz FW A* expands ~22k nodes/search -> FW is deadline-truncated at
~100 of 1200 agents/window -> the flow field is built from ~8% of the fleet ->
a cheaper A* would let FW route the full fleet -> fuller field -> more tasks
(ms-cap -16%, NMS +81% support field-quality -> throughput).

Mechanism: **weighted A*** (`f = g + w*h`, `w>1`, knob `LORR_FW_HWEIGHT` in
hundredths, default 100 = identity). Inflating the exact distance heuristic
makes the search greedier toward the goal, pruning the congestion-detour fan.
Built in an isolated worktree (flow/search held by a concurrent session);
`h_weight.h` + `h_weight_test.cpp` + two `search.cpp` insertions preserved as
`weighted_astar_*.txt` / `weighted_astar_search.patch`.

## Implementation notes

- A real bug was found and fixed: inflated h is *inconsistent*, so a closed node
  can be re-reached with lower f, tripping astar's re-expansion assertion
  (search.cpp exit 134). Fix: in weighted mode, do not reopen closed nodes
  (bounded-suboptimal without reopening); keep the assertion for the baseline
  (w=100), which must never re-expand.

## Measured effect

Expansion cut (orz, local, steady-state) — the mechanism works:

| weight | exp/search | agents routed / window |
|---|---:|---:|
| 100 (baseline) | 19,474 | 140 |
| 200 | 16,390 (-16%) | 172 |
| 500 | 12,017 (-38%) | 156 |
| 1000 | 6,997 (-64%) | 248 |

Throughput (box, isolated dir, orz 1000t, sequential, ABBA with A/A baseline pairs):

| seed | baseline (A/A) | w=500 | w=1000 |
|---|---|---:|---:|
| 3 | 415, 409 | 413 | 411 |
| 5 | 411, 409 | 416 | 416 |

Baseline mean **411**, A/A spread 409-415 (6 tasks ~ 1.5%). w=500 mean 414.5
(+0.85%), w=1000 mean 413.5 (+0.6%) -- **both inside the A/A noise floor. NULL.**

## Conclusion (the reframe)

Routing ~1.8x more agents/window with zero throughput change is decisive:
**orz throughput is limited by FW path QUALITY (congestion avoidance), not by how
many agents FW routes.** Weighted A* trades quality for coverage (direct paths
add congestion), so the fuller field and the worse paths cancel. This reconciles
the ms-cap -16% receipt: truncating FW hurts congestion-avoidance *quality*, not
merely agent count.

## Implications for the 2x target

The lever must improve congestion-avoiding path quality at equal-or-more
coverage. Two candidates, both outside weighted A*:

1. A heuristic exact for the *flow-augmented* cost. A per-goal reverse-Dijkstra
   on the live flow graph is exact but (a) goes stale as FW updates flow within
   the pass and (b) is >= the cost of the current A* (Dijkstra over ~96k cells >
   a 22k-expansion A*), so it is not a speed win. Not pursued.
2. A precomputed static congestion field (the NMS orz +81% mechanism). This is
   the field-bake path; a separate concurrent workstream is already exploring
   static-field bakes (which measured HARMFUL on random/room). Not duplicated
   here to avoid collision.

Weighted distance-A* is closed as a dead-end for orz throughput.
