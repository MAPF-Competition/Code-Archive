# The liveness failure is the LARGE-MAP SWITCH. The correlation is perfect.

Derived from the 160 committed arm logs in `../p4d_v2/logs/`. No new runs; the answer was already
in the evidence.

## The named gate, against the map size

`GATE_no_progress (<= 0.10)` — the share of with-errand robots stuck **300 ticks** without a motion.

| instance | free+wall cells | exact field? | `no_route` | `no_progress` | gate |
|---|---|---|---|---|---|
| ironmini | 3,441,600 | **NO** | **0.189** | 0.249 | **FAIL** |
| orz | 978,096 | **NO** | **0.117** | 0.330 | **FAIL** |
| orz_lo | 978,096 | **NO** | **0.045** | 0.125 | **FAIL** |
| bos | 65,536 | yes | 0.000 | 0.038 | PASS |
| fulfill | 70,000 | yes | 0.010 | 0.004 | PASS |
| room | 4,096 | yes | 0.000 | 0.007 | PASS |
| random | 4,096 | yes | 0.000 | 0.003 | PASS |
| maze | 1,024 | yes | 0.000 | 0.027 | PASS |

**Every map with an exact goal-distance field passes. Every map without one fails. There is no
exception, and the split is not close.**

## The mechanism

`GoalDistance::exact()` is false above `kLargeMapCells = 250,000` (`atlas/joint/goal_distance.h`).
Above that line:

* the exact per-goal distance field is never built,
* PIBT cannot rank cells by it and falls back to the **route guide** — a per-robot oriented A*,
* and that A* is **deadline-bounded**, so most robots do not get one.

The bill was already measured (`../m0cut_v2/`, axis 2): on orz, 18,870 route lookups over the run,
**99.8% of them cache MISSES**, 677 million A* expansions, 90 seconds of route search. Seventeen
robots per window get a route, out of 3,600.

`no_route` — the M0 class for "it has an errand and the planner had no route or potential for it" —
is **4.5% to 18.9%** on exactly those three instances, and **0.0% to 1.0%** on every other one.

**A robot with no route does not move.** It is not outranked, not blocked, not contended: it has
nowhere to go. Twelve to thirty-three percent of the with-errand fleet then sits motionless for 300
ticks, and the fleet's own gate says so on every run this campaign has made.

## Why this is the node, and P4d is not

atlas loses orz 0.76x and is weakest exactly where the field is absent. **P4d wins +1.97% on orz —
and it cannot do better, because ranking cannot help a robot that has no route.** No priority, no
backstop, no order will move a robot with nowhere to go. Every mechanism this campaign has tried on
the large maps has been aimed downstream of the actual failure.

The M0 waterfall said it plainly and nobody read it either: `no_route` is **10.8% on orz and 16.1%
on ironmini**, against ~0% everywhere else.

## What it does NOT explain

`GATE_starved (<= 0.25)` fails on five instances including room (0.437), random_hi (0.610), maze_hi
(0.650) and fulfill (0.307) — all of which have an exact field and pass the no_progress gate. That
is a SECOND, separate liveness defect: robots that have a route and an errand and still hold an
empty queue. Its origin is decomposed in `../m0_starve/` (67% of it is the order's own cut) and its
recoverable ceiling was measured at +0.3% to +7.6%.

Two defects, two owners. This one — the large-map route supply — is the larger, and it is
unaddressed.
