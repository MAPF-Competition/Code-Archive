# The large-map route supply — KILLED, with a ceiling. And it tells us where the lever really is.

## What the ledger said

The named liveness gates fail on exactly the maps with no exact distance field, and on those maps
PIBT ranks its candidate cells against the **Manhattan bound** — a heuristic that cannot see a wall
— for 24.2% of every ranking on orz and 46.7% on ironmini. `iron`'s shipped baseline has
`no_progress = 0.731` against a bar of 0.10: **73% of the robots that have an errand have not moved
in 300 ticks.**

So I split "no route" into the two causes that demand opposite fixes (`[ATLAS:ROUTESUPPLY]`, both
ledgers gated in `run_instance.sh`):

| | orz | ironmini |
|---|---|---|
| `demand` (robot-windows needing a route) | 259,915 | 251,800 |
| **`cut`** — the deadline never reached the robot | **96.48%** | **98.62%** |
| **`failed`** — the search ran and did not come back | **0.00%** | **0.00%** |
| `served` | 3.52% | 1.38% |
| `d2p_dry` — the guide's shared BFS ceiling ran out | **0.00%** | **0.00%** |

Three things at once: **the search is not broken** (everything that ran, succeeded); **my own budget
hypothesis is refuted** (the d2p ceiling never binds, on any map); and the supply is cut by
`Tier::RefreshHeads` ending at cumulative 4/12 — **one third of the budget** — while the window then
finishes at **394ms of 1000ms** and leaves 605ms nobody spends (`util_mean` 0.395 on orz, 0.219 on
fulfill).

The route supply was not starved of **time**. It was starved of **permission**.

## The knob that proved it — after it proved something else first

`LORR_ATLAS_PHASES` sets the five tier weights. First run: the banner said
`atlas_phases=1,8,1,1,1` and **served_pct went 3.51% → 3.50%**. Nothing moved.

`planner_deadline_now()` re-anchors the planner's tier partition at its own entry, and built that
`Deadline` **without the weights** — silently reverting to the defaults. Every
`may_start(Tier::RefreshHeads)` in the route loops is answered by *that* object. The knob reached the
binary, printed itself in the banner, and never reached a decision. **The fourth no-op knob in this
campaign, and the fourth time what caught it was asserting the quantity the mechanism MOVES rather
than the knob's arrival.** Every `Deadline` the bridge builds now goes through one door.

## And then the mechanism engaged, and the answer was NO

| map | arm | `served_pct` | `util_mean` | **tasks** |
|---|---|---|---|---|
| **orz** | `1,3,3,2,3` (shipped) | 3.51% | 0.394 | **1114** |
| | `1,8,3,2,3` | 5.85% | 0.587 | 1032 |
| | `1,8,1,1,1` | 8.90% | 0.803 | **1029** |
| **ironmini** | `1,3,3,2,3` (shipped) | 1.41% | 0.441 | **684** |
| | `1,8,3,2,3` | 2.57% | 0.642 | 596 |
| | `1,8,1,1,1` | 3.66% | 0.844 | **366** |

Monotone, both maps, dose-responsive: **more route supply, fewer tasks.** `busy_after_deadline = 0`
throughout — nothing was bought with time the evaluation host will not give.

## The one confound, removed

That loop serves **two** populations out of one budget: robots with **no path** (supply) and robots
that **already have one** (refresh). More window time buys more of *both*, and the two demand
opposite conclusions. `LORR_ATLAS_SUPPLY_ONLY` makes the loop refresh **nobody**:

| map | arm | supply_only | `served_pct` | **tasks** |
|---|---|---|---|---|
| **orz** | shipped | off | 3.51% | **1114** |
| | supply-only, extended | **on** | **8.92%** | **998** |
| **ironmini** | shipped | off | 1.41% | **684** |
| | supply-only, extended | **on** | **3.24%** | **338** |

**With churn eliminated, more supply still loses — by the same margin.** ironmini still halves.

## Verdict: the SUPPLY axis is dead, and it names the real one

**Route supply (quantity) does not ship, and cannot.** Supplying 2.5x more routes costs throughput
monotonically on both maps where routes are the robot's only wall-aware distance.

Which says something much sharper than "this did not work": **on a large map, a robot with one of
atlas's routes does WORSE than a robot navigating blind on the Manhattan bound.** The route is
actively harmful. There is only one way that happens — atlas's big-map route is a **plain shortest
path**. Hand every robot in a 3,600-robot fleet the shortest path and they all take the same
corridor. Blind greedy at least spreads out.

The reference planner's route A* is not a shortest path: its OPEN comparator is
`op_flow + all_vertex_flow + f` (`default_planner/search_node.h:111-134`) — **it prices congestion
into the route**. That is the mechanism, it is already named in this repository's memory as the
reason P3 was reopened, and it is the next node.

Two other things this measurement retires:

* **The exact-field switch is not the defect.** The reference's own `is_large_map` is **90,000
  cells** (`default_planner/utils.cpp:121`) — *lower* than atlas's 250,000. It builds no per-goal
  field on orz or iron either, and it also falls back to Manhattan for a robot with no route
  (`pibt.cpp:23`). Atlas already has the same lazy multi-source BFS from the robot's own route.
  "Build a distance field" was never the answer.
* **The big maps are not where the gap is.** Against dp_fork on the same instances: ironmini
  **0.91x** (atlas *wins*), orz 1.28x, maze 1.09x — while **fulfill is 1.65x and room 1.56x**, and
  those have an exact field and use no routes at all.

## Reproduce

```
bash atlas/tools/remote_sweep.sh phasebase 3000 LORR_CONTROLLER=atlas
bash atlas/tools/remote_sweep.sh phase8b   3000 LORR_CONTROLLER=atlas LORR_ATLAS_PHASES=1,8,1,1,1
bash atlas/tools/remote_sweep.sh sup_time  3000 LORR_CONTROLLER=atlas LORR_ATLAS_SUPPLY_ONLY=1 LORR_ATLAS_PHASES=1,8,1,1,1
bash atlas/plans/evidence/route_supply_kill/verify.sh
```

**These are single runs, not paired ABBA.** The inert control proves the noise floor is not zero:
`fulfill` swung 2920 → 3105 (+6.3%) under a knob its planner never even reads. So the orz numbers
(−10%) are directional, and the claim rests on **ironmini (−51%), the monotone dose-response across
three levels, and its survival with churn removed** — not on any single pair. A mechanism worth
shipping would not need a paired test to be visible here; this one is being killed, and the bar for
killing is that every dose points the same way.
