# M0-cut v2 -- the causal ledger, and what it says about P1

`bash verify.sh` re-derives everything below from the six raw logs. Nothing here is typed from
memory.

## What was wrong with v1, and why it mattered

v1 counted cut **robot-windows**; `order_cut` counts cut **motions** (`cut += have - k`). The two
were compared anyway. Closure was 52-74% -- a third to a half of every cut went unattributed, and
every share quoted from it was a share of the wrong denominator. It also booked a chain at its
DIRECT blocker rather than its root (so a supply failure two links away never reached the supply
bucket), classified BEFORE the committed floor (so motions the floor retains were counted as lost),
and called CONTENDED "unrecoverable by P1" -- which mistook mutual exclusion, which P1 cannot fix,
for re-search, which is all P1 was ever about.

**P1 was refused on those shares.** A decomposition that does not close cannot refuse a node.

## The ledger now closes

`eq3=1 residue=0 unknown=0` on all six maps: in MOTIONS, after the committed floor, every chain
booked at its ROOT.

| map | order_cut | OVERSUP | CONTEND | NOSUPPLY | TURNROOT | HELDROOT | retainable |
|---|---|---|---|---|---|---|---|
| fulfill | 529,474 | 33.6% | 58.9% | 5.5% | 1.7% | 0.3% | 100% |
| random | 76,217 | 42.1% | 51.5% | 4.9% | 0.9% | 0.5% | 100% |
| maze | 6,165 | 55.6% | 41.2% | 1.6% | 0.6% | 0.9% | 100% |
| room | 33,923 | 34.4% | 51.0% | 10.7% | 2.2% | 1.7% | 100% |
| orz | 618,116 | 40.7% | 53.0% | 3.4% | 2.5% | 0.4% | 100% |
| ironmini | 335,958 | 96.3% | 3.5% | 0.2% | 0.0% | 0.0% | 100% |

**OVERSUPPLY (34-96%) was never headroom.** Nothing blocked those motions. The queue was simply
longer than the window can run, and they are cut here precisely so they are not staged, stalled for
24 ticks and then destroyed. That is the design, and it is the majority of `order_cut` -- which
retroactively explains why "order_cut is 19-41% of everything published" always sounded like an
opportunity and never behaved like one.

**CONTENDED (41-59%, all but ironmini) is the largest bucket that is about robots at all, and its
root MOVED.** The robot ahead went; this one still could not enter, because a third robot held a
prior claim on the cell. That is a capacity limit of a shared cell, not a planning failure, and no
plan-retention mechanism gives those motions back.

Everything a route or plan mechanism could actually attack -- NOSUPPLY + TURNROOT + HELDROOT -- is
**0.3% to 14.4%** of the cut, and under 8% on four of the six maps.

## Axis 2, and the ceiling on P1

**Every cut motion is still a legal walk next window (retainable = 100%, everywhere).** So legality
is not the constraint. "The suffix is still valid" proves nothing on its own; the question is only
what KEEPING it would SAVE. What P1 saves is the SEARCH -- so the search was priced.

**On four of six maps there is no per-robot route search at all.** The route/guide layer is gated on
`params_.guide_everywhere || !goal_distance_.exact()` (controller_runtime.cpp:933). Below the
large-map switch the field is exact, PIBT ranks cells straight off it, and no route is ever
searched. P1 has nothing to save there -- structurally, not cheaply.

*(The first version of this measurement reported a clean 0.00% miss rate on all six maps. It was
sitting below `if (!seed_reads_head) { ...; continue; }`, and with PIBT on -- every shipped arm --
the planner never reaches that line. A 0.00% from a probe that never ran is not a null; it is
nothing. All four route call sites are billed now, and the four zeros above are asserted by
`verify.sh` as STRUCTURAL, against the engagement of the two non-zeros.)*

**On orz and ironmini, the route layer exists, and the cut robots' share of it is the ceiling:**

| map | cut-robot lookups | miss rate | their re-search | total route search | **P1 ceiling** |
|---|---|---|---|---|---|
| orz | 1,662 | 99.8% | 19.4 s | 90.4 s | **21%** |
| ironmini | 804 | 100.0% | 26.3 s | 113.4 s | **23%** |

And that ceiling is not collectable, for two reasons already in the record:

1. **Most of those searches fire because the ERRAND CHANGED** (`route_guide_.path_goal(r) !=
   errand_cell`). A suffix retained across a window is worthless the moment the robot is sent
   somewhere else.
2. **The rest is the rotating refresh loop, and skipping it is an experiment already run.** The
   comment at controller_runtime.cpp:940 records it: installing a route on errand-change and never
   touching it again sent robots down paths computed windows ago, straight into jams they could
   have flowed around -- **random 944 -> 564**. "A stale guide is worse than no guide." P1 is that
   experiment, wearing the name of a cache.

## Verdict

**P1: KILL, with a ceiling.** Not "blocked", not "refused on an invalid gate". Its currency is zero
on the four maps with an exact field, and on the two without one its entire ceiling is 21-23% of a
route-search budget it can only claim by re-running a refuted arm.

**NEXT NODE: route-shape.** The ledger nominates it. CONTENDED is the dominant real bucket on five
of six maps, and it is robots queueing for one cell that another robot holds a prior claim on.
Route-shape is the only lever that reduces how many robots want that cell -- and it is the lever
already measured winning: P4a lanes, +148% on fulfill, on exactly this mechanism.

The joint planner is not nominated: PIBT already resolves these conflicts, and it cannot create
capacity in a cell that is full.
