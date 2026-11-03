# P4a -- ONE-WAY LANES. Sanctioned verdict.

Run `./verify.sh`. It regenerates every number below from the raw artifacts and REFUSES if any
assertion fails. Nothing here is quoted; it is all recomputed.

## The claim

On a **warehouse-class map** -- one whose free space is mostly one-wide aisle, in a corridor
system PROVED strongly connected under a short-return alternating orientation -- making the
aisles one-way, and baking that into the global distance field, is worth **2.51x**.

## REVALIDATED on the corrected binary

The first verdict was measured on a field that could return TENTATIVE distances: distance()
answered from a weighted field the moment a cell was DISCOVERED, and in a Dijkstra a cell is
settled only when it is POPPED. That is fixed (d3454fa), the algorithm therefore CHANGED, and the
old six seeds no longer describe this binary. Re-run, and the effect is statistically the same:

    OLD (lying field)      mean(A-B) = -428.67  sd 11.59  CI [-440.83, -416.50]  2.51x
    NEW (settled field)    mean(A-B) = -422.50  sd 18.05  CI [-441.45, -403.55]  2.48x

The csv below is the NEW one. And on the 3000-tick registry sweep the effect on fulfill went
1737 -> 3106 (+78.8%), up from +71.6%: a field that no longer lies ranks better.

## The verdict (`lorrh ab`, warehouse, 6 seeds, ABBA-paired)

    arm A = LORR_ATLAS_LANES=0   (forced off)
    arm B = LORR_ATLAS_LANES=2   (the pinned value)
    both --expect verified at the banner; ONE binary; same instance, map, tasks, agents, seed.

    seed    A     B     A-B
       1  291   688   -397
       2  285   704   -419
       3  276   719   -443
       4  284   712   -428
       5  305   713   -408
       6  275   715   -440

    n=6   mean(A-B) = -422.50   sd = 18.05
    95% CI [-441.45, -403.55]   sign-test p = 0.0312
    VERDICT: A < B, significant at 95%. B beats A on 6/6 seeds. B/A = 2.48x.

## What the arms actually were (from the binary's own banner, not from what was asked for)

    A: atlas_lanes=0 lanes_pin=0 lane_cells=27151/70000 lane_ok=1 lane_alt=1
    B: atlas_lanes=2 lanes_pin=1 lane_cells=27151/70000 lane_ok=1 lane_alt=1

`lane_alt=1` names the arm: the ALTERNATING orientation, the one that proved. It is not Robbins'
DFS orientation, which is also strongly connected and which measured **470 -> 186** on this map.
An arm you cannot name in the log is an arm you cannot claim a number for.

## The clock -- and this is the gate that caught the FIRST version of this result

    lanes OFF:  busy_after_deadline=0   latency_ms_max=172
    lanes ON:   busy_after_deadline=14  latency_ms_max=1733    <- REFUSED. Budget is 1000ms.

The lane-weighted distance field was a Dijkstra running on a LINEAR SCAN for its minimum plus an
erase from the middle of a deque: O(n^2). It crossed the hard deadline 14 times in 291 cycles and
peaked at 73% over budget. The +63.6% first reported for this mechanism was part-funded with time
the evaluation host does not give you.

Fixed with a DIAL frontier -- edge costs are 1 or 1+penalty, small bounded integers, so O(1) push
and O(1) pop with no comparisons:

    latency_ms_max 1733 -> 257     busy_after_deadline 14 -> 0     and the effect got BIGGER.

## Off its map class it is a PROVED no-op, not merely a harmless one

The pin declines every other registered map (`lane_cells=0`), so the two arms are byte-identical
there and `compare.sh` reports them as A/A. That is the mechanism gating itself, verified.

    maze  ironmini  random  orz  room     -- all lane_cells=0, all A/A

## The noise floor, free, from those same A/A rows

Identical config, same seed, same binary -- and the counts still move, because a deadline-bounded
anytime planner does an amount of work that depends on the wall clock:

    maze 0.0%   ironmini 0.9%   random 1.8%   orz 2.0%   room 17.9%

**Room's noise floor is 18%.** Any single-seed screen on room is worthless, and the "+23.3%" once
reported for it was inside the noise either way.

## What this does NOT claim

* Nothing about maps outside the warehouse class. The pin declines them and they are unmeasured.
* Nothing about hidden maps beyond this: the pin asks whether the map IS an aisle system (a
  proved alternating corridor system covering >= 1/5 of the free space), not whether it is one of
  ours. A hidden warehouse should qualify; a hidden anything-else should not.
