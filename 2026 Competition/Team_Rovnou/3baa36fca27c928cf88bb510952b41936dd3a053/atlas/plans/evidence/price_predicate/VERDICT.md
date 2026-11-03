# The congestion price — a large lever, and a predicate that did NOT survive its own test

## The full portfolio (paired ABBA, 8 delay seeds, one binary per comparison, both arms named)

`LORR_ATLAS_PRICE=8` against the shipped `0`. Engagement asserted **at the mechanism**, never at the
knob: `price_epochs_published` 0 → 160–292 and `price_robot_coverage` 0 → 0.36–0.64 in every
treatment arm that was eligible to carry a price at all.

| instance | mean Δ | 95% CI | wins | sign p | verdict |
|---|---|---|---|---|---|
| **room** | **+80.75 (+37.93%)** | **[+60.43, +101.07]** | **8/8** | **0.0078** | **WIN** |
| **random_hi** | **+95.88 (+11.45%)** | above zero | — | — | **WIN** |
| maze_hi | +8.88 (+6.93%) | [−6.33, +24.08] | 3/8 | 1.0000 | NULL |
| bos | +6.50 (+0.62%) | spans zero | — | — | NULL |
| fulfill_hi | −12.75 (−0.42%) | [−74.32, +48.82] | 4/8 | 1.0000 | NULL |
| maze | −15.25 (−5.69%) | [−33.29, +2.79] | 2/8 | 0.4531 | NULL |
| **fulfill** | **−55.62 (−1.83%)** | **[−105.36, −5.89]** | 1/8 | 0.0703 | **HARM** |
| **random** | **−387.25 (−21.00%)** | **[−421.19, −353.31]** | **0/8** | **0.0078** | **HARM** |

`orz`, `orz_lo`, `ironmini`, `iron` are **structurally ineligible** — `price_eligible()` is
`goal_distance_.exact()`, the price lives in the distance FIELD, and there is no field above
`kLargeMapCells`. Their `price_epochs_published` is 0. That is measured, not assumed, and it is why
their arms are no-ops rather than nulls.

## THE PREDICATE IS REFUTED — 0 for 2 on its own pre-registered test

`PREREGISTRATION.md` (committed at `ee026ce`, **before** these runs) argued that the winners are the
maps where the fleet is genuinely congestion-bound, and pinned the bar at `starved > 0.40`:
`random_hi` 0.611 and `room` 0.434 on one side, everything measured on the other (≤ 0.309), with a
wide gap and nothing in between. It made one falsifiable prediction:

| held-out | `starved` | **predicted** | **measured** |
|---|---|---|---|
| **maze_hi** | 0.650 | **WIN** | **NULL** (+6.93%, CI [−6.33, +24.08]) |
| **fulfill_hi** | 0.465 | **WIN** | **NULL** (−0.42%, CI [−74.32, +48.82]) |

**Both failed.** A predicate fitted to six points explained six points and predicted neither of the
next two. It is refuted, and it is not going to be re-fitted on eight points and re-tested on the
same portfolio — that is not a predicate, that is a memory of the answers.

## What actually holds

Two things, and only these:

1. **The congestion price is a real, large, engaged lever on `room` — +37.93%, 8/8 seeds, p = .0078,
   the entire CI above zero.** `room` is the instance where atlas is furthest behind the reference
   (1.56x). This closes it to roughly 1.25x on a single knob that was already implemented and
   shipped OFF.
2. **It is genuinely harmful where the fleet already flows** — `random` −21.0% (0/8, p = .0078). Not
   noise, not a tie: every seed lost.

So the price is map-conditional with **no defensible rule** behind it. Per the standing rule
(*map-conditional knobs are pinned PER MAP, never made a global default*), it ships — if the owner
approves — as a **pin on `room` and `random_hi`**, the two instances it is *measured* to win on, and
OFF everywhere else. It does not ship on a story about congestion.

## And a warning about screens

The single-run screen said `fulfill` was **+4.3%**. The paired ABBA says **−1.83% HARM**. The
screen's noise floor is not zero — an inert knob moved `fulfill` by 6.3% in an earlier arm — and a
6-instance screen would have shipped a regression here. **Nothing ships on a screen.**

## The unified picture this completes

The price lives in the distance field. Below the large-map switch there IS a field, so the price can
reach a decision — and on the most congested map it is worth +38%. **Above the switch there is no
field, so atlas hands every robot a plain shortest path**, and `../route_supply_kill/` measured what
that costs: supplying *more* of those routes reduces throughput monotonically, because 3,600 robots
all given the shortest path all take the same corridor.

**One defect, two ends: atlas's distance function has no congestion in it.** The reference's does, on
every map — its route A\* OPEN comparator is `op_flow + all_vertex_flow + f`
(`default_planner/search_node.h:111`). The small-map end is now measured (+38% on room). The
large-map end is the open node.

## Reproduce

```
for k in room random_hi bos maze fulfill random maze_hi fulfill_hi; do
  bash atlas/tools/remote_abba.sh $k 3000 8 "" "LORR_ATLAS_PRICE=8" "atlas_price=0" "atlas_price=8"
done
bash atlas/plans/evidence/price_predicate/verify.sh
```
