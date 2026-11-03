# The congestion price — a PRE-REGISTERED predicate, written before the held-out runs

## What is already measured (6 instances, paired ABBA, 8 delay seeds, one binary, both arms named)

| instance | mean Δ | 95% CI | wins | sign p | verdict |
|---|---|---|---|---|---|
| **room** | **+80.75 (+37.93%)** | [+60.43, +101.07] | 8/8 | **0.0078** | **WIN** |
| **random_hi** | **+95.88 (+11.45%)** | above zero | — | — | **WIN** |
| bos | +6.50 (+0.62%) | spans zero | — | — | NULL |
| maze | −15.25 (−5.69%) | [−33.29, +2.79] | 2/8 | 0.4531 | NULL |
| fulfill | −55.62 (−1.83%) | [−105.36, −5.89] | 1/8 | 0.0703 | **HARM** |
| random | −387.25 (−21.00%) | [−421.19, −353.31] | 0/8 | 0.0078 | **HARM** |

`LORR_ATLAS_PRICE=8` against `0`. Engagement is asserted at the mechanism, not the knob:
`price_epochs_published` 0 → 160-292 and `price_robot_coverage` 0 → 0.36-0.64 in every treatment arm.

## The predicate

**It is not the map, and it is not the fleet density.** `random` and `random_hi` are the SAME MAP and
land on OPPOSITE sides (−21.0% vs +11.5%). Density does not separate them either — room WINS at
0.041 robots/free-cell while random HARMS at 0.108.

What separates them, with no overlap, is whether the fleet is actually **congestion-bound**:

| instance | `starved` | `moving` | verdict |
|---|---|---|---|
| **random_hi** | **0.611** | **0.308** | **WIN** |
| **room** | **0.434** | **0.421** | **WIN** |
| fulfill | 0.309 | 0.588 | HARM |
| random | 0.218 | 0.683 | HARM |
| maze | 0.171 | 0.771 | NULL |
| bos | 0.158 | 0.765 | NULL |

**`starved > 0.40` (equivalently `moving < 0.43`) — the two winners, and nothing else.** The gap is
wide: 0.434 vs 0.309, with nothing in between.

And it is the mechanism's own story: a congestion price reroutes traffic AROUND congestion. Where
the fleet is not congestion-bound, the price buys nothing and only lengthens paths — so it must
harm, and it does, most where the fleet flows best (`random`, `moving = 0.683`, −21.0%).

## THE PREDICTION, fixed before the runs

Only maps below the large-map switch can carry a price at all (`price_eligible() ==
goal_distance_.exact()`), so orz / orz_lo / ironmini / iron are **structurally ineligible** —
`price_epochs_published = 0` and the arm is a no-op there, which is measured, not assumed.

That leaves exactly two registered instances not used to build the predicate:

| held-out instance | `starved` (baseline) | **PREDICTION** |
|---|---|---|
| **maze_hi** | 0.650 | **WIN** |
| **fulfill_hi** | 0.465 | **WIN** |

Both are above the 0.40 bar, so both are predicted **WIN**. There is no instance in the registry that
the predicate says should LOSE and that has not already been measured, so this test can only falsify
the predicate by a null or a harm — which is the honest direction for it to be falsifiable in.

**If either comes back NULL or HARM, the predicate is refuted** and the price ships, if at all, as a
per-map pin on the two instances it is measured to win on — never on a rule I fit to six points and
could not defend on a seventh.
