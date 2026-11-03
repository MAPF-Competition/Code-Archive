# The priced route — the diagnosis was RIGHT, and it still does not pay

## What was built

The reference planner's actual mechanism, ported faithfully: a **per-robot priced route search**.
The flow reduces over the **full routes in flight** (`default_planner/flow.cpp:46-53`), not over the
four staged actions atlas's field price uses; the searcher's **own traffic is subtracted**
(`planner.cpp:175`); and the price enters the **edge cost**, not merely the pop order — the
reference's relaxation rule uses it too (`search_node.h:106`), so it decides the path.

The port into atlas's `(cell, orientation)` state space is lossless: the reference keys flow by the
**cell delta** (`utils.cpp:7-11`), never by orientation, so a FORWARD edge prices with the flow on
its direction and CR/CCR change no cell, deposit no flow and pay nothing — exactly as the reference,
which does not model rotation at all.

Contract (`oriented_astar_test`, 129 checks): λ=0 reproduces the unpriced route **byte for byte**; a
priced route **leaves** an oncoming corridor that the unpriced route drives straight down; and
subtracting a robot's own route reproduces the world in which it was never there.

## It engages exactly where it should, and nowhere else

| map | `route_price_builds` | `route_priced_searches` |
|---|---|---|
| orz | 38 | **13,840** |
| ironmini | 38 | **3,204** |
| fulfill / room / random / maze | **0** | **0** |

Zero on the small maps is **correct by construction**, not a null: those maps have an exact goal
field, so the route block never runs. The route price is a big-map mechanism and it says so.

## THE 2x2 — and the diagnosis was right

`../route_supply_kill/` established that supplying MORE of atlas's big-map routes lowers throughput
**monotonically**, and argued the cause: those routes are **plain shortest paths**, so 3,600 robots
handed one all take the same corridor. That is a claim about the ROUTE, and it predicts that a
**priced** route should not suffer the same fate.

| | price OFF | price ON |
|---|---|---|
| **orz**, supply base | 1114 | 1118 |
| **orz**, supply HIGH | **1029** (the harm) | **1127 — the harm is GONE** |
| **ironmini**, supply base | 684 | 663 |
| **ironmini**, supply HIGH | 366 | **192 — worse** |

**On orz the prediction holds exactly.** Raising route supply cost 85 tasks with unpriced routes and
costs **nothing** with priced ones. The mechanism behind the route-supply kill is confirmed: it was
the shortest path, not the supply.

## And it still does not pay

**Net throughput on the big maps: nothing.** orz 1114 → 1127 is inside the single-run noise floor
(an inert knob moved fulfill 6.3%). ironmini gets *worse*.

The reason is measured, not guessed: **a priced A\* is more expensive.** Under flow the heuristic
lower-bounds only the unit part of the cost, so the search expands broadly — and `served_pct` falls
with the price on:

| map | served (supply HIGH, unpriced) | served (supply HIGH, **priced**) |
|---|---|---|
| orz | 8.90% | **7.18%** |
| ironmini | 3.66% | **2.38%** |

So the price buys a better route and pays for it in routes not computed at all. On ironmini — 3.44M
cells, the largest map — that trade is ruinous.

## Verdict

**The priced route ships nothing, and it closes the big-map axis.** The route-supply kill's diagnosis
is CONFIRMED (unpriced shortest paths were the harm), the fix works exactly as specified, and the
throughput is still zero, because the search cost eats the gain.

And the big maps were never where the gap is: against dp_fork, **ironmini is 0.91x — atlas already
WINS** — and orz is 1.28x, while **fulfill is 1.65x and room 1.56x**. Those have an exact field, use
no routes at all, and are where the FIELD price is worth **+37.9% on room** (8/8 seeds, p = .0078,
`../price_predicate/`).

**The lever is the price. The place is the field, and the small maps. The route was the wrong end.**

⚠ Single runs, not paired ABBA. Nothing is claimed as an effect here; a KILL is claimed, and the bar
for a kill is that no dose and no map points the other way — which none does.

## Reproduce
```
bash atlas/tools/remote_sweep.sh rp8   3000 LORR_CONTROLLER=atlas LORR_ATLAS_ROUTE_PRICE=8
bash atlas/tools/remote_sweep.sh rp_hi 3000 LORR_CONTROLLER=atlas LORR_ATLAS_ROUTE_PRICE=8 LORR_ATLAS_PHASES=1,8,1,1,1
```
