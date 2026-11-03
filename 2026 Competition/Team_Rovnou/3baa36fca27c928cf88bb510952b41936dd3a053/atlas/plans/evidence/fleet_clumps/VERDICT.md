# The fleet CLUMPS — and the concentration ratio equals the waiting ratio

## Why this was observed instead of reasoned

Six mechanism guesses in a row have now been refuted on `fulfill` (route supply, priced routes,
`guide_all`, route quality, plan retention, rotation). Every axis is measured and capped, and yet
dp_fork is **70.5% productive** on the same map with the same 2,500 robots while atlas is **44.8%**,
and its fleet waits **16.5%** where atlas's waits **38.4%**.

So the seventh guess was not made. Both fleets were **watched**.

## The observation

Cell occupancy in **robot-ticks**, reconstructed with `tick_ledger.replay_positions` — the walker the
ledger already validates against the run's own waypoint events (**14032/14032, 100%**) — and not with
a parser written for the occasion. A first attempt *was* written for the occasion, produced "1,675
cells used" on a 38,643-cell map, and was thrown away: **a number I could not compute is not a
number.**

| | dp_fork | atlas |
|---|---|---|
| robot-ticks reconstructed | 7,502,500 | 7,502,500 (of 7.5M — the walk closes) |
| **cells the fleet ever stood on** | 38,632 | **38,339 — 0.99x** |
| **the busiest 1% of cells absorb** | **4.61%** | **10.87% — 2.36x** |
| **Gini of cell occupancy** | **0.460** | **0.678** |

**Both fleets use the whole map.** Atlas is not confined, not lost, not short of space: it stands on
**99%** as many distinct cells as the reference does.

**It just piles onto the busy ones 2.36x harder.**

## And the ratio is the answer

| | ratio, atlas : dp_fork |
|---|---|
| concentration in the busiest 1% of cells | **2.36x** |
| **ACTIVE_WAIT** (has an errand, cannot move) | **2.33x** (38.4% / 16.5%) |

**2.36 and 2.33.** The fleet blocks itself in exact proportion to how much it clumps.

**Atlas's robots are not waiting because the order is strict, or because their routes are bad, or
because the planner is slow. They are waiting because they are all trying to be in the same places at
the same time.** That is a single sentence, it is measured, and it is the first thing in this campaign
that *explains* the fulfill gap rather than merely partitioning it.

## What it indicts

The mechanism against clumping is the **congestion price**, and on `fulfill` the price is worth
+1.62%. That is not nothing, and it is nowhere near 2.36x.

The reference's flow field is a reduction over every robot's **FULL trajectory, start to goal**
(`default_planner/flow.cpp:46-53`). Atlas's field price is a reduction over the **staged motions the
executor is holding** — about four actions, **twelve ticks** of lookahead
(`controller_runtime.cpp:1335-1362`).

**Twelve ticks cannot see a jam form.** A price built from a twelve-tick peek can only charge for
congestion that already exists; the reference charges for congestion its fleet is *about to create*.

Atlas already reduces over the full routes — `route_usage_`, built for the priced route search
(`0235f78`). But that price is consumed only by the ROUTE search, and on `fulfill` the route block
never runs at all (the map has an exact field). **The long-horizon flow exists in the binary and does
not reach the decision that matters.** That is the next node, and unlike the last six it is aimed at
a mechanism the measurement actually named.

## THE FIX WAS BUILT, AND ITS ENGAGEMENT ASSERT FAILED

`LORR_ATLAS_PRICE_ROUTES` makes the field price reduce over **full routes** (descended free from the
exact field) instead of the twelve-tick staged peek. Single-run screen on fulfill:

| arm | **busiest 1% absorb** | Gini | tasks |
|---|---|---|---|
| **dp_fork** (the target) | **4.61%** | 0.460 | 4926 |
| atlas baseline | 10.87% | 0.678 | 2920 |
| price, twelve-tick peek | 10.62% | 0.679 | 2962 |
| **price, FULL ROUTES** | **10.28%** | 0.660 | **3184** |

**Tasks went +9.0%. The fleet did not spread.** 10.87% → 10.28% closes **0.6 of the 6.3-point gap** —
under a tenth. And `price_route_epochs = 1`: on fulfill the mechanism ran **once in the whole run**.

**So the +9% is not claimable.** It is a single run, the noise floor on a single run is ~6% (an inert
knob moved fulfill 6.3%), and *the quantity the mechanism claims to move barely moved*. A number that
big, next to an engagement that small, is a coincidence until proven otherwise.

## And the failure is the finding

**Atlas's price lives in a per-GOAL field. Every robot heading to goal G descends the SAME field —
so every robot heading to G takes the SAME PATH.**

That is not a tuning problem. **A shared field cannot spread a fleet**, no matter how cleverly it is
priced, because the thing being shared *is* the decision. The reference gives every robot its **own**
trajectory — priced against the flow, with **its own traffic subtracted** — and a robot's PIBT then
descends a field built around *that robot's* route (`get_dist_2_path`). Same idea, per-robot.

## ⛔ AND MY EXPLANATION OF `guide_all` WAS WRONG TOO — measured, not argued

I wrote that route-following *could* spread the fleet but that "PIBT's pushing fights the route." That
is a story. Here is the measurement:

| arm | **busiest 1% absorb** | Gini | tasks |
|---|---|---|---|
| dp_fork | **4.61%** | 0.460 | 4926 |
| atlas baseline | 10.87% | 0.678 | 2920 |
| **`guide_all`, unpriced** | **12.03%** | 0.846 | 472 |
| **`guide_all` + PRICED route** | **12.60%** | 0.788 | 1091 |

**Route-following makes the fleet MORE concentrated, not less — and pricing the route makes it worse
still.** It never spread anything. My explanation was refuted by the quantity it was invented to
explain.

## What actually prevents the fleet from spreading: the fleet all reads the SAME STALE FLOW

Every robot's route search reads **one immutable snapshot**. So every robot sees the *same* congested
corridor, and every robot flees into the *same* empty one. That is a **Jacobi oscillation**, and it is
exactly what the numbers show — concentration going **up** when the price is added, because the price
tells the whole fleet the same lie at the same time.

The reference's Frank-Wolfe is **Gauss-Seidel**: `remove_traj(a)` → search → `add_traj(a)`, agent by
agent (`default_planner/flow.cpp:117-132`), so **agent i+1 sees agent i's NEW trajectory**. Each robot
best-responds to a world that already contains every robot decided before it. That is what produces an
equilibrium instead of a stampede — and this repository already knew it: *"Jacobi-FW is worse than
Gauss-Seidel in quality, 4 of 4."*

**Atlas chose the immutable snapshot for parallel safety, and that choice is what stops its fleet from
spreading.** The snapshot is not a detail of the price; it *is* the reason the price cannot work.

⚠ The FIELD price must stay immutable — the goal fields hold a pointer to it, and a price that changes
under them scores a robot's five candidates in two different worlds. But the **route** price is a
different object with a different consumer: it is read by a per-robot search and immediately consumed.
**A mutable, Gauss-Seidel route flow is safe there, and it is the reference's actual algorithm.**

## ⛔ GAUSS-SEIDEL WAS BUILT. IT DID NOT SPREAD THE FLEET EITHER.

`LiveFlow` + `LORR_ATLAS_ROUTE_GS`: remove my route from the world, best-respond, put the new one
back — the reference's `remove_traj → astar → add_traj`, robot by robot. **`gs_sweeps = 336,261`.**
Fully engaged.

| arm | **busiest 1% absorb** | Gini | tasks |
|---|---|---|---|
| dp_fork | **4.61%** | 0.460 | 4926 |
| atlas baseline | 10.87% | 0.678 | 2920 |
| priced route (Jacobi snapshot) | 12.60% | 0.788 | 1091 |
| **priced route + GAUSS-SEIDEL** | **12.63%** | 0.842 | **500** |

**12.60% → 12.63%. Nothing moved.** The mechanism ran 336,261 times and the quantity it exists to
move did not budge.

## And the unit test had already said why

The contract written for this node **failed first**, and the failure is the fact:

```
head_on = (flow[u][d] + 1) * flow[v][opposite(d)]
```

**Two robots going the SAME WAY have no oncoming traffic, so `head_on` is ZERO.** The reference means
this — *"a busy one-way lane is not a problem; a contested two-way corridor is."* The only term that
can separate same-direction robots is `crowd = vertex_flow(v) / 2`, **integer division**. One robot
ahead of you, going your way, costs **nothing**: `1/2 == 0`.

On `fulfill`, every robot heading to a goal flows the **same way**. **The dominant term is
structurally zero, and the only live one was deliberately halved because it once collapsed a fleet.**

**So the reference's price cannot spread same-direction traffic either — and yet the reference's fleet
IS spread (4.61%). The price is not what spreads it.**

## ⚠ AND THAT INDICTS MY OWN FINDING

"The fleet blocks itself in proportion to how much it clumps" — **2.36x and 2.33x** — is a
**correlation, and I asserted a direction of causation it does not support.**

A blocked robot **stays where it is**. Blocked robots **accumulate at the chokepoint**. So a fleet
that waits more will *measure* as more concentrated **whether or not the concentration caused
anything**. The two ratios matching is exactly what you would see if **waiting causes clumping**,
which is the reverse of what I claimed.

**Three mechanisms aimed squarely at the concentration — a longer-horizon field price, a per-robot
priced route, and a Gauss-Seidel sweep — all engaged, and none moved it.** That is what you would
expect if concentration is an **effect**.

## ✅ AND THE CAUSATION IS SETTLED — by cutting the run in time

The direction of causation was not knowable from the ratio. It **is** knowable from the clock. Cell
concentration, **by episode phase**:

| phase (ticks) | dp_fork | atlas | atlas / dp_fork |
|---|---|---|---|
| **0 – 300** | 8.27% | **7.03%** | **0.85x — atlas is LESS concentrated** |
| 300 – 900 | 6.63% | 9.62% | 1.45x |
| 900 – 1800 | 5.11% | 11.22% | 2.20x |
| **1800 – 3000** | **4.40%** | **12.96%** | **2.94x** |

**Atlas STARTS BETTER THAN THE REFERENCE and diverges monotonically.** Its plan does not concentrate
the fleet — at the beginning it concentrates it *less* than dp_fork's does. The clumping **accumulates**.

And read dp_fork's column: **its concentration FALLS** across the run, 8.27% → 4.40%. **The reference's
fleet spreads itself out as it goes. Atlas's piles itself up.**

**So concentration is an EFFECT, and I had it backwards.** My original claim — *"the fleet blocks
itself in proportion to how much it clumps"* — is now not merely unsupported but **refuted**: at tick
300 atlas is the *less* clumped of the two and is already losing.

## The disease has a name, and it is not the one any of the last eight nodes attacked

**Atlas cannot DISSOLVE a jam once it forms. The reference can.**

Every mechanism this campaign has built — the congestion price, the priced route, the longer horizon,
Gauss-Seidel, the route supply — is a mechanism for **AVOIDING** congestion. Not one of them dissolves
it. And avoidance is measurably not the problem: **atlas avoids congestion better than the reference
does for the first 300 ticks**, and then loses, monotonically, for the remaining 2,700.

That is the open node, and for the first time in this file it is not a guess: it is the one thing the
time-sliced data says, and it says it on every phase boundary.

## Reproduce
```
python3 - <<'EOF'
# tick_ledger.replay_positions over both runs' actualPaths; count robot-ticks per cell.
# The walk must close to ~7.5M robot-ticks or the numbers are refused.
EOF
```
