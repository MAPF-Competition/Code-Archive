# The reference's PIBT input — KILLED, now including the priced variant

## What was tested

The reference's causal chain is: **flow → prices the A\* → shapes the trajectory → `dist_2_path`
turns the trajectory into a field → PIBT greedily descends THAT** (`default_planner/pibt.cpp:13-42`,
`heuristics.cpp:169-175`). PIBT never reads the flow directly; the price reaches the fleet's actions
**only** through the shape of the guide path.

Atlas now has every piece: `LORR_ATLAS_GUIDE_ALL` makes PIBT rank against the robot's own route on
**every** map (not just above the large-map switch), and `LORR_ATLAS_ROUTE_PRICE` makes that route
the **cheapest path given the traffic** rather than a shortest path. The combination had never been
run — and route-following had only ever been refuted with **unpriced** routes, six times.

## It engages, and it is a catastrophe

| map | baseline | `guide_all` | `guide_all` + priced route |
|---|---|---|---|
| **fulfill** | **2920** | **472** | **1091** |
| random | 1786 | 1541 | 1687 |
| room | 214 | 199 | 201 |
| orz | 1114 | 1083 | 1101 |
| ironmini | 684 | 687 | 654 |
| maze | 262 | 275 | 275 |

Engagement is not in doubt: on fulfill, `guide_rankings` = **2,794,216** and
`route_priced_searches` = **315,322`. The mechanism ran, on every robot, every window.

The price **helps** — 472 → 1091 — which is consistent with everything else measured here: an
unpriced shortest path is worse than no route at all. But it recovers only a third of what
field-descent gives for free. **fulfill loses 63% of its throughput.**

## ⛔ WHY — AND MY FIRST ANSWER WAS WRONG

I wrote that atlas's PIBT has **pushing**, that ranking against a route drags a pushed robot back onto
it, and that it therefore "fights the push instead of absorbing it." That was a story, and the
concentration data already refuted half of it (route-following made the fleet **more** concentrated,
not less — it never spread anything).

**Here is what actually happens.** M0, in robot-ticks, both arms, `fulfill`:

| | baseline | **`guide_all`** |
|---|---|---|
| productive | 0.4511 | **0.1132** |
| **`no_route`** | 0.0104 | **0.3620** |
| contended | 0.1394 | 0.3780 |
| turning | 0.1004 | 0.0201 |

**`guide_all` leaves 36% of every robot-tick with NO ROUTE AT ALL.**

And the guide is working for the robots that *have* one: `guide_rankings = 2,785,040`,
`fallback_rankings = **0**`. Nothing is falling back to a wall-blind bound. **The robots that get a
route rank against it exactly as designed. A third of the fleet never gets one.**

### ⛔ AND THAT SECOND ANSWER WAS WRONG TOO. Here is what the counters actually say.

I then wrote that `guide_all` fails because **atlas cannot supply 2,500 routes inside the deadline**,
and proposed to test it by giving the route loop 9/12 of the window instead of 4/12. The test was run.
**It refutes that as well:**

| | baseline | `guide_all` | `guide_all` + **9/12 of the window** |
|---|---|---|---|
| tasks | 2920 | 472 | **379 — worse** |
| M0 `no_route` | 0.0104 | 0.3620 | **0.3654 — unmoved** |
| route `demand` / `searched` / `found` | — | **4257 / 4257 / 4257** | 3982 / 3982 / 3982 |
| route `cut` | — | **0** | **0** |
| PIBT `deadline_hits` | **0** | **0** | **0** |
| PIBT `nodes` | 3,010,000 | **3,010,000** | 3,010,000 |
| **`pibt_moved`** | **2,244,767** | **516,195** | 418,604 |
| **`held_contended`** | **516,237** | **1,166,493** | — |
| `published` motions | 1,920,854 | **463,169** | 374,005 |

**Every route that was asked for was found. Not one was cut. The deadline never touched PIBT — it
expanded the identical 3,010,000 nodes and decided for every robot.**

**PIBT ranks the whole fleet, and then finds it cannot move it: contention 2.3x, motions one quarter.**

So it is neither route supply nor the deadline. **Ranking against the route makes robots insist on the
cells of their own route; they contend for them instead of flowing around, and the fleet locks.** My
FIRST explanation was closer to this than my second, and my "correction" corrected in the wrong
direction.

## The four arms, and contention tracks throughput inversely

All four with `guide_all` ON except the baseline. `fulfill`, atlas:

| arm | tasks | **`held_contended`** | `pibt_moved` | `published` |
|---|---|---|---|---|
| **the field** (shipped) | **2920** | **516,237** | 2,244,767 | 1,920,854 |
| unpriced route | 472 | **1,166,493** | 516,195 | 463,169 |
| **priced route** | **1091** | **908,536** | 888,172 | 829,897 |
| priced route + **Gauss-Seidel** | 500 | **1,251,103** | 612,494 | 527,986 |

**Contention and throughput move inversely, across every arm.** This is a measured fact and it does
not depend on any explanation being right.

Two things it says on its own:

* **Pricing the routes CUTS contention** (1,166,493 → 908,536) and **more than doubles throughput**
  (472 → 1091). Whatever the route is doing to the fleet, making the routes *differ from each other*
  undoes a third of it.
* **Gauss-Seidel makes contention WORSE** (908,536 → 1,251,103), even though it differentiates the
  routes *more*. Any explanation of this node must account for that, and a story that only explains
  the first three arms is not an explanation.

## ⛔⛔ THE REASON IS NOT CONTENTION EITHER. It is a LANE COST the route heuristic does not share.

A differential workflow (100 agents: six readers over both PIBTs, every claimed difference attacked
by three skeptics including an elimination test) refuted 30 of 31 claims. The one survivor came with a
**falsifiable prediction on a counter I had never read** — and the counter was in the binary's own
`[ATLAS:HOLD]` line the whole time.

**The bucket I never surfaced is `held_no_better_cell`** = "no neighbour is strictly better than
standing still" (`atlas/joint/pibt.cpp:335`, computed BEFORE the sort and any claim, so contention
cannot manufacture it). I had been printing `moved` and `held_contended` from that exact line and
skipping the dominant column:

| bucket | field (2920) | route (472) | Δ |
|---|---|---|---|
| moved | 2,244,767 | 516,195 | −1,728,572 |
| **held_no_better_cell** | **35,094** | **1,097,726** | **+1,062,632 (the dominant sink)** |
| held_contended | 516,237 | 1,166,493 | +650,256 (the smaller half) |

**Contention is real but it is the SMALLER half. My "contention" verdict named the downstream symptom.**

**The mechanism.** PIBT scores a candidate cell `h + turn + lane` (`pibt.cpp:286`); `turn_cost=0`, so
`lane ∈ {0,2}`, charged only for a wrong-way step and only when `c != own` (`pibt.cpp:280`).
- The **field** (`GoalDistance`) is grown over the **lane-weighted** graph — `edge_cost = 1 +
  lanes_->cost` (`goal_distance.h:642`). A wrong-way step drops `h` by 3, PIBT adds +2, net **−1**.
  Descending the field and obeying the lane say the same thing. **The field already paid the +2.**
- The **route** (`RouteGuide::distance = cost + togo`, `route_guide.h:112`) is a plain unit-step BFS
  potential — **lane-blind**. PIBT still adds +2. So a robot on its route with remaining `R`: its
  improving-but-wrong-way cell scores `(R−1)+2 = R+1`; **standing still scores `R`**. Waiting wins.
  `held_no_better_cell` → hold, forever, because a robot that does not move re-derives the identical
  route and `set_path` early-returns (`route_guide.h:53`).

This is not a new failure mode. It is the one `goal_distance.h:48-58` **already records fixing**: *"a
lane penalty added to PIBT's LOCAL step while the field knew nothing about lanes collapsed fulfill from
470 to 71 and made contention WORSE ... the robot ends up fighting its own route."* `guide_all` swaps
the lane-priced field for a lane-blind route and **leaves the +2 behind**, recreating that
configuration byte for byte.

## ✅ THE PREDICTION, CONFIRMED AT ITS EXACT VALUE

> Run `guide_all=1 lanes=0`. `held_no_better_cell` falls from 1,097,726 to **< 5,000**. If it stays
> above ~200,000, the answer is dead. **Score on the COUNTER, not throughput** — lanes are worth ~+79%
> on fulfill, so this arm lands ~1300-1800, and reading THAT as "still broken" is the trap that
> produced the six previous wrong answers.

| arm | tasks | **`held_no_better_cell`** | moved |
|---|---|---|---|
| field, lanes on | 2920 | 35,094 | 2,244,767 |
| route (`guide_all`), lanes on | 472 | **1,097,726** | 516,195 |
| **route (`guide_all`), lanes OFF** | 1718 | **0** | **2,021,597** |

**Exactly zero.** The freeze is gone; `moved` returns to 2.02M. And the score is 1718 — precisely the
"still looks broken" the workflow warned about. **The counter is the discriminator, and it is
unambiguous.**

## The verdict

**`guide_all` is KILLED, and the reason is a LOCAL LANE COST the route heuristic does not share** — a
`held_no_better_cell` freeze, confirmed by a prediction hit at its exact value, not contention and not
supply. My first two reasons (pushing; route supply) and my third (contention) were all wrong, and
only a counter I had not read settled it.

**The fix is not "delete the lanes"** (they are the biggest single lever on fulfill). It is to obey the
invariant `goal_distance.h:48-58` already states: **put the lane cost INSIDE the route.** Weight
RouteGuide's d2p BFS by `lanes_->cost`, and make `OrientedAStar` lane-aware — it has **zero** lane
references today. Then the route pays its own +2, and PIBT's addend nets to −1 exactly as the field's
does. That is the gate to the reference's repair architecture, and it is now a specific, bounded
change rather than a mystery.

⚠ **A second, independent generator of the same freeze, latent regardless of `guide_all`:**
`GoalDistance::shortest_path` uses a **unit-cost** descent test (`nd != d-1`, `goal_distance.h:413`)
on a **weighted** field whose edges cost 1 or 3. When the weighted geodesic needs a wrong-way step,
no neighbour satisfies `nd == d-1`, the descent returns **empty**, and `controller_runtime.cpp:1277`
falls through to the **lane-blind** `OrientedAStar` — handing a lane-illegal route to some robots
before any displacement. Worth its own fix.

⚠ **Route-ranking is the gate to the reference's repair architecture** (Frank-Wolfe re-plans
*trajectories*, and a planner with no trajectories has nothing to repair). This file does not tell you
that door is permanently shut — it tells you that walking through it with atlas's PIBT, exactly as it
is, quadruples the contention. **What the reference has and atlas does not is a PIBT built to be
ranked this way. That is not a knob, and it is not a budget.**

⚠⚠ I was wrong about this twice, in opposite directions, and only the counters settled it. **Neither
of my explanations survived contact with `deadline_hits=0` and `cut=0`.**

## What this closes, and what it leaves

**The `guide_all` axis is CLOSED**, now including the priced variant that was the last honest reason
to reopen it.

And it removes an explanation for the `fulfill` gap. Put on the common tick ledger against dp_fork on
the same instance, atlas is **not lost — it is stuck**:

| | dp_fork | atlas |
|---|---|---|
| tasks | 4926 | 2979 |
| forward (productive) | **70.5%** | **44.8%** |
| **ACTIVE_WAIT** (has an errand, not moving) | **16.5%** | **38.4%** |
| turning | 5.2% | **9.9%** |
| **FW-moves per task** (route quality) | **357.9** | **375.8** |

**The routes are the same length** — atlas's paths are 5% longer, not 30%. The entire gap is
**waiting**, and the fleet turns twice as much while doing it. Whatever `fulfill` is losing, it is
not losing it to the shape of its paths, and it cannot be recovered by giving PIBT a better path to
follow. That much is now measured rather than assumed.

## Reproduce
```
bash atlas/tools/remote_sweep.sh gaonly 3000 LORR_CONTROLLER=atlas LORR_ATLAS_GUIDE_ALL=1
bash atlas/tools/remote_sweep.sh gaprp  3000 LORR_CONTROLLER=atlas LORR_ATLAS_GUIDE_ALL=1 LORR_ATLAS_ROUTE_PRICE=8
python3 atlas/tools/tick_ledger.py <dp_fork.json> <atlas.json>
```
