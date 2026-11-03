# The evidence, and what is alive in it

Every directory here re-derives its own claims from its own raw logs (`bash <dir>/verify.sh`). Nothing
below is asserted from a table; it is asserted from a log, and the verifier fails if the log does not
say it.

**Read this before opening a node. Three of these files record where I was WRONG, and two of them
record it twice.**

---

## ✅ The one thing that ships

**`price_gate/`** — the congestion price, gated on the fleet's own measured starvation.

`LORR_ATLAS_PRICE=2 LORR_ATLAS_PRICE_GATE=28`, **default-OFF**, owner's decision.

| instance | Δ | gate opened |
|---|---|---|
| **room** | **+15.07%** (11/12 seeds, p = .0063) | 12/12 |
| **random_hi** | **+5.25%** | 8/8 |
| **fulfill** | **+1.62%** | 8/8 |
| maze_hi / bos / fulfill_hi / maze | null | — |
| **random** | null | **0/8 — the one instance it harms is never priced** |

Three wins, **zero harm on the whole registered portfolio**, and **no map name, no map signature, no
fleet-size pin** — because none is possible: `random` and `random_hi` are the **same map** with
opposite signs, and `room` WINS at a *lower* density than `random` HARMS at. The gate reads
`FleetUtilization::starved_share()` and latches, so an **unseen** map behaves exactly like the shipped
planner until the fleet itself proves it is congestion-bound.

Supporting: **`price_predicate/`** (the portfolio, and a predicate I **pre-registered and that failed
its own held-out test 0-for-2** — refuted as a *predictor*, kept as a *gate*, which is a weaker and
sufficient claim), **`price_lambda2/`** (why no λ makes it globally safe), **`p4d_owner_gates/`**
(fulfill_hi +4.37%, iron +3.11%, both clean).

---

## ⛔ Killed, with their ceilings measured

| directory | verdict |
|---|---|
| **`route_supply_kill/`** | More routes → **monotonically fewer tasks**, even with churn removed. Unpriced shortest paths funnel 3,600 robots into one corridor. |
| **`route_price/`** | The reference's per-robot priced route, ported faithfully. Diagnosis **confirmed** (it removes the supply harm) and it **still does not pay** — a priced A\* expands broadly and buys fewer routes. |
| **`guide_all_kill/`** | Ranking PIBT against the robot's own route: fulfill 2920 → 472. **KILLED on CONTENTION** (`held_contended` 516k → 1.17M, `moved` 2.24M → 516k) — **not** on supply (`cut=0`) and **not** on the deadline (`deadline_hits=0`). ⚠ **I was wrong about why twice, in opposite directions.** |
| **`fulfill_gap/`** | The planner **already publishes what dp_fork executes** (1,920,854 vs ~1,890,000). ⚠ Contains a **retraction**: I multiplied `order_stops` by 3 when it was already in ticks, and called a fifth of the problem two-thirds of it. |

---

## 🔬 What the measurements actually say

**`fleet_clumps/`** and **`rotation_is_a_cause/`** — read them together, and read the retractions.

> **Atlas STARTS BETTER than the reference on every map and every measure taken, and ends worse on all
> of them.**

| | atlas vs dp_fork **at tick 0** | at the end |
|---|---|---|
| cell concentration (fulfill) | **0.85x — atlas is BETTER** | 2.94x |
| rotation/move (room) | **0.92x — BETTER** | 1.82x |
| rotation/move (orz) | **0.79x — BETTER** | 3.45x |

**That is not a planning failure.** A planner producing a *better* fleet state in the first 300 ticks
is not planning badly. It is a **dynamics** failure — and both planners' own budget arithmetic says
where the dynamics are fought:

* the reference spends **890 ms of every 1000 ms window** inside `frank_wolfe`, re-planning agents
  **in deviation order** — the ones furthest off their own path go **first** (`flow.cpp:99-113`);
* atlas leaves **605–980 ms idle**, every window, on every map.

**Nine mechanisms were built this session. Every one passed its engagement assert. None moved the
fleet. All nine make a better PLAN. Not one stops a good state from decaying.**

---

## The method, which is the part that generalises

**To establish causation, cut the run in time.**

* **Flat from tick 0** → a **cause** (a property of the plan).
* **Level-or-better at the start, diverging after** → an **effect** (a property of the dynamics).

Matching ratios contain **no** causal information. I claimed a direction from them twice and was wrong
both times, and walked back toward it a third time before the time-slice stopped me. The rotation gap
looked like a campaign-wide lever across five maps; the time-slice says it is a cause on **fulfill and
nowhere else** — on `room` and `orz` atlas starts out turning **less** than the reference and then
degrades 4x.

**An engagement assert only tells you the thing you built ran.** All nine ran. Between *"the mechanism
works"* and *"the problem is solved"* sits a diagnosis, and skipping it cost this session nine
mechanisms and six wrong explanations — every one of which was corrected by a counter, and none by an
argument.
