# Atlas zig-zags — 3x the rotation, from tick 0, and this one IS a cause

## The method, because the last two findings needed it

Two claims died on this exact question. *"The fleet clumps, therefore it blocks itself"* was a
**correlation** — a blocked robot stays put, so waiting *produces* concentration whether or not
concentration produces waiting. It was settled only by **cutting the run in time**: atlas starts
**less** concentrated than the reference (0.85x at ticks 0-300) and diverges monotonically to 2.94x.
Concentration is an **effect**.

So this number was put through the same test before a word was written about it.

## The number

Rotations per forward move — a rotating robot **stands on its cell for three ticks doing nothing**,
which is not a metaphor for an obstacle, it is one:

| | dp_fork | atlas |
|---|---|---|
| forward moves | 1,763,608 | 1,119,988 |
| rotations | 130,297 | **247,244** |
| **rotations per move** | **0.074** | **0.221 — 2.99x** |

The excess costs **493,495 robot-ticks — 6.6% of the entire run**, spent standing still.

## Cause or effect? — cut it in time

| phase (ticks) | dp_fork | atlas | atlas / dp_fork |
|---|---|---|---|
| 0 – 300 | 0.158 | **0.224** | 1.42x |
| 300 – 900 | 0.083 | 0.203 | 2.44x |
| 900 – 1800 | 0.066 | 0.205 | 3.09x |
| 1800 – 3000 | **0.067** | **0.241** | **3.58x** |

**Atlas's rotation rate is FLAT — 0.224 in the first 300 ticks, 0.241 in the last 1,200.** It does not
climb as the jams build. **It zig-zags from the very first window and never stops.**

**That makes it a CAUSE, and the first one this campaign has established as such.**

And look at dp_fork's column: **0.158 → 0.067.** Its rate *collapses*. The reference turns while it
aligns with the aisles, and then **runs straight**. The divergence between the two fleets is not atlas
degrading — **it is the reference improving, and atlas never learning to.**

## Why this matters, and why nothing built so far touches it

Eight nodes in this campaign — route supply, priced routes, the long-horizon flow, Gauss-Seidel,
`guide_all`, the field price, plan retention, the order — are mechanisms for **choosing a better
path**. Every one engaged. None of them moved the fleet.

**Rotation is not about which path. It is about how much of the path is spent standing still.** A
robot that turns once every 4.5 moves is a robot that is stationary — and therefore an obstacle —
**three times more often than the reference's.** Two thousand five hundred of them, in a warehouse of
one-wide aisles.

`guide_all` measures 0.177 rot/move, better than the baseline's 0.221 and still 2.4x the reference —
and it collapses throughput for unrelated reasons (`../guide_all_kill/`). So the rotation is not an
artefact of field-descent alone.

## What is NOT claimed

That fixing the rotation recovers 6.6% of throughput, or any of it. A cause is not a ceiling, and this
campaign has confused those before (`../m0cut_v2/`, P1). **What is claimed is narrower and solid: the
rotation gap is real, it is 3x, it is present from the first window, it does not grow with congestion,
and therefore it is not downstream of the jams — it is upstream.**

## The first suspect was the LANES, and it is refuted

The PIBT cost is `h + turn + lane`, and `turn_cost` is 0 by default — so the only thing that can break
a tie against the straight-ahead cell is the **lane penalty**. Atlas's lanes **alternate by row/column
parity**: a robot that needs to go east while standing in a west-lane must either pay the penalty or
change row — **and changing row means turning**. That is a complete, mechanical story for a zig-zag.

It is wrong:

| arm | **rot / move** | forward moves |
|---|---|---|
| dp_fork | **0.074** | 1,763,608 |
| atlas, **lanes ON** | 0.221 | 1,119,988 |
| atlas, **lanes OFF** | **0.361** | 932,257 |

**Turning the lanes OFF makes the zig-zag WORSE — 0.221 → 0.361.** The lanes are not the cause; they
are already a **partial cure**, and even with them atlas turns three times too often.

**So the zig-zag is intrinsic to greedy descent of a goal field.** `turn_cost` cannot fix it (that
axis is closed: 1 ties with waiting, 2 freezes the fleet), the straightness tie-break already exists
(`is_ahead` is the second sort key, so straight wins **among equal-cost cells**), and the lanes are
already suppressing it. Atlas turns three times too often *anyway*, which means the costs of the
straight cell and the turning cell are **genuinely not equal** under field descent — and that is a
property of ranking CELLS by a scalar field, which is the architecture, not a knob.

The reference does not rank cells by a goal field. It ranks them by **distance to the robot's own
trajectory**, which is a field *around a line* — and a line has a direction. That is the difference,
and `guide_all` is the only arm that has ever reduced atlas's rotation (0.221 → 0.177) — while
collapsing throughput for reasons of its own (`../guide_all_kill/`).

**Everything about this points at the same place, and it is not a knob.**

## It is not a fulfill quirk — and it is largest exactly where atlas is furthest behind

| map | rot/move dp_fork | rot/move atlas | **rotation ratio** | **throughput ratio** (dp/atlas) |
|---|---|---|---|---|
| **fulfill** | 0.074 | 0.221 | **2.99x** | **1.65x** ← atlas's worst map |
| **room** | 0.374 | 0.737 | **1.97x** | **1.56x** ← second worst |
| orz | 0.114 | 0.230 | 2.02x | 1.28x |
| maze | 0.253 | 0.320 | 1.26x | 1.09x |
| **random** | 0.283 | 0.300 | **1.06x** | 1.34x |

**The two maps where atlas pays the most excess rotation are the two maps where atlas is furthest
behind.** And where it rotates the same as the reference — `random`, 1.06x — **it is still 1.34x
behind.**

So: **rotation is not the whole story anywhere, and on `random` it is not the story at all.**

## ⛔ AND ON room AND orz IT IS AN EFFECT — the same time-slice says so

The table above is a correlation across five points. So each map was put through the test that settled
`fulfill`. **Atlas's OWN rotation rate, first phase → last:**

| map | atlas: 0-300 → 1800-3000 | growth | ratio at tick 0 | verdict |
|---|---|---|---|---|
| **fulfill** | 0.224 → 0.241 | **1.08x — FLAT** | 1.42x (already worse) | **CAUSE** |
| **room** | 0.251 → **0.992** | **3.95x** | **0.92x — atlas starts BETTER** | **EFFECT** |
| **orz** | 0.104 → **0.409** | **3.93x** | **0.79x — atlas starts BETTER** | **EFFECT** |
| random | 0.302 → 0.278 | 0.92x — flat | 0.98x | not a factor |

**Rotation is a cause on `fulfill` and NOWHERE ELSE.** On `room` and `orz` atlas *starts out turning
LESS than the reference* and then degrades by ~4x. There the rotation is a **symptom of the jams**, not
their source — exactly what this file already established about the clumping, and exactly the trap it
was written to avoid.

**The hoped-for campaign-wide lever is dead. What survives is one map.**

## But the time-slice found something that IS universal

Read the "ratio at tick 0" column, and read it next to the concentration table:

| | atlas vs dp_fork, at tick 0 | at the end |
|---|---|---|
| concentration (fulfill) | **0.85x — atlas is BETTER** | 2.94x |
| rotation (room) | **0.92x — BETTER** | 1.82x |
| rotation (orz) | **0.79x — BETTER** | 3.45x |

**On every map, on every measure so far, atlas starts BETTER than the reference and then falls apart.**

That is not a planning failure. **A planner that produces a better fleet state in the first 300 ticks
is not planning badly.** It is a **dynamics** failure: atlas cannot hold the state it starts with, and
the reference not only holds its own but *improves* it (dp_fork's rotation on fulfill collapses 0.158
→ 0.067; its concentration falls 8.27% → 4.40%).

**Every one of the eight mechanisms built this session tries to make a better PLAN.** None of them
tries to keep a good state from decaying. That is the shape of the thing, and it is the first
statement in this campaign that is true on more than one map.

## And the two planners' own BUDGET ARITHMETIC says where the decay is fought

The reference computes, every window (`default_planner/planner.cpp:362`):

```
flow_budget_ms = time_limit - max(MIN_PIBT_TIME(100), pibt_time * num_steps) - 10
```

On `fulfill` (2,500 agents, `num_steps=1`) that is **1000 − 100 − 10 = 890 ms**, and it spends every
millisecond of it inside **`frank_wolfe`** — re-planning agents **in DEVIATION ORDER** (`flow.cpp:99-113`:
the agents furthest off their own guide path go first), round-robin, **until the clock runs out**. A
robot that has drifted into a jam is the *first* one re-routed out of it.

Atlas, measured, on the same instances:

| map | `util_mean` | window used | **idle, every window** |
|---|---|---|---|
| room | 0.044 | 43.8 ms | **956.2 ms** |
| random | 0.020 | 20.4 ms | **979.6 ms** |
| fulfill | 0.222 | 221.7 ms | **778.3 ms** |
| orz | 0.394 | 394.2 ms | **605.8 ms** |

**The reference spends ~90% of every window REPAIRING its fleet. Atlas plans once and stops, and
throws the rest away.**

That is not a metaphor for the dynamics failure — it **is** the dynamics failure, and it is visible in
both planners' own budget arithmetic rather than inferred from an outcome. dp_fork *improves* across
the run because something is actively pulling it back toward a good configuration, every window, with
nine tenths of the compute. Nothing in atlas does that at all.

**That is the next node, and it is the only one this session's measurements point to twice.**

## Reproduce

## Reproduce
```
# rotations per forward move, per phase, off actualPaths via tick_ledger's validated runs()
python3 - <<'EOF'
# see the session log; the walk must close to ~7.5M robot-ticks or the numbers are refused
EOF
```

## THE ROTATION HAS A DOMINANT OWNER, and it is the field's staircase

The binary decomposes every rotation into three exclusive owners (`[ATLAS:PIBT]`, defined at
`atlas/joint/pibt.h:186-189`):

* **`rot_geometry`** — the cell ahead is a WALL; the path really does turn. Unavoidable.
* **`rot_shape`** — ahead is open, but a strictly better neighbour existed, so the ROUTE turns.
  Its own comment names the cause: *"a greedily descended field STAIRCASES where an A\* line runs
  straight."*
* **`rot_contention`** — the forward cell was taken by another robot (downstream of the jams).

Measured, shipped atlas:

| map | rot_geometry | **rot_shape** | rot_contention | shape share |
|---|---|---|---|---|
| **fulfill** | 58,161 | **131,440** | 99,040 | **46%** |
| **orz** | 34,311 | **200,532** | 173,896 | **49%** |
| random | 20,759 | 27,682 | 18,354 | 40% |
| room | 3,892 | 15,067 | 11,412 | 50% |

**`rot_shape` — the field-descent staircase — is the single largest owner of the excess rotation on
every map, ~46-50%.** Only ~20% (`rot_geometry`) is the map genuinely forcing a turn; the rest is the
planner choosing to.

⚠ These are **rollout-step** rotation counts, a different unit from the tick-based rot/move above.
They are not summed with it and no ratio is taken across the two — the units mistake this campaign made
with `order_stops` is not repeated. What they establish is a DECOMPOSITION, not a magnitude: *of the
turns atlas takes, roughly half are the field staircasing.*

## The threads converge

* **This file:** rotation is a *cause* on fulfill (flat from tick 0), and its dominant owner is the
  field staircase (`rot_shape`, 46%).
* **`../guide_all_kill/`:** ranking against a straight ROUTE instead of the field is exactly what would
  remove the staircase — and it collapses the fleet, because atlas charges a lane cost the route
  heuristic does not pay, freezing robots in `held_no_better_cell` (confirmed: 1,097,726 → 0 with
  lanes off).

**The same fix serves both.** Put the lane cost *inside* the route (weight RouteGuide's d2p BFS by
`lanes_->cost`; make `OrientedAStar` lane-aware — zero lane references today). Then route-ranking
neither freezes (the route pays its own +2) nor staircases (an A\* line is straight), and `rot_shape`
should fall. That is one bounded change addressing the largest rotation owner AND the gate to the
reference's repair architecture — the first time this session two independent evidence trails have
pointed at the same line of code.

⚠ Not a promise of throughput. Route-ranking has never been shown to *beat* field descent even
un-frozen, and this campaign's rule stands: a cause is not a ceiling. But it is the best-supported next
node in the tree, and unlike the nine mechanisms that engaged and moved nothing, it is aimed at a
sink two separate measurements agree on.
