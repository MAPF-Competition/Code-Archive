# The fulfill gap, in ONE unit — the planner supplies enough, and the gate destroys 28%

## Why this had to be re-measured

The last three explanations for `fulfill` (atlas 2979, dp_fork 4926 — **1.65x**, the largest gap in
the portfolio) were all about ROUTES: supply them faster, price them, let PIBT follow them. All three
are now dead, and the common tick ledger says why:

| | dp_fork | atlas |
|---|---|---|
| tasks | 4926 | 2979 |
| forward (productive) | **70.5%** | **44.8%** |
| **ACTIVE_WAIT** (has an errand, not moving) | **16.5%** | **38.4%** |
| turning | 5.2% | **9.9%** |
| **FW-moves per task** — *route quality* | **357.9** | **375.8** |

**The routes are the same length.** Atlas's paths are 5% longer, not 30%. **The fleet is not lost.
It is stuck.**

## And PIBT's own numbers looked like a contradiction

`[ATLAS:HOLD]` says PIBT decides **`moved = 74.6%`** on fulfill, while the tick ledger says only
**44.8%** of robot-ticks are forward. That reads like "the planner is fine and the executor eats it"
— and it is exactly the kind of inference this campaign has made three times off **mismatched units**
(PIBT counts rollout *steps*; the ledger counts *ticks*).

So it was measured again, in **one unit: MOTIONS**, off the ledger the binary already closes.

## `fulfill`, atlas baseline — every number a motion

```
[ATLAS:LEDGER] published=1920854 rejected=557533 (order_cut=543295)
               staged=1363321 completed=1350972 superseded=11071 in_queue=1278  eq1=1 eq2=1

[ATLAS:CUT]    cut_motions=543295  eq3=1  residue=0
               contended=319306  oversupply=185152  no_supply=29089
               turning_root=8356  held_root=1392  unknown=0
```

Both ledgers **close exactly** (eq1, eq2, eq3 = 1; residue 0), so none of this is an artefact of an
accounting that lost something.

| | motions | share of published |
|---|---|---|
| the planner **published** | **1,920,854** | 100% |
| the order **CUT** | **543,295** | **28.3%** |
| the executor **completed** | 1,350,972 | 70.3% |

## The finding

Convert dp_fork's execution into the same unit — (70.5% forward + 5.2% turning) × 7.5M robot-ticks ÷
3 ticks per action:

> **dp_fork EXECUTES ≈ 1,890,000 actions. Atlas PUBLISHES 1,920,854.**

**Atlas's planner already produces what dp_fork gets done.** The supply is not the problem, and it has
not been the problem in any of the last three nodes. **28.3% of it is destroyed at the gate between
the planner and the executor**, and the largest bucket by far is `contended` — **319,306 motions**,
58.8% of the cut.

### The executor counted the waste — and then I got its UNIT wrong

`order_stops = 358,387`. A robot told to stand still because the motion its planner proposed was
refused.

**I wrote "at 3 ticks each, that is 14.3% of every robot-tick, two-thirds of the gap." That is
WRONG, by a factor of three, and it is retracted.**

`order_stops_` is declared *"per-tick GOs the order held back"* (`execution_runtime.h:779`), and it is
incremented inside `next_command()` — which `src/Executor.cpp:69` states outright is *"the only
solver callback that runs **every tick**"*. **The counter is already in robot-TICKS.** Multiplying it
by the 3 ticks of an action counts each stopped tick three times.

```
358,387 stopped robot-ticks / 7,500,000 robot-ticks  =  4.8%
```

**Atlas's excess wait over dp_fork is 21.9 points. The order's STOPs are 4.8 of them — under a
quarter, not two-thirds.**

**So the order is NOT the main cause of the fulfill gap.** The node I was about to open on the back of
that number would have been aimed at a fifth of the problem while I called it the whole thing.

I had, in the immediately preceding commit, corrected myself for *inferring* the waste instead of
reading the number the executor emitted — and then used that number without checking its unit. The
rule was right and I applied it half-way.

## What is and is not claimed

**Claimed:** the planner's motion supply on fulfill **matches what the reference executes**
(published 1,920,854 vs dp_fork's ≈1,890,000 executed), and **28.3% of it never runs**. Both numbers
are in one unit, off ledgers that close exactly.

**Claimed, and it is the smaller number:** the order's STOPs cost **4.8% of all robot-ticks** — real,
but **under a quarter** of atlas's 21.9-point excess wait.

**NOT claimed:** that `starved` (16.08%) is headroom. It is largely the order relabelling `contended`,
and its recoverable ceiling was already measured at **+0.3% to +7.6%**.

## The decomposition, in ROBOT-TICKS, off a ledger that closes exactly

It did exist — `[ATLAS:M0]` has been printing it every run. `ticks=7,500,000  expected=7,500,000
residue=0  closes=1  exclusive=1`:

| class | share | robot-ticks |
|---|---|---|
| productive | 45.11% | 3,332,959 |
| **starved** — *has an errand, and NOTHING to execute* | **16.08%** | **1,188,061** |
| **contended** | **13.94%** | 1,029,683 |
| turning | 10.04% | 741,498 |
| no_errand | 5.60% | 413,908 |
| stopped_cert | 3.68% | 272,237 |
| **stopped_order** | **3.59%** | 264,981 |
| delayed | 1.52% | 112,199 |
| no_route | 1.04% | 76,697 |
| at_errand | 0.92% | 67,777 |

(These sum to the tick ledger's ACTIVE_WAIT of 38.4% exactly: no_route + starved + contended +
stopped_* + at_errand.)

## The biggest loss is not what the order STOPS. It is what the fleet never had.

**`starved` — 16.08% of every robot-tick — is a robot that has an errand and an EMPTY QUEUE.** It is
**4.5x** larger than `stopped_order`, and it is the largest single non-productive class on the map.

And the supply ledger says where the queue went:

```
published = 1,920,854      the planner's motions
rejected  =   557,533      29% -- REJECTED BEFORE STAGING (order_cut = 543,295)
staged    = 1,363,321
```

`stopped_order` is a robot that **has** a motion and is told to wait. `starved` is a robot whose
motions **were already taken away**. The second is four and a half times the first.

**The planner publishes what dp_fork executes; the order rejects 29% of it before it is ever staged;
and the fleet then sits with empty queues for a sixth of the run.**

### ⚠ AND `starved` IS LARGELY A RELABELLING, NOT NEW HEADROOM

Before treating 16.08% as a prize, read what the order actually does. `TemporalOrder::may_enter` is a
**per-cell queue**: a robot may enter a cell only if it is at the **front** of that cell's queue
(`temporal_order.h:396-401`). A *train* — A into an empty cell, B into A's vacated cell — puts each
robot at the front of a **different** cell's queue, so it is **not serialised**. The queue only bites
when **two robots want the same cell**, and then one of them genuinely cannot move.

So when the order cuts B's motion, B's queue empties, and M0 relabels B from **`contended`** to
**`starved`**. *Same physical robot, same blocked cell, different bucket.* The 16.08% is not 16.08%
of recoverable work.

And this is not a new observation — it is the one the M0-starve node already made: **67% of the starve
origin is the order's cut, and the counterfactual ceiling on retaining those fronts is +0.3% to
+7.6%** (`../m0_starve/`). I reproduced its finding and nearly presented it as headroom. That is the
P1 trap — *a large measured loss is not recoverable headroom* — and it is the whole reason that rule
exists.

## So what is actually left, and the honest answer is: nothing with measured headroom

Every axis that could explain `fulfill` has now been measured, and each has a ceiling:

| axis | verdict |
|---|---|
| route **supply** | **KILLED** — more routes, monotonically fewer tasks (`../route_supply_kill/`) |
| route **price** | **KILLED** on big maps; on fulfill the gated field price is **+1.62%** |
| PIBT ranking against the route (`guide_all`) | **KILLED** — fulfill 2920 → 1091 (`../guide_all_kill/`) |
| route **quality** | **not a gap** — 375.8 FW-moves/task vs dp_fork's 357.9 |
| retaining the order's cut plan | ceiling **+0.3% to +7.6%** (`../m0_starve/`, `../m0cut_v2/`) |
| rotation | axis closed (turn_cost: broken, fixed, still structurally too coarse) |
| the executor | closed with a ceiling (platoon tax 0.884% against a 5% bar) |

And yet: **dp_fork is 70.5% productive on the same map, with the same 2,500 robots, and atlas is
44.8%. Its fleet waits 16.5% where atlas's waits 38.4%.**

**No open axis explains that, and I am not going to invent one.** The honest statement is that atlas's
robots block each other 2.3x more than the reference's do, that every mechanism this campaign has
tried to fix it with is now measured and capped, and that the thing which makes the reference's fleet
flow is *not yet identified*. That is the state. It is not a plan.

**NOT claimed:** that the 543,295 cut motions are recoverable throughput. They are not, directly —
two robots wanting one cell means one of them cannot move, and `../m0cut_v2/` already killed the
"retain the cut plan" axis with a ceiling. The recoverable thing is **not the cut, it is the WASTED
SLOT**: a robot whose motion is cut sits still for three ticks. Had the planner known it would lose
that cell, it could have given the robot *something else to do*. That is a claim about the
planner/executor **model mismatch**, and it is the next node — not this one.

⚠ This also re-frames `../m0cut_v2/`. That node asked whether the cut motions could be RETAINED and
answered no. It never asked whether they should have been PROPOSED.

## Reproduce
```
bash atlas/tools/remote_sweep.sh phasebase 3000 LORR_CONTROLLER=atlas
python3 atlas/tools/tick_ledger.py <dp_fork_fulfill.json> <atlas_fulfill.json>
grep -E '\[ATLAS:(LEDGER|CUT)\]' results/atlas_sweep/phasebase_fulfill.log | tail -2
```
