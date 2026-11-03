# The first atlas-vs-incumbent measurement with IDENTICAL semantics — and it caught my own bug first

`python3 ../../../tools/tick_ledger.py dpfork.json atlas.json` reproduces every number here. Both
arms: same binary, same instance (fulfill-example_2500), 3000 ticks, run back to back.

## The corrected picture

| | incumbent | atlas |
|---|---|---|
| tasks | 5017 | 2993 (0.60x) |
| **fw_go** (the only class that finishes tasks) | **71.0%** | **45.1%** |
| rotation | 5.2% | **10.0%** |
| delay (exogenous) | 1.5% | 1.5% |
| **active_wait** (has a task, not moving) | **16.6%** | **38.0%** |
| idle_unassigned (no task) | 5.7% | 5.4% |
| FW-ticks per task | 1061.3 | 1129.0 |

**The decomposition closes exactly:**

    active_wait  +21.4 pt   (16.6 -> 38.0)
    rotation      +4.8 pt   ( 5.2 -> 10.0)
                 --------
                 +26.2 pt  ~=  the fw_go deficit of -25.9 pt (71.0 -> 45.1)

**83% of the fulfill gap is ACTIVE WAIT. 17% is extra rotation. And atlas walks the same distance
per task (+6%).** It is not going the long way round. It is standing still, and turning in circles.

## First, the bug — in my own instrument, and it pointed at an innocent suspect

The first run of this ledger said **atlas idle 25.3% against the incumbent's 5.7%** — a quarter of
the fleet holding no task at all. That would have been a scheduler catastrophe, and I was one step
from hunting for it.

It was false, and the cause is in the framework's own writer.
`TaskManager::set_task_assignment` (`src/TaskManager.cpp:135`) records `(curr_timestep, assignment)`
on every change — but on the FIRST call `curr_timestep` is not yet set, so **every agent's schedule
begins with the same uninitialised stamp**. Measured: all 5,000 agent schedules, across both
planners, begin at tick **741880117**, in runs whose makespan is **3000**.

Sorted, that entry lands at the END of the timeline, so the INITIAL ASSIGNMENT covers no tick of the
run — and every agent looks unassigned from tick 0 until its second schedule entry.

**And it does not hurt both arms equally.** It inflates `idle` more for the planner that reassigns
LESS often: atlas averages **3.4** schedule entries per agent against the incumbent's **6.0**, so its
phantom-unassigned prefix is longer. A bug in a shared instrument produced a difference that looked
exactly like a real finding about atlas.

The tell was that my two instruments disagreed: M0 said atlas's `no_errand` was **5.25%**, the ledger
said **25.3%**. One of them was wrong and I did not know which. Fixed (an out-of-range first stamp is
tick 0), they now agree: ledger idle **5.4%**, M0 no_errand **5.25%**.

**The ledger had been validated — against `delay`, which matched M0 to 0.01pt. One class is not a
validation.** Every class must be checked against an independent instrument, and `idle` never was.

## What it means

`idle_unassigned` matches (5.4% vs 5.7%): **the scheduler is not the problem on fulfill.** The
problem is that a robot WITH a task does not move: 38.0% of atlas's robot-ticks against 16.6%.

M0 decomposes that 38.0% for atlas: starved 16.1%, contended 13.0%, stopped_order 3.7%,
stopped_cert 3.8%, no_route 1.0%, at_errand 0.9%. And M0-starve already priced the recoverable part
of `starved` at a ceiling of **+7.6%**.

So the fulfill gap is not one mechanism. It is a fleet that waits twice as much and turns twice as
much, on routes that are the right length.
