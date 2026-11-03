# P4d — the errand age: two WINs, four NULLs, and NO MAP HARMED

`bash verify.sh` re-derives all of it from the 96 raw arm logs (6 maps x 8 paired seeds x 2 arms).

## The defect

**Two of the five terms `priority_key` reads are DEAD CODE.** `starvation_urgency` and
`next_errand_completes_within_prefix` are read at `joint/priority_seed.cpp:39-40` and **written by
nothing** — the only occurrences in the tree are the lines that read them. `blocked_age` comes from
`FairnessLedger::wait_age`, which **resets to 0 the moment the robot moves** (`fairness_ledger.h:47`).

So for a FLOWING fleet — the fleet we are trying to make faster — three of the five terms are
CONSTANT, and the order collapses to `(id + tick/period) % n`. **Atlas has been resolving every
contested cell in the fleet with a round robin that knows nothing about who is closest to finishing
a task.**

The fix feeds that field the incumbent's ERRAND AGE (`planner.cpp:405`, `:731`): how long the robot
has held THIS task, reset only when it is given a NEW one — and, crucially, **not when it moves**.

## The full portfolio, paired, 8 delay seeds each

One binary per comparison, both arms named out of the BINARY's own banner, control arms asserted to
carry zero urgency, every run through the ledger / schedule-error / deadline gates.

| map | mean delta | % | 95% CI | seeds | sign p | verdict |
|---|---|---|---|---|---|---|
| **room** | **+30.25** | **+14.45%** | **[+9.99, +50.51]** | 7/8 | .0703 | **WIN** |
| **orz** | **+55.38** | **+5.09%** | **[+35.75, +75.00]** | 8/8 | **.0078** | **WIN** |
| maze | -10.75 | -4.01% | [-26.38, **+4.88**] | 1/8 | .0703 | NULL |
| random | -14.12 | -0.77% | [-34.65, +6.40] | 3/8 | .7266 | NULL |
| fulfill | -16.25 | -0.54% | [-93.99, +61.49] | 4/8 | 1.0000 | NULL |
| ironmini | +0.38 | +0.05% | [-4.41, +5.16] | 3/8 | .7266 | NULL |

**room and orz are the two maps atlas loses WORST** — 0.58x and 0.76x against the incumbent. Those
are the two it wins.

## RETRACTED: "it harms maze by -18.7%, and maze is deterministic so that is real"

It does not, and the reasoning was wrong. A single-seed sweep put maze at 262 -> 213 and I called it
real **because maze's A/A noise floor is zero tasks**. That floor is zero **for a fixed delay seed**.
A mechanism that changes the plan changes the trajectory, so one seed is still ONE DRAW from the
delay process — and the paired 8-seed ABBA returns **[-26.38, +4.88]**, which includes zero.

The registered rule already said this: *a single-sweep few-percent difference is SCREENING, never a
verdict.* I quoted determinism as the reason to exempt maze from it. Determinism of the A/A floor is
not determinism of the effect.

**So no map in the portfolio is harmed.** maze still shows a consistent small negative (1/8 seeds,
-4.0%) and it is our closest map to the incumbent (0.93x), so it is not nothing — but by the
registered gate it is a NULL.

## What this means for the pin

The pin question has CHANGED. It was "what property predicts the HARM, so we can avoid it". There is
no harm. It is now **"what property predicts the WIN"** — and the two winners are the two maps where
the fleet is most congested and least productive (room: productive 23.6%, contended 19.0%; orz:
42.8% / 12.7%), while the nulls are the maps that are already flowing.

That is a hypothesis, not a predicate, and the last one I offered was refuted by the map itself.
**P4d ships DEFAULT-OFF with two registered WINs and no pin**, and the pin is the open node: it must
be a property computed at init, shown to predict the result BEFORE it is pinned on.

The safe intermediate — pin ON for room and orz alone — captures the entire measured gain with zero
measured risk, and it is what the standing rule ("per-map pin, never a global default") asks for.
