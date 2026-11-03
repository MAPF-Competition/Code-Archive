# P4e — the dead-end bump: STRUCTURALLY IRRELEVANT to this portfolio. And I had the data.

## The verdict

**NOT a null. A NO-OP** — and the distinction is the whole point of the engagement gate.

Over an entire 3000-tick run on maze, with `atlas_deadend=on` resolved in the binary's own banner,
the mechanism fired **eight times**. `dead_end_bumps=8`.

| map | ABBA (P4d alone vs P4d + P4e) | `dead_end_bumps` |
|---|---|---|
| maze | +0.00 tasks, CI [-8.85, +8.85], 3/8 | **8** |
| fulfill | *(runs failed on transport — and it could never have fired anyway)* | **0 possible** |

## Why. And it is my own error, in my own data.

The mechanism is REAL and correctly implemented: the incumbent's priority carries `+10 while on a
degree-1 cell` (`planner.cpp:405`, `:731`), and a robot in a dead end genuinely IS a cork — nothing
behind it moves until it does.

But the LoRR maps do not have dead ends. Here is the degree-1 fraction of every map in the
portfolio — **a table I computed MYSELF, earlier in this same session, while hunting for the P4d
pin predicate**:

| map | degree-1 cells |
|---|---|
| **fulfill** | **0.0000** |
| maze | 0.0060 |
| random | 0.0060 |
| room | 0.0033 |
| orz | 0.0026 |
| ironmini | 0.0001 |

**fulfill has NO degree-1 cells at all.** The bump could never have fired there — not once, in any
seed, under any conditions. And the reasoning I gave for aiming at it was wrong in a way the table
would have caught instantly: I said *"fulfill is 71% one-wide aisle, so dead ends matter"*. **A
one-wide aisle open at both ends is degree-TWO.** A dead end is degree-ONE. They are not the same
thing, and my own numbers said so.

**I had the data on screen and did not look at it before choosing the target.**

## What it closes

**P4e: KILL, structural.** Not because it fails, but because **no map in the registered portfolio
has enough dead ends for it to reach**. The maximum anywhere is 0.6% of free cells. The incumbent
presumably carries the term for map classes we do not run.

It ships DEFAULT-OFF and stays there. It is correctly implemented and costs nothing; it is simply
aimed at a feature these maps do not have.

## What it teaches, again

An arm must assert **the quantity the mechanism moves**, not that the knob arrived. `atlas_deadend=on`
appeared in the banner. The CI was a clean, symmetric, textbook null: `[-8.85, +8.85]`, mean exactly
0.00. Every gate passed. **And the mechanism had fired eight times in three thousand ticks.**

Without `dead_end_bumps` on the telemetry line, this would have been filed as a measured NULL — a
mechanism "tested and refuted" that was never tested at all. That is the fourth no-op this campaign
has caught, and the first one where the fault was entirely mine rather than the harness's.
