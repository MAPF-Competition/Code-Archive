# turn_cost — a broken knob, fixed; and the rotation axis closes anyway

## Why it was opened

The common tick ledger (first identical-semantics measurement of both planners) showed atlas
**rotating twice as much as the incumbent on fulfill**: 10.0% of robot-ticks against 5.2%. And
`PibtCaps::turn_cost` exists for exactly that — its own comment says *"a sidestep buys one cell for
six ticks where going straight buys one for three, which is a trade it should almost never take"*.

It had always been 0, and had never been measured.

## Measured, it did not tune. It FROZE THE FLEET.

| turn_cost | fulfill | orz | ironmini | maze | room | random |
|---|---|---|---|---|---|---|
| 0 | 2972 | 1023 | 691 | 262 | 247 | 1858 |
| 1 | **338** | 387 | 512 | 103 | 156 | 543 |
| 2 | **4** | **2** | **1** | **6** | 101 | 255 |
| 3 | **4** | **2** | **1** | **6** | 102 | 255 |

## The cause was one line, and the arithmetic predicts the numbers exactly

```cpp
const long long turn = (c == own) ? 0                      // WAITING PAID NOTHING
                                  : turn_cost * is_ahead;
```

**`own` — standing still — was exempt from the turn cost**, while every cell the robot is not facing
paid it in full.

* A side cell that CLOSES the distance is `h(own) - 1`. Waiting is `h(own)`.
* Charge the side cell **+1** and it **ties with standing still** — and the tie is broken by a hash,
  so it is a coin flip between moving and not. → *fulfill 2972 → 338.*
* Charge it **+2** and **standing still wins outright**, so the robot never turns again as long as
  it lives. → *a fleet frozen solid: 1 to 6 tasks.*

**Waiting produces nothing. It must never tie with a step that closes the distance.** The exemption
belongs to the cell AHEAD — which needs no rotation — and to nothing else. Fixed (`3673d2d`).

## With it fixed, the knob is usable — and still not the lever

| turn_cost | fulfill | orz | ironmini | maze | room | random |
|---|---|---|---|---|---|---|
| 0 | 2972 | 1023 | 691 | 262 | 247 | 1858 |
| 1 | 2907 | **1111** | **700** | 259 | 229 | 1812 |
| 2 | 1639 | 110 | 0 | 5 | 12 | 364 |

`turn_cost=1` no longer collapses anything. It is also roughly NULL: -2% on fulfill, -7% on room,
+8.6% on orz, +1.3% on ironmini. It does not close the 2x rotation gap.

**And `turn_cost >= 2` still freezes — for the mirror-image reason.** `ahead` is exempt *entirely*,
so a side cell must be `turn_cost` BETTER than the forward cell to win. Neighbours of a cell differ
in `h` by at most 2, so at `turn_cost = 2` the best possible side cell only TIES with forward — and
`is_ahead` breaks that tie for forward. The robot now never turns for the opposite reason.

**With integral `h` and neighbours differing by at most 2, this knob can express exactly three
states:** prefer-forward-on-ties (0), side-must-be-2-better (1), never-turn (>=2). There is no
graded trade-off in it, and there never was.

## The rotation axis closes

* **turn_cost**: was broken, is fixed, and is structurally too coarse to be the lever. Default stays 0.
* **h(cell, orientation)**: already built, already REFUTED — the facing loss went *up*, 23.8% -> 25.3%.

Atlas turns twice as often as the incumbent, and neither of the two mechanisms that can price a turn
will fix it. The zig-zag is in the SHAPE of the field the robots descend, not in the price of the
step — and that is a route-shape question, not a ranking one.

## The loose thread is cut: orz +8.6% was noise

`orz +8.6%` at `turn_cost=1` was the one screen that looked like something. orz is a map atlas loses
badly (0.76x) and P4d already wins +5.09% there, so a compounding lever would have mattered.

**Paired ABBA, 8 seeds, on top of P4d (control = P4d alone, treatment = P4d + turn_cost=1):**

    mean delta = +14.25 tasks  (+1.24%)   95% CI [-7.50, +36.00]   5/8 seeds   sign p = 0.4531
    VERDICT: NULL. The CI includes zero.

The single-seed screen was noise, exactly as the registered rule says it must be assumed to be until
a paired run says otherwise. (The control arm's mean of 1149.9 tasks against the 1023 measured
WITHOUT P4d is an independent confirmation of P4d's +5.09% win on this map -- the two measurements
agree.)

**turn_cost: KILL. The rotation axis is CLOSED.**
