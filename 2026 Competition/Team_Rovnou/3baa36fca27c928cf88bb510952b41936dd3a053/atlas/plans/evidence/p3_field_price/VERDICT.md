# P3 -- THE CONGESTION PRICE IN THE DISTANCE FIELD. Verdict.

Run `./verify.sh`. It re-derives the floor, both equivalence gates and both effects from the raw
per-seed counts, and REFUSES if an equivalence gate fails. Nothing below is quoted.

## The calibrated floor -- FIRST, and in absolute tasks

An A/A run: identical arms, identical `--expect`, one binary, one host, one instance, one horizon,
8 paired seeds. Its p95|delta| is the bar every equivalence claim has to clear. A percentage
borrowed from another map is not a floor, and a single draw is not a floor either -- both mistakes
were made and both are retracted.

    A/A  |deltas| = 2, 4, 4, 13, 16, 23, 25, 37     FLOOR = p95|delta| = 32.8 tasks

The equivalence condition was PRE-REGISTERED as two-sided: the 95% CI must lie ENTIRELY inside
[-floor, +floor]. Not "|mean| < floor" -- a wide CI can satisfy that while saying nothing.

## The machinery is FREE. Both gates pass.

The shadow arm was split in two, because ONE arm could not tell the CPU the prewarm burns from the
cache the swap throws away -- and when it failed, neither could be blamed.

    ARM B   build the epoch, NEVER publish it        mean +9.75   CI [ -7.42, +26.92]   PASS
            (the COMPUTATION, alone)
    ARM B2  build AND swap, at Pmax=0                mean -4.25   CI [-15.99,  +7.49]   PASS
            (the MIGRATION, alone: same churn, no price)

Both CIs sit well inside +/-32.8. The epoch machinery, the prewarm, the per-goal field swap and the
goal churn are all free, at the resolution this instrument has.

## The price itself: NULL. And the crowd term: KILL.

    ARM C   head-on price, Pmax=3                    mean +3.88   CI [ -8.46, +16.21]   NULL
    ARM C2  head-on PLUS the crowd term              mean +123.50 CI [+102.71,+144.29]  HARM
                                                     B loses 8/8 seeds, sign-p = 0.0078

**AND ARM C ENGAGED.** This is not a silent null: at this run length the priced field reached
`price_robot_coverage = 0.298` of the fleet (0.508 over a longer horizon), with 516 goals swapped
into the new epoch and 35,047 staged motions reduced into the snapshot. The price reached a third
to a half of the robots, was read by PIBT's cell ranking, and changed nothing.

**AND SPLITTING THE TWO TERMS WAS DECISIVE.** Bundled, C2's -21.4% would have been the only number,
and P3 would have been killed whole. Separated, the head-on term is merely null and the CROWD term
-- pricing raw volume, the thing this repo already measured as a fleet collapse (random 486 -> 173)
-- is refuted a second time, on its own, at 8/8 seeds.

## What this does NOT say

* Nothing about orz or iron. Over kLargeMapCells the distance oracle is not exact, PIBT never reads
  the field, and a priced field there is a priced field nobody looks at. `price_eligible=0` in the
  banner. Their congestion needs a different mechanism.
* Nothing about a bigger Pmax, a different cadence, or a parallel prewarm. The machinery is free, so
  those are cheap to try -- but the head-on price at Pmax=3, reaching half the fleet, bought nothing,
  and that is the number.
