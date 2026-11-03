# M0-starve -- the order's cut is the culprit, and it has a ceiling

`bash verify.sh` re-derives everything from the six raw remote logs.

## What was wrong with the question

STARVED was the largest loss class on three of six maps and it named no owner. Worse, it was not
even one failure:

* **`PlanDisposition` is decided once per PLANNING WINDOW and read on every EXECUTION TICK of it.**
  At tick level a robot that was staged and drained normally is indistinguishable from one whose
  motions never reached a queue at all.
* **The joint layer booked a robot STANDING ON ITS ERRAND as `kPlanned`** (pibt.cpp, under a comment
  reading "not a loss"), so with an empty queue it was classified STARVED. The largest loss class in
  the ledger was partly robots that had **arrived**. Fixed: `kAtErrand` is its own disposition and
  its own class, and starved fell by 0.6-4.0 points of ticks on every map.
* **And a CAUSE IS NOT A RECOVERABLE AMOUNT.** "The order cut this queue to zero" is a fact about
  the past. It does not say the robot could have MOVED had we kept the motions. Quoting a bucket's
  size as an opportunity is exactly the error that produced an invalid gate for P1.

## Two ledgers, both closing

| map | prod | starved | ORDER cut | HORIZON | no supply | **would go** | of ticks | **CEILING** |
|---|---|---|---|---|---|---|---|---|
| fulfill | 46.0% | 15.7% | **67.6%** | 21.8% | 7.1% | 251,870 | 3.51% | **+7.6%** |
| random | 50.0% | 11.9% | **58.7%** | 32.5% | 4.1% | 35,971 | 3.13% | **+6.3%** |
| maze | 52.3% | 8.5% | **53.9%** | 38.7% | 3.8% | 3,055 | 2.66% | **+5.1%** |
| room | 23.6% | 23.9% | **58.5%** | 21.6% | 14.6% | 5,415 | 1.26% | **+5.3%** |
| orz | 42.8% | 17.0% | **53.8%** | 25.5% | 19.8% | 320,067 | 3.10% | **+7.2%** |
| ironmini | 76.0% | 0.7% | **45.6%** | 40.4% | 0.2% | 13,631 | 0.24% | **+0.3%** |

`eq4=1 eq5=1 residue=0 unknown=0 none=0` on all six.

**THE ORDER'S CUT IS THE LARGEST ORIGIN OF STARVATION ON EVERY MAP (46-68%).**

**AND IT IS NOT AN ATLAS DEFECT.** I first wrote that my own mechanism was "the biggest destroyer of
supply in transit". That is a misattribution, and the incumbent says so: it derives the same
4-action window from the same framework cadence (`default_executor.cpp:148`), runs the same
DELAY-FREE window simulation (`:350`), truncates everything past the executable prefix, and gates
each tick on the empty queue and the TPG order (`:1042`). **The cut is the shared architecture, not
a bug I introduced.** The difference between the two planners is therefore NOT "who cuts" -- it is
**how much executable path and order is supplied BEFORE the cut**. Any node aimed at "stop cutting"
is aimed at a design both planners share and the incumbent wins with.

**AND IT IS ALMOST ALL UNRECOVERABLE.** The OPPORTUNITY ledger put every starved robot's retained
front back and ran it through the *exact certificate* and the *order gate* -- the same two
authorities the real tick uses, with the real decisions untouched. **77-93% of starved ticks would
not have moved anyway**: the certificate refuses the move (26-43%), or the robot's turn genuinely
had not come (17-19%), or nothing was ever taken from it to give back (32-55%).

## The ledger that closed and still lied

The first run of this reported `none=` at **35-68% of starved ticks** with `eq4=1`. `kNone` means
"there IS work in the queue" -- which a starved tick contradicts by definition. The drain stamp sat
in `observe_transition`, and **production never calls it** (it reconciles against the protected
queue). The ledger closed arithmetically on a bucket that denied its own name: `unknown` in a
different coat. `starve_origin()` now reports UNKNOWN whenever the queue is empty and the cause says
otherwise, and `verify.sh` fails on `none != 0`.

## Verdict

**Plan retention (order slack / persistent plan store) has a MEASURED CEILING of +0.3% to +7.6% on
productive ticks** -- and the ceiling is a NARROW one, which must be said precisely or it will be
quoted for more than it is worth:

> `would_go` is the counterfactual **"keep the cut front, changing NOTHING else"**: same route, same
> certificate, same temporal order, same fleet, same assignment. It is therefore the ceiling on
> PLAN RETENTION ALONE. It is **NOT** a ceiling on route-shape, on fleet cap, on scheduler
> assignment, on a redesigned temporal order, or on multi-window joint planning -- every one of
> which changes the very inputs this probe holds fixed.
>
> And `would_go` counts ticks on which the retained front would have been ALLOWED TO START,
> including **rotations**. `productive` counts FORWARD ticks only. So the ratio above is a LOOSE
> upper bound on task throughput, not a tight one.

What it does establish, and this is enough: plan retention is a small lever, and it cannot be the
mechanism that closes V1 or V2.

**The fleet is SATURATION-BOUND.** What starves a robot is that the cells it wants are full. So the
thing that must change is **cell demand** -- route-shape, assignment, fleet cap -- not plan
retention. This is the owner's correction, measured: CONTENDED is an observation of saturation, not
a recoverable headroom.
