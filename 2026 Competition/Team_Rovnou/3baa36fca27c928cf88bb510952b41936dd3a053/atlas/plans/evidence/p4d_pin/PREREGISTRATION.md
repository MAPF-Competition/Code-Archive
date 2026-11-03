# P4d PIN — pre-registered predicate and predictions

**Committed BEFORE the held-out results were read.** `git log` proves it: this file lands in its own
commit, and the held-out ABBA logs land in a later one.

## Why a pre-registration at all

P4d wins on room (+14.45%) and orz (+5.09%) and is NULL on the other four. A pin needs a PROPERTY
that predicts that, and with six data points any property can be made to fit — a threshold hunted
between six points is a guess wearing a number. The previous predicate I offered ("maze is a TREE")
was refuted by the map itself. So this one is fixed in advance and tested on instances it has never
seen.

## The property battery, and why no single one works

| map | effect | density | cells/robot | **open** | mean deg | cycles |
|---|---|---|---|---|---|---|
| **room** | **+14.45%** | 0.0411 | 24.3 | **0.975** | 3.73 | 0.865 |
| **orz** | **+5.09%** | 0.0373 | 26.8 | **0.962** | 3.83 | 0.914 |
| maze | -4.01% | 0.0601 | 16.6 | 0.835 | 2.93 | 0.466 |
| random | -0.77% | 0.1085 | 9.2 | 0.935 | 3.55 | 0.773 |
| fulfill | -0.54% | 0.0647 | 15.5 | **0.288** | 2.50 | 0.250 |
| ironmini | +0.05% | 0.0009 | **1108.9** | 0.997 | 3.97 | 0.987 |

**No single property gives a chasm.** ironmini sits on the "winning" side of every STRUCTURAL
property — most open, highest mean degree, most cycles — and is flatly NULL, because at 1109 free
cells per robot nothing ever contends.

## THE PREDICATE

    WIN  iff  open_fraction > 0.9   AND   robots per OPEN cell in [0.02, 0.06]

`open_fraction` = the share of free cells with degree >= 3 (a junction, not an aisle).

**The mechanism, which is what makes it a predicate and not a fit:** an errand-age order decides
WHO GOES FIRST THROUGH A CONTESTED JUNCTION. It can only pay where there is a junction and a
contest.

* In a one-wide **aisle** there is nothing to decide — you cannot overtake. That is **fulfill**: 71%
  corridor, 29% open.
* With no **contention** there is nothing to decide. That is **ironmini**: 1109 free cells per robot.
* And a fleet packed past the point where any order helps simply jams. That is **random** (0.44
  robots per open cell) and **maze**.

## HELD-OUT PREDICTIONS

Every one of these is an instance the predicate has never seen.

| instance | robots | free | open | rob/open | **PREDICTION** |
|---|---|---|---|---|---|
| **orz_lo** | 1800 | 96,603 | 0.962 | **0.0194** | **NULL** |
| fulfill_hi | 5000 | 38,643 | 0.288 | 0.4492 | NULL |
| random_hi | 1500 | 3,687 | 0.935 | 0.4352 | NULL |
| maze_hi | 333 | 666 | 0.835 | 0.5989 | NULL |
| bos | 600 | 47,768 | 0.923 | 0.0136 | NULL |

**`orz_lo` IS THE TEST.** It is the SAME MAP as orz — which wins — with HALF THE FLEET, putting it
just below the contention band. If the predicate is right, the effect DISAPPEARS on a map it already
won on. If orz_lo wins, the predicate is refuted on the spot and does not ship.

The others are weaker: a predicate that says NULL everywhere is cheap to satisfy when everything is
null. orz_lo is the one that can kill it.

## Kill criterion

If ANY held-out instance's ABBA verdict disagrees with the prediction above, the predicate is
REFUTED and P4d ships with a per-instance pin (room, orz) or not at all. No refitting.
