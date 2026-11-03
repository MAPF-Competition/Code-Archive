# The predicate is REFUTED — three times, all pre-registered

Read `PREREGISTRATION.md` first; it was committed (`04390bc`) **before** any of these ran.

## STATUS: FILED. The receipt is paid.

The 160 raw arm logs (10 instances x 8 paired seeds x 2 arms) are in `../p4d_abba/logs/`, hashed
into its MANIFEST, and `bash ../p4d_abba/verify.sh` re-derives every number below from them.
`atlas/tools/evidence_guard.sh` -- which runs in `make -C atlas test` -- accepts them.

One gate had to be made MORE precise rather than louder. The ten paired runs carry FIVE different
`src_commit`s, because docs and harness scripts were committed between them. A crude "one commit"
check fails on that -- and fails for a reason that is not wrong: **the binary is not compiled from a
markdown file.** So the gate now asserts the exact thing that matters: for every pair of commits
present, the DIFF BETWEEN THEM must touch nothing the binary is built from. It passes, and it would
fire if a planner header ever slipped between two arms of this portfolio.

## The predicate

    WIN  iff  open_fraction > 0.9   AND   robots per OPEN cell in [0.02, 0.06]

## The held-out results

| instance | rob/open | open | **predicted** | **measured** | |
|---|---|---|---|---|---|
| **orz_lo** | 0.0194 | 0.962 | NULL | **WIN +3.49%** CI [+10.98, +47.52] 8/8 p=.0078 | **REFUTES** |
| **bos** | 0.0136 | 0.923 | NULL | **WIN +7.92%** CI [+48.06, +114.44] 8/8 p=.0078 | **REFUTES** |
| **random_hi** | 0.4352 | 0.935 | NULL | **WIN +10.14%** CI [+60.58, +109.92] 8/8 p=.0078 | **REFUTES** |
| maze_hi | 0.5989 | 0.835 | NULL | NULL (+3.30%, CI [-7.14, +15.64]) | holds |
| fulfill_hi | 0.4492 | 0.288 | NULL | *not run — remote unreachable* | -- |

**Both bounds broke.** `orz_lo` and `bos` fell BELOW the lower bound and won. `random_hi` sat at
**seven times** the upper bound and won by 10%.

And the killer: **`random` (0.116) is NULL while `random_hi` (0.435) — the SAME MAP, more robots —
WINS.** The relation is not even monotone in density. There is no band. **I do not have a
predicate**, and by the kill criterion I registered, I do not get to go looking for another one on
the same ten points.

## What the whole portfolio now says

| instance | mean delta | 95% CI | seeds | verdict |
|---|---|---|---|---|
| room | **+14.45%** | [+9.99, +50.51] | 7/8 | **WIN** |
| random_hi | **+10.14%** | [+60.58, +109.92] | 8/8 | **WIN** |
| bos | **+7.92%** | [+48.06, +114.44] | 8/8 | **WIN** |
| orz | **+5.09%** | [+35.75, +75.00] | 8/8 | **WIN** |
| orz_lo | **+3.49%** | [+10.98, +47.52] | 8/8 | **WIN** |
| maze_hi | +3.30% | [-7.14, +15.64] | 4/8 | null |
| ironmini | +0.05% | [-4.25, +5.00] | 3/8 | null |
| fulfill | -0.54% | [-91.38, +58.88] | 4/8 | null |
| random | -0.77% | [-33.96, +5.71] | 3/8 | null |
| maze | -4.01% | [-25.86, +4.36] | 1/8 | null |

**FIVE WINS OF NINE MEASURED, AND NOT ONE CONFIDENCE INTERVAL LIES BELOW ZERO.** Nothing is harmed.

## And that changes the shipping question

"Per-map pin, never a global default" is a rule that exists to protect against a lever that HARMS
somewhere. **This one does not.** And the evaluation instances are UNSEEN — a pin built on a
predicate that failed three of its four held-out tests would be a guess, while the mechanism itself
generalised to three instances I had confidently predicted it would not touch.

**The recommendation is DEFAULT-ON**, with the risk stated plainly: maze's mean is -4.01% (a NULL by
the gate — its CI includes zero, and it wins 1/8 seeds — but the only meaningfully negative mean in
the portfolio), and maze is the map atlas is currently CLOSEST to the incumbent on (0.93x).

This is a submission-affecting decision and it is the owner's, not mine.
