# GG warehouse iter2 — penalty (one-way bias strength) sweep — within-noise (rep1 +2.26% was NOISE)

**Date:** 2026-06-27. 2-run, EPIBTX(3) STEP, BACKGROUND+reassign, GG=ENABLE, 10k, p4×t16.
`LORR_GG_WAREHOUSE_PENALTY` (discouraged-direction edge cost; default 90, ok=20 ⇒ 4.5x soft one-way bias).
Tests the GG-highway hypothesis cheaply: does a stronger/weaker one-way bias help fulfill?

## Results (finished tasks, Δ vs same-run penalty=90 baseline)
| penalty | rep1 A | rep1 B | rep2 A | rep2 B |
|---|---|---|---|---|
| 20 | — | — | −0.58% | −0.17% |
| **40** | **+2.26%** | +0.08% | **+0.19%** | −0.03% |
| 90 (default) | base | base | base | base |
| 200 | +0.41% | +0.08% | — | — |
| 400 | −0.11% | +0.09% | — | — |

## Verdict — WITHIN NOISE; rep1's +2.26% on fulfill-A was a NOISE SPIKE
The session's only borderline-positive single-run signal (rep1 fulfill-A penalty=40 +2.26%, the largest delta
seen) **did NOT replicate**: rep2 gave +0.19% (same config, same-run baseline). The swing +2.26% → +0.19%
between two runs is the textbook BACKGROUND-scheduler noise signature (fulfill 1-run ~1-3%). penalty=20 is even
slightly negative (−0.58% A). fulfill-B flat-to-slightly-negative both reps. **The 2-run rule did its job —
it caught the noise spike before it became a false-positive ship.** No GG penalty value beats the default 90
outside noise.

## Conclusion — GG fully exhausted (both axes); GG-highway now LOW-EV
GG warehouse is tuned on BOTH axes: col_sections (iter1, flat) AND penalty/one-way-bias-strength (iter2,
within-noise). Stronger one-way bias (200/400) is neutral; weaker (20/40) is noise/negative. **This also
weakens the high-effort GG-highway-redesign case**: the cheap penalty proxy refuted both directions (stronger
≠ better, weaker = noise), so a structural one-way redesign is now low-EV, not the literature-promised win on
this map/planner. Default penalty=90 stays.

**Session fulfill-throughput status (iter10-12, FINAL): combined-flagship is at a knob-tuning local optimum.**
Cheap levers exhausted+verified across DHM (env+code, PR#10 neg), scheduler regret (PR#11 neg), GG col_sections
(flat) + penalty (2-run within-noise). The 2-run discipline prevented one false-positive (penalty=40). Remaining
EV: ONLY the bitset/uint16-reservation speed-refactor (orthogonal — LNS iteration count, not routing; coin-flip,
high-effort). GG-highway and CONGESTION_GREEDY(S-track) are low-EV/out-of-scope. Knob-tuning is done.
