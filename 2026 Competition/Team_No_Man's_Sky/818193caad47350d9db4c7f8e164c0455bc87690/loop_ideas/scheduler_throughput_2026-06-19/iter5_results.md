# Iter 5 — fulfill-A gate + 3rd dense sample → sw=9 is WITHIN NOISE, NOT adopted (reverted to sw=5)

## fulfill-A gate (sw is GLOBAL — must not regress the large map)
`LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT={5,9}`, fulfill-A, p1×t16, 10k. Raw: `iter5_fulfillA_sw.csv`.
| sw | fulfill-A finished | throughput | sched errors | wall (s) |
|---|--:|--:|--:|--:|
| 5 | 19700 | 1.970 | 187 | 668 |
| 9 | 19870 | 1.987 | 167 | 664 |
sw9 +0.86%, fewer errors — no regression (but within fulfill ~1–3% noise → neutral).

## 3rd dense within-run sample (sw={5,9}) — the verdict-changer. Raw: `iter5_dense_confirm.csv`
| | sw5 | sw9 | Δ |
|---|--:|--:|---|
| dense Σ8 | 51836 | 51861 | **+0.05%** |

## All dense within-run sw9−sw5 deltas (3 samples) → NOISE, no stable signal
| sample | sw5 Σ8 | sw9 Σ8 | Δ | "driver" map |
|---|--:|--:|--:|---|
| Iter3 | 51744 | 52284 | +1.04% | rand-C/D (+2.4/+2.8%) |
| Iter4 | 51499 | 52304 | +1.56% | rand-A (+6.0%) |
| Iter5 | 51836 | 51861 | +0.05% | maze-B (+6.4%) |

The Δ ranges 0.05–1.56% and the "driver" map FLIPS every run (rand-C/D → rand-A → maze-B) — the
hallmark of noise, not signal. Even rand-C (38% of volume, ~1% per-cell noise) is unstable across the
three: sw9 vs sw5 = +2.4% / +0.3% / +0.5% (the +2.4% is an outlier). Mean dense Δ ≈ +0.9% but with a
spread that straddles 0 → **the sw9 effect is within the noise band; it is NOT a beyond-noise win.**

## Verdict: NOT adopted — reverted kDefaults to sw=5 (explicit, documented; not a silent rollback)
- Per the project rule "improvement must be beyond noise (else 3-run median)": I effectively did a 3-run
  dense comparison → inconsistent (0.05–1.56%) → cannot confirm a win. Changing the flagship default on a
  within-noise result is exactly the anti-pattern to avoid. **sw=5 retained.**
- sw=9 had a weak positive LEAN (4/4 measurements ≥0: dense +1.04/+1.56/+0.05, fulfill +0.86; fewer
  fulfill errors) and sw=5 is an inherited (MSEPIBTX no-reassign) default — so sw=9 is *plausibly* a
  tiny real gain, but the magnitude is sub-noise and unmeasurable here. If revisited, settle with a
  dedicated multi-run median (≥5 runs) of sw5-vs-sw9 holding everything else fixed.
- Compile check: the dense confirm run BUILT successfully → the committed Iter-2 refine changeset
  compiles on remote (the sw=9 kDefaults edit was reverted, so HEAD = refine code + sw=5).
- Peak of the curve was nominally sw=9 (sw13/17 decline), so if a higher sw is ever adopted, 9 is the value.

## Campaign status after Iter 5
No beyond-noise scheduler win found. 4 levers ruled out with evidence: DHM-congestion (rejected),
LNS-refine (parked default-off, infra retained), stability_bonus (refuted by prior bench data),
source_weight (within-noise). The flagship (TOPK + reassign + guard=6 + BACKGROUND) is well-tuned;
remaining headroom is small. Unexplored: the reassign-policy idea lens (its Iter-1 agent crashed on an
API error) — the natural next area if continuing.
