# Iter 4 — source_weight curve (extend up) → peak at sw=9; per-map is noise, Σ8(sw9) stable

Sweep `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT={5,9,13,17}`, dense, p16×t1, 10k. sw=5 (test id 0) = current
default = within-run baseline. Raw: `iter4_sw_sweep.csv`.

## finished by source_weight
| scenario | sw5 | sw9 | sw13 | sw17 |
|---|--:|--:|--:|--:|
| rand-A | 11956 | 12670 | 12267 | 12180 |
| rand-B | 5485 | 5459 | 5425 | 5386 |
| rand-C | 19882 | 19935 | 20040 | 19887 |
| rand-D | 10741 | 10684 | 10460 | 10500 |
| maze-A | 398 | 394 | 422 | 405 |
| maze-B | 871 | 842 | 771 | 837 |
| room-A | 1386 | 1531 | 1432 | 1444 |
| room-B | 780 | 789 | 784 | 753 |
| **Σ8** | 51499 | **52304** | 51601 | 51392 |

Σ8 vs sw5: **sw9 +1.56%**, sw13 +0.20%, sw17 −0.21%. Σrand4 vs sw5: sw9 +1.42%, sw13 +0.27%, sw17 −0.23%.

## Read: peak at sw=9; aggregate Σ8(sw9) is the stable signal, per-map attribution is noise
- **Curve peaks at sw=9** then declines (sw13/17 fall back toward sw5). So sw=9 is the candidate optimum.
- **sw9 Σ8 is remarkably stable run-to-run:** Iter3 52284, Iter4 52304 (Δ 0.04%). And in BOTH sweeps
  sw9 > sw5 within-run (+1.04%, +1.56%). Consistent direction → sw9 ≈ +1% over sw5 on dense.
- **Per-map attribution is NOISE** (flips between runs): Iter3 said rand-C/D drive it (+2.4/+2.8%) and
  rand-A hurts (−2.3%); Iter4 says rand-A drives it (+6.0%) and rand-C/D flat. Opposite stories ⇒ the
  per-cell async-timing + CPU-contention noise dominates per-map; only the Σ8 aggregate is trustworthy.
- **Caveat:** the sw-sweep runs' sw5 cells (51744, 51499) are systematically lower than the standalone
  default-config Σ8 (52195–52307). Likely a contention/regime difference (32 cells × 2 waves vs other
  neighbor mixes affecting BACKGROUND-worker timing). ⇒ trust the WITHIN-run sw9−sw5 delta, not cross-run absolutes.

## Decision pending: sw=9 is PROMISING (~+1% dense), but sw is a GLOBAL knob → gated on fulfill-A
Iter 5 launched: **fulfill-A sw={5,9}** (p1×t16, the gate). Adopt sw=9 as the new default `source_weight`
only if it does NOT regress fulfill-A beyond ~3% noise (ideally ≥ sw5). If fulfill regresses → reject
(keep sw=5). If neutral-or-better → adopt sw=9 (campaign's first real win, ~+1% dense at no fulfill cost).
