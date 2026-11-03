# Iter 3 — source_weight sweep → PROMISING (sw>5 helps high-volume rand-C/D), needs confirm

Candidate: Idea 1/13 — `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT` retune (knob, zero-code, zero-risk). sw=5 is
the inherited default from an old MSEPIBTX no-reassign sweep, never tuned under EPIBTX+reassign+BACKGROUND.
Sweep {3,5,7,9}, dense, p16×t1, 10k. test id 0..3. **sw=5 (test id 1) = current default = within-run baseline.**
Raw: `iter3_sw_sweep.csv`.

## finished by source_weight
| scenario | sw3 | sw5 (def) | sw7 | sw9 |
|---|--:|--:|--:|--:|
| maze-A | 410 | 400 | 420 | 402 |
| maze-B | 851 | 764 | 890 | 838 |
| room-A | 1458 | 1450 | 1440 | 1450 |
| room-B | 790 | 788 | 775 | 767 |
| rand-A | 12490 | 12798 | 12534 | 12500 |
| rand-B | 5518 | 5478 | 5522 | 5506 |
| rand-C | 19841 | 19610 | 19928 | **20071** |
| rand-D | 10694 | 10456 | 10634 | **10750** |
| **Σ8** | 52052 | **51744** | 52143 | **52284** |

Σ8 vs sw5: sw3 +0.60%, sw7 +0.77%, **sw9 +1.04%**.

## Read: PROMISING but not yet confirmed — sw>5 helps the high-volume random maps
- **Real per-map signal (above per-cell noise ~1%):** rand-C sw9 +2.4%, rand-D sw9 +2.8% (both rise
  monotonically with sw); rand-B ~flat-positive. These two maps are 30k/52k = 58% of Σ8. Counter: rand-A
  prefers sw=5 (sw9 −2.3%). Net over the 4 rand maps at sw9 ≈ +457 tasks (rand-C+D +755 vs rand-A −298).
- **Caveat — between-run noise:** "default config" Σ8 across 4 runs today = 52307/52298/52195/51744
  (iter0 / DHM-λ0 / refine-it0 / sw5-now), range ~1.08%. This run's sw5 cell (51744) is a LOW draw, so
  the "+1.04% sw9 vs sw5" overstates it; vs the default MEAN (~52136), sw9 is only +0.28%. The robust
  evidence is the WITHIN-run per-map rand-C/D trend, not the Σ8 headline.
- Mechanism (plausible): higher sw weights the robot→pickup leg more → prioritizes "nearest robot to
  pickup" → faster task starts on congested rand-C/D → more finished. sw=5 (old no-reassign default)
  looks under-weighted for the current stack.

## ⚠️ sw is a GLOBAL knob (NOT random-only) → affects fulfill-A too. Must verify before adopting.
## Plan
- **Iter 4:** extend sweep up `sw={5,9,13,17}` on dense — find the peak + re-sample sw5/sw9 for the
  noise check (is the rand-C/D rise monotonic or does it peak?).
- Then: 3-run median of the winning sw vs sw5 on dense (delta ~1% is at the noise edge), AND test the
  winning sw on **fulfill-A** (global knob — adopt only if no fulfill regression beyond ~3%).
- Adopt as new default `source_weight` only if it beats sw5 beyond noise on dense AND ≥neutral on fulfill-A.
