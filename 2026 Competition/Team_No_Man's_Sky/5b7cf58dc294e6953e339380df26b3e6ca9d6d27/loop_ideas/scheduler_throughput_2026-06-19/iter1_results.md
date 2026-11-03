# Iter 1 — results: DHM congestion λ-sweep → REJECTED (no win)

Candidate: Idea 2 — scheduler-DHM congestion, `LORR_TOPK_HUNGARIAN_DHM_LAMBDA={0,3,6,9,12}` (knob,
default-off, RANDOM_ONLY). Command (one dense run, 40 cells, p16×t1, 10k, real delay):
```
./scripts/run_remote.sh --scenarios dense --planners EPIBTX --guidances ENABLE --executors PRIORITY_TPG \
  --schedulers TOPK_HUNGARIAN_GREEDY --env-sweep LORR_TOPK_HUNGARIAN_DHM_LAMBDA=0,3,6,9,12 \
  --steps 10000 --parallel 16 --threads 1
```
Raw: `iter1_dhm_sweep.csv`. `test id` 0..4 = λ {0,3,6,9,12}. λ active only on RANDOM maps
(rand-A/B/C/D); maze/room byte-identical-modulo-async-noise (DHM RANDOM_ONLY, topk:209).

## finished by λ
| scenario | λ0 | λ3 | λ6 | λ9 | λ12 | note |
|---|--:|--:|--:|--:|--:|---|
| maze-A | 398 | 408 | 408 | 408 | 398 | λ inactive (noise) |
| maze-B | 876 | 797 | 810 | 763 | 771 | λ inactive — **14% spread = async noise** |
| room-A | 1430 | 1461 | 1414 | 1432 | 1387 | λ inactive (noise ~5%) |
| room-B | 791 | 767 | 762 | 771 | 786 | λ inactive (noise ~4%) |
| rand-A | 12645 | 12508 | 12383 | 12358 | 12414 | **λ active — monotonic penalty −1.1…−2.3%** |
| rand-B | 5512 | 5509 | 5452 | 5504 | 5468 | λ active — flat/slightly worse |
| rand-C | 19966 | 19893 | 19945 | 19674 | 20000 | λ active — noisy ~0 (anchor +6.45% did NOT reproduce) |
| rand-D | 10680 | 10797 | 10709 | 10719 | 10792 | λ active — slightly + (within noise) |
| **Σ8** | **52298** | 52140 | 51883 | 51629 | 52016 | all λ>0 **≤ λ0** |
| **Σrand4** | **48803** | 48707 | 48489 | 48255 | 48674 | all λ>0 **≤ λ0** |

Σ8 vs λ0: λ3 −0.30%, λ6 −0.79%, λ9 −1.28%, λ12 −0.54%. Σrand4 vs λ0: −0.20/−0.64/−1.12/−0.26%.

## Verdict: REJECT — keep `dhm_lambda=0` (already the default; no code change, no regression)
- **No λ improves Σ8 or Σrand4** — every λ>0 is at-or-below λ0. The DHM congestion term provides no net
  throughput benefit under the frozen config; rand-A gets a consistent small penalty.
- The historical 1-run **rand-C +6.45% anchor does NOT reproduce** (rand-C λ6 = −0.1%): it was noise /
  a different older baseline (rand-C base 18375 there vs ~20000 here). §7's "open lever, not a settled
  win" caveat resolves to **not a win** under EPIBTX+GG-ENABLE+BACKGROUND.
- Parked default-off with this evidence. Decision is single-run but well-supported: 4/4 λ values ≤ λ0
  on two aggregates, monotonic rand-A penalty, anchor fully absent → a 3-run median would not flip this
  to a clear win. Don't re-propose DHM-congestion for the scheduler without a new mechanism.

## Methodology note (important for the campaign)
The BACKGROUND async worker makes the sim **non-deterministic cell-to-cell** (schedule depends on
worker-thread timing vs tick deadlines). The 5 λ-inactive maze/room cells are 5 i.i.d. samples of the
SAME config and reveal the real within-run noise band: **maze-B ±~7% (763–876!), room ±2.5–5%**, rand
maps much tighter (rand-C λ0 19966 vs iter0 20103 = −0.7%). ⇒ small dense-Σ8 single-run deltas (<~1.5%)
are noise; maze/room are too noisy to read per-cell. Weight conclusions toward the high-count rand maps
and use within-run baselines (a λ=0 / flag-off cell in the SAME run), not cross-run.

## Next: Iter 2 = runner-up Ideas 8+9 — LNS-style refine pass grafted onto TOPK + abort-on-fresh (code, default-off).
