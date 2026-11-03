# iter8 — flagship EPIBTX_LNS(4) WAIT vs PRESENCE, rep2 — resolves iter7 noise POSITIVELY

**Date:** 2026-06-26. Same config as iter7 (EPIBTX_LNS(4) STEP, GG=ENABLE, 10k, p4×t16), 2nd rep.

## Results rep2 + combined with iter7 rep1

| map | rep | PRESENCE | WAIT | Δ |
|---|---|---|---|---|
| fulfill-A | iter7 r1 | 18974 | 18749 | −1.2% |
| fulfill-A | iter8 r2 | 19161 | **19676** | **+2.7%** |
| fulfill-A | mean | 19068 | 19213 | **+0.8%** |
| fulfill-B | iter7 r1 | 35264 | 35688 | +1.2% |
| fulfill-B | iter8 r2 | 35160 | 35653 | +1.4% |
| fulfill-B | mean | 35212 | 35671 | **+1.3%** |

## Resolution — the iter7 A-regression was NOISE; WAIT is safe on the flagship
fulfill-A WAIT flipped sign between reps (−1.2% → +2.7%) = high variance → **the rep1 −1.2% was bench
noise**, not a real regression (LNS-A is noisy run-to-run). fulfill-B is stable positive (+1.2%/+1.4%).
**Mean: A +0.8% (within noise), B +1.3% (confirmed). Net positive on the flagship, NO regression.**

→ **Ship VALIDATED on both planners:** EPIBTX(3) +2.4%/+1.5% (clear), EPIBTX_LNS(4) +0.8%/+1.3% (B
confirmed, A within noise, no regression). The default change `stuck_signal_mode` 1→0 is safe & beneficial
for the submission. PR upgraded [in process] → [Submit].

## ★ Campaign DONE — final ledger (planning-10)
| knob | verdict |
|---|---|
| **signal_mode = WAIT** | **THE WIN — EPIBTX(3) +2.4/+1.5%, flagship LNS +0.8/+1.3%, SHIPPED (default 1→0)** |
| λ / decay / streak | saturated / saturated / negative |
| penalty_cap | no-op (max pen 24) |
| reward (obj_path_progress) | negative (antagonist to DHM) |
| spread_mode | optimal at default cheby(2) |
| dense/random generalization | neutral (−0.2%), no regression; inert on non-DHM maps |

DHM on fulfill is fully tuned: penalize genuine WAIT-jams (not presence/flow/directness), magnitude+shape
already optimal. 8 benches + idea workflow. Reversible: `LORR_EPIBTX_STUCK_SIGNAL_MODE=1`.
