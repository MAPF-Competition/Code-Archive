# iter7 — WAIT vs PRESENCE on FLAGSHIP EPIBTX_LNS(4) — MIXED / within noise

**Date:** 2026-06-26. The submission uses EPIBTX_LNS (not the research vehicle EPIBTX(3)), so validate the
shipped default change (signal_mode 1→0) on the flagship. EPIBTX_LNS(4) STEP, TOPK_HUNGARIAN_GREEDY,
GG=ENABLE, 10k, p4×t16. `--env-sweep LORR_EPIBTX_STUCK_SIGNAL_MODE=1,0`. Source out_*.json.

## Results (finished tasks) — rep 1

| map | PRESENCE (1) | WAIT (0) | Δ |
|---|---|---|---|
| fulfill-A (10000) | 18974 | 18749 | **−1.2%** |
| fulfill-B (5000) | 35264 | 35688 | **+1.2%** |
| net | 54238 | 54437 | +0.4% |

## Finding — WAIT benefit WASHES OUT on the flagship LNS (yellow flag)
On plain EPIBTX(3) WAIT was consistently +2.4% A / +1.5% B (multi-rep). On EPIBTX_LNS(4) it's MIXED:
A −1.2%, B +1.2%, net +0.4% — **within fulfill 1-run noise (~1-3%)**, and the A sign FLIPPED.

**Hypothesis:** LNS destroy/repair re-optimizes the plan on top of EPIBTX, partially compensating for the
DHM heuristic's signal quality — so PRESENCE vs WAIT matters less once LNS polishes. The DHM-signal lever
that's clear on plain EPIBTX shrinks under LNS.

## Implication — honest downgrade
The CORE research finding (WAIT > PRESENCE for the DHM on EPIBTX(3), the user's vehicle) is solid. But the
DEFAULT-CHANGE's SUBMISSION impact (flagship LNS) is UNCONFIRMED — within noise, possibly neutral, possibly
a small A-regression. Need a 2nd LNS rep (iter8, running) to resolve sign. PR status downgraded to [in
process] until flagship resolved. If iter8 confirms LNS-neutral/positive → keep the default change (safe +
helps plain EPIBTX). If iter8 confirms LNS-A regression → revert the global default, keep WAIT as an
EPIBTX(3)-only finding (env-flag), since submission runs LNS.
