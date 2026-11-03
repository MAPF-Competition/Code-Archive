# iter1B-decay results — decay function/constant on fulfill (WAIT signal)

**Date:** 2026-06-26. Vehicle: EPIBTX(3) STEP, TOPK_HUNGARIAN_GREEDY, GG=ENABLE, 10k, real pDelay,
p4×t16, λ=6, **signal_mode=0 (WAIT)** anchor. `--env-sweep LORR_EPIBTX_STUCK_DECAY=0.90,0.95,0.99,0.997`
(MULT mode). Source out_*.json. Heatmap decay = movement_heatmap.cpp:20 (v*=decay per tick).

## Results (finished tasks)

| decay (halflife) | fulfill-A (10000) | fulfill-B (5000) |
|---|---|---|
| 0.90 (~6.6 t) | 20150 | 30156 |
| 0.95 (~13.5 t) | 20426 | 30374 |
| **0.99 (~69 t, default)** | **20632** | **30533** |
| 0.997 (~230 t) | 20499 | 30451 |

## Finding
**decay=0.99 (the current default) is the peak for the WAIT signal on BOTH maps.** Faster decay hurts
monotonically (0.90: −2.3% A / −1.2% B) — the WAIT signal is SPARSE (only genuine jams heat cells), so
forgetting too fast loses it. Slower (0.997) slightly hurts (−0.6% A / −0.3% B, stale jams). The
reviewer's "faster decay for stable warehouse hotspots" hypothesis is WRONG.

**→ Decay is NOT a lever** (like λ in iter1A — the magnitude/decay constants are already well-tuned).
Pattern confirmed: the lever is the SIGNAL CONTENT (WAIT), not the penalty magnitude or forget-speed.

## WAIT re-confirmation (decay=0.99 = 3rd WAIT rep)
- fulfill-A: WAIT 20632 vs PRESENCE 20122 (iter1B-signal) = **+2.5%**
- fulfill-B: WAIT 30533 vs PRESENCE 30129 (iter1B-signal) = **+1.3%**
WAIT reps so far — A: 20529, 20632 (+2.0/+2.5% vs 20122); B: 30486, 30533 (+1.2/+1.3% vs 30129).
Consistent → WAIT is a real +1.3-2.5% win. Final 2-run A/B (WAIT vs PRESENCE default) to confirm before ship.

## Next
λ + decay both saturated → pivot to REWARD (idea D, iter2-reward running: obj_path_progress on warehouse
at WAIT anchor) and possibly threshold (gate low-heat). cap is a no-op here (max penalty = λ·scale = 24;
any cap > 24 does nothing — reviewer's {50,100,200} was wrong).
