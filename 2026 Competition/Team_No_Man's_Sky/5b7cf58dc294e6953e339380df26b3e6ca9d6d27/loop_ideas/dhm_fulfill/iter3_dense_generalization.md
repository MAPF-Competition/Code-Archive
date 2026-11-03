# iter3 — WAIT signal generalization on dense/random (ship-safety check)

**Date:** 2026-06-26. Vehicle: EPIBTX(3) STEP, TOPK_HUNGARIAN_GREEDY, GG=ENABLE, 10k, real pDelay,
**dense group, p64×t1** (small-map threading). `--env-sweep LORR_EPIBTX_STUCK_SIGNAL_MODE=1,0`.

## Results (finished tasks)

| map | PRESENCE (1, default) | WAIT (0) | Δ | DHM active? |
|---|---|---|---|---|
| rand-A | 14839 | 14730 | −0.7% | yes (RANDOM) |
| rand-B | 6683 | 6689 | +0.1% | yes |
| rand-C | 24019 | 24105 | +0.4% | yes |
| rand-D | 12311 | 12226 | −0.7% | yes |
| **RAND Σ** | **57852** | **57750** | **−0.2%** | — |
| maze-A | 423 | 398 | −5.9% | NO (gated off) |
| maze-B | 870 | 739 | −15.1% | NO |
| room-A | 1490 | 1628 | +9.3% | NO |
| room-B | 745 | 745 | +0.0% | NO |

## Finding
**On random (DHM-active) WAIT is NEUTRAL: −0.2% Σ, all four within ±0.7% (noise).** The maze/room swings
are PURE bench noise, NOT a signal effect: on non-RANDOM/non-WAREHOUSE maps both the additive-stuck and
DHM gates are off (random_only) → `collect_movement_heatmap_from_execution` returns early (executor_dispatch.cpp:463)
→ signal_mode is INERT there. The huge % are tiny-denominator artifacts (maze-A = 423 tasks; ±25 tasks = 6%).

## Conclusion — WAIT is a safe global default
signal_mode only affects maps where the heatmap is collected = RANDOM + WAREHOUSE. Measured both:
- **WAREHOUSE (fulfill): WAIT +1.3-2.5%** (multi-rep: A 20038/20122 PRESENCE → ~20570 WAIT; B 30017/30129 → ~30520).
- **RANDOM (dense): WAIT −0.2% (neutral)**.
- Everywhere else (simple/tunel/maze/room/orz/iron/bos): DHM off → signal_mode byte-inert.

→ **Changing the compiled default `stuck_signal_mode` 1 (PRESENCE) → 0 (WAIT) is a safe ship:** gains
warehouse, no random regression, inert elsewhere. Reversible via `LORR_EPIBTX_STUCK_SIGNAL_MODE=1`.
Next: flip the default in config.hpp, verify compiled default reproduces WAIT numbers, then PR.
