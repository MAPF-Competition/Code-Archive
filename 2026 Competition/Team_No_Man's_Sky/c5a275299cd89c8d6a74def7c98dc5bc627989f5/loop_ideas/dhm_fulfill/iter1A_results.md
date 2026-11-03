# iter1A results — DHM λ-curve on fulfill-A/B (EPIBTX depth 3)

**Date:** 2026-06-26. **Run:** remote 20260626T221906Z. Source = out_*.json numTaskFinished.
**Command:**
```
PULL_JSON=0 run_remote.sh --scenarios fulfill-A fulfill-B --planners 'EPIBTX(3)' \
  --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE --steps 10000 \
  --parallel 4 --threads 16 --build-jobs 64 \
  --env-sweep 'LORR_EPIBTX_DIJKSTRA_LAMBDA=0,3,6,9,12'
```
Config: EPIBTX d3 STEP, TOPK_HUNGARIAN_GREEDY, GG=ENABLE, 10k ticks, real pDelay,
plan_budget A=5000 / B=900 ms.

## λ-curve (finished tasks = numTaskFinished)

| λ (DIJKSTRA_LAMBDA) | fulfill-A (10000 ag) | fulfill-B (5000 ag) |
|---|---|---|
| 0 (DHM OFF) | 16942 | 25653 |
| 3 | 19870 | **30248** |
| **6 (default)** | **20038** | 30017 |
| 9 | 19955 | 29994 |
| 12 | 19671 | 29515 |

## Findings
- **DHM is a major win on fulfill:** A λ6 vs λ0 = **+18.3%** (20038 vs 16942);
  B λ6 vs λ0 = **+17.0%** (30017 vs 25653). Confirms DHM is the dominant warehouse lever.
- **λ magnitude is SATURATED / flat-topped.** A: λ3..9 within ±0.8% (19870/20038/19955),
  λ12 −1.8% (over-penalty). B: λ3..9 within ±0.8% (30248/30017/29994), peak slightly at λ3.
  → optimum is a broad plateau λ∈[3,6]; **λ is NOT a lever for further gains.** Default 6 is fine
  (A peaks at 6, B at 3 — call it a wash, keep 6).
- **λ=12 cells are markedly slower** (more congestion detours / replanning) — avoid high λ.

## Implication for next iterations
Since λ (penalty magnitude) is maxed, improvement must come from the heatmap's CONTENT / SHAPE
or from REWARD, not from scaling the existing penalty:
1. **iter1B-signal** (next): `STUCK_SIGNAL_MODE=1,0,2` — PRESENCE(default) vs WAIT vs MOVEMENT.
   On warehouse, PRESENCE heats every agent incl. parked/queued at stations; MOVEMENT may sharpen
   the field to real traffic corridors. Directly tests user's "за что штрафовать".
2. **iter1B-decay:** `STUCK_DECAY` + `DECAY_MODE` — forget speed / shape of hotspots.
3. **iter1B-shaping:** `DIJKSTRA_THRESHOLD` / `PENALTY_CAP` — gradient under MAXNORM (station
   spike may crush the rest); cap is the cheap proxy for "robust normalization" code idea.
4. **iter2-reward:** `OBJ_PATH_PROGRESS` on warehouse + tflow reward — user's "поощрять".

λ fixed at 6 for all subsequent sweeps (saves cells; drop λ-dimension from any 3D sweep).
Baseline rows for BENCHMARK_BASELINES: fulfill-A EPIBTX d3 STEP GG=ENABLE λ6 = 20038 (off 16942);
fulfill-B = 30017 (off 25653).
