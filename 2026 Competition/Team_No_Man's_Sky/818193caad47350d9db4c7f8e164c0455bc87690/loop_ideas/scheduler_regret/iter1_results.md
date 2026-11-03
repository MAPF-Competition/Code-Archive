# scheduler iter1 RESULTS — regret-ordered greedy heap — WITHIN-NOISE NEUTRAL (flag active, throughput-inert)

**Date:** 2026-06-27. Branch `scheduling-14/topk-greedy-regret-order`. **Run:** remote (build rc=0, 4/4 cells).
EPIBTX(3) STEP, TOPK_HUNGARIAN_GREEDY (BACKGROUND+reassign), GG=ENABLE, 10k, real pDelay, p4×t16,
plan_budget A=5000/B=900. Source = `logs/benchmark_results.csv` finished tasks. Single run (verdict
clear from magnitude; see below why a 2nd run can't change it).

**Command:**
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --planners 'EPIBTX(3)' \
  --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE --steps 10000 \
  --parallel 4 --threads 16 --build-jobs 64 \
  --env-sweep 'LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER=0,1'
```

## Results (finished tasks, same-run baseline regret=0)
| map | regret=0 (baseline) | regret=1 | Δ% |
|---|---|---|---|
| fulfill-A | 20556 | 20590 | **+0.17%** |
| fulfill-B | 30542 | 30579 | **+0.12%** |

Baseline cells (20556 / 30542) ≈ known WAIT baseline (~20565 / ~30540) → **default-off path byte-identical ✓**.

## Diagnostic — the flag IS active (not an inert-flag artifact)
The CSV lacks greedy-specific stats (solve_heap_pushed/mode_used), but `scheduler.active.solve_ms_avg`
drops **consistently** with regret=1 on BOTH maps: fulfill-A 187.5→174.7 ms (−7%), fulfill-B 48.4→45.8 ms
(−5%). An inert flag (greedy path never taken) could not systematically lower scheduler solve time on two
independent maps. So the greedy heap path IS exercised on fulfill (free_robots ≥ threshold=2000 under
reassign_cap=3000), and regret-ordering converges the heap faster (high-regret robots assigned first →
fewer re-pushes). assigned_agents unchanged (~9965 / ~4996). The flag does exactly what it should.

## Verdict — ACTIVE but THROUGHPUT-NEUTRAL (within noise)
+0.17% / +0.12% are an **order of magnitude below** the fulfill 1-run noise floor (~1-3%, BACKGROUND
scheduler non-deterministic). Consistent positive sign + faster solve confirm the lever works mechanically,
but the throughput effect is **not measurable as a win** — a 2nd run cannot promote a 0.15% delta past a
1-3% noise band, so it has no decision value here (this is not a near-boundary borderline case).

**Why so small (mechanism):** greedy-assignment myopia is NOT a meaningful fulfill-throughput bottleneck.
The BACKGROUND scheduler re-runs assignment every window with reassignment (the shipped +56% fulfill-A
lever), so any myopic greedy choice is continuously corrected over the run — regret-ordering only changes
*which* near-equivalent assignment happens *this* window, which the next reassignment window would fix
anyway. On fulfill's distributed endpoint field (35k distinct endpoints, scout-verified) most robots have
many similar-distance options → low per-robot regret → reordering barely changes the assignment set.

## Conclusion — keep default-off, [negative]/within-noise
Confirms the completeness-critic scout's verdict that scheduler tuning on the combined flagship is done.
Assignment *quality* (regret) is not the fulfill lever; reassignment already extracts it. The faster
scheduler solve (−5-7%) is a real but irrelevant side effect (scheduler isn't the throughput bottleneck;
it runs in BACKGROUND with spare budget — solve_budget_remaining ~890ms of ~900). Lever stays default-off
(flagship byte-identical). The global-fallback regret variant (scout's secondary) handles only ~35 leftover
robots/window → even smaller effect, not worth a build. **Cross out: greedy-assignment regret-ordering for
fulfill throughput.** Combined-flagship fulfill near-exhausted; remaining EV is high-effort (GG-highway,
bitset-reservation) or S-track (CONGESTION_GREEDY).
