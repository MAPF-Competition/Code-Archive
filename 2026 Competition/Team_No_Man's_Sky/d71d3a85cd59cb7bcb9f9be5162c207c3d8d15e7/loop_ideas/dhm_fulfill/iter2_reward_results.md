# iter2-reward results — obj_path_progress ("reward goal-directness") on fulfill — NEGATIVE

**Date:** 2026-06-26. Vehicle: EPIBTX(3) STEP, TOPK_HUNGARIAN_GREEDY, GG=ENABLE, 10k, real pDelay,
p4×t16, **signal_mode=0 (WAIT)** anchor, `OBJ_PATH_PROGRESS_RANDOM_ONLY=false` (un-gate for warehouse).
`--env-sweep LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA=0,1,2`. obj_path_progress (epibtx_score.cpp:114-144)
subtracts λ·(HM-distance reduced per FORWARD step) from dist → rewards ops that go STRAIGHT to goal.

## Results (finished tasks)

| obj_path_progress λ | fulfill-A (10000) | Δ | fulfill-B (5000) | Δ |
|---|---|---|---|---|
| **0 (off = WAIT baseline)** | **20558** | — | **30553** | — |
| 1 | 19709 | −4.1% | 29046 | −4.9% |
| 2 | 19103 | −7.1% | 25631 | **−16.1%** |

(λ=0 = WAIT baseline 20558/30553 ≈ prior WAIT reps 20632/30533, validates.)

## Finding — idea D "reward goal-directness" is ANTAGONISTIC to DHM
obj_path_progress reward **monotonically and severely HURTS** on both warehouse maps (−4 to −16%, worse
with stronger λ). Root cause: it rewards ops that REDUCE HM-distance (go straight toward goal) — which is
EXACTLY what the DHM tries to PREVENT. The DHM's whole job on warehouse is to make agents DETOUR around
congestion; rewarding directness pulls them back into the jams, collapsing throughput. The two mechanisms
are direct opponents.

**→ The user's idea D in the "reward going straight to goal / not deviating" form does NOT work for
warehouse — and now we understand why: goal-directness IS congestion on dense warehouse traffic.**

## What this leaves for idea D
The OTHER reading of idea D — reward FLOW (cells the agent moved smoothly through, not waited) rather than
goal-directness — is different and untested. But it's hard in the DHM: Dijkstra needs edges ≥0, so a
cell-level flow-reward can at best floor a cell's penalty at 0 (= same as neutral), not push it below
neutral. The only sub-zero path is op-level (subtract from dist), and the op-level reward we have
(obj_path_progress) is the goal-directness one that fails. tflow_reward (ribbon-alignment) likely shares
the antagonism (ribbon ≈ direct path). So idea D is **deferred / likely a dead end** within DHM.

## Verdict / state of the campaign
Levers tested on fulfill: λ (saturated), decay (saturated, 0.99 optimal), reward (negative), **signal_mode
= the ONLY win (WAIT +1.3-2.5%)**. Next: iter3 confirms whether WAIT generalizes to the other DHM-active
family (dense/random) → decides global default signal_mode 1→0, or fulfill-gated. Then final 2-run A/B +
PR.
