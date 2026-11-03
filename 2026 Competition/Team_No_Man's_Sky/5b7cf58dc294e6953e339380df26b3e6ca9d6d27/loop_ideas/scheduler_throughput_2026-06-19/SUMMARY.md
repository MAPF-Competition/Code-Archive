# Scheduler-throughput campaign 2026-06-19 — outcome summary

Frozen config: planner EPIBTX, guidance GG ENABLE, executor PRIORITY_TPG, scheduler
TOPK_HUNGARIAN_GREEDY·BACKGROUND, 10k ticks, real delay. Goal: maximize numTaskFinished of the
SCHEDULER on dense (Σ8) and fulfill-A. Method: multi-agent idea→review (Workflow) → implement → bench
(run_remote) → evaluate → commit, iterated.

## Baselines (Iter 0, this frozen config)
- dense Σ8: TOPK **52307** ≥ LNS 51739 (+1.1%, noise) → flagship stays TOPK.
- fulfill-A: TOPK **19806** ≥ LNS 19621 (+0.94%, noise) → TOPK on the large map too.
- (Correction: scheduler ~13.8ms/call under clean p1×t16; the old "216ms" was p2×t16 CPU-oversubscription.)

## Iterations
| iter | lever | result | decision |
|---|---|---|---|
| 1 | scheduler-DHM congestion (λ-sweep) | all λ>0 ≤ λ0; rand-C +6.45% anchor did NOT reproduce | REJECTED (dhm_lambda=0) |
| 2 | LNS-refine pass grafted on TOPK | dense Σ8 flat (±0.6%, noise); maze-B +12% didn't reproduce | PARKED default-off (reversible infra kept) |
| 3-5 | source_weight retune | dense sw9 within-noise (+1.04/+1.56/+0.05% over 3 runs); fulfill +0.86% noise | NOT adopted, sw=5 retained (reverted) |
| 6-9 | bg_reassign_guard → **RANDOM-gated guard=3** | monotonic dense peak at g3; global g3 regresses fulfill (−1%, 9× errors) → gated to RANDOM | **ADOPTED** (kDefaults bg_reassign_guard_random=3) |

## Net change shipped
- **`bg_reassign_guard_random = 3`** (new flag, RANDOM-only): dense rand maps **Σrand4 +0.88%** (all 4
  rand +, rand-C robust +1.1%×2 runs); fulfill/iron/maze/room **byte-identical** (gate = map_type==RANDOM).
  Modest (~+0.8% dense) but consistent + ZERO downside; reversible (`LORR_SCHEDULER_BG_REASSIGN_GUARD_RANDOM=0`).
- Reusable default-off infra: `LORR_TOPK_HUNGARIAN_REFINE_ITERS/_K` (LNS-refine pass), per-phase
  scheduler timing metrics, DHM-in-BACKGROUND race fix (all from the initial commits).

## Conclusion
The flagship (TOPK + reassign + guard=6 + BACKGROUND) is well-tuned; the only beyond-trivial scheduler
lever found was loosening the reassign guard on RANDOM maps (now shipped, gated). DHM/refine/sw/global-low-guard
all ruled out with evidence. Diminishing returns reached.

## Untested / next options (if continuing)
- `LORR_SCHEDULER_BACKGROUND_TL_MS` (worker frequency) sweep — likely low-EV (scheduler is far from
  budget-bound, ~14ms « 1000ms TL).
- A dedicated ≥5-run median to tighten the guard_random=3 (+0.8%) and the parked sw=9 (+0.9%) deltas.
- A fresh reassign-policy idea Workflow (the Iter-1 reassign lens crashed on an API error → that whole
  idea space is un-generated; reassign_cap is flagged regression-risky but a novel reassign idea may exist).
