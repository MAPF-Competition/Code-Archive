# Zero-predict autopsy (autoresearch iter1)

Lens: adversarially re-examine `LORR_EPIBTX_ZERO_PREDICT` in
`solution/src/executor/executor_dispatch.cpp`. Question: is the −40% on dense a
BUG in this implementation, or the architectural ceiling claimed in iter7?

**Method:** read the actual launch roll (2994-3010), re-sync offset block 2.4
(3328-3401), staged-write + filler + divergent-keep-old (3503-3536), the
predict forward-sim (`predict_states_after_action_cost_multitick`, 2670-2851),
the Simulator consume rule (src/Simulator.cpp:211-241), ActionModel result_state
(src/ActionModel.cpp:454-518), Counter (inc/Counter.h), op_inherit warm-start
(async_step_planner.cpp:407-502, epibtx.cpp:3128 set_inherited_seed). Plus the
existing A/B JSONs `logs/out/out_rand-C_0{0,1}_*zero_predict={0,1}.json`.

## VERDICT: predominantly ARCHITECTURAL, not a bug. (confidence 8.5/10)

The offset math, filler, helpers, and predicate are all **correct** when traced
against the ground-truth Simulator/ActionModel/Counter semantics. I found no
off-by-one in the offset search, no wrong eff-position, no horizon-index error,
no stale-action assignment to matched agents. The loss is the async launch→consume
gap.

### Data (rand-C, dense, period=3=maxCounter, real delay)
| metric | zp=0 (predict) | zp=1 (zero-predict) |
|---|---:|---:|
| tasks finished | 17782 | 9370 (−47%) |
| W-tick fraction | 21.9% | **43.1%** |
| forward-cell moves | 2.03M | 1.35M (−33%) |
| W-at-boundary (t%3==0) | 21.2% | **42.5%** |
| agents empty-staged / boundary | 0 (0%) | 174 (11.6%) |

Per-agent actual paths in zp=1 show a **WWW-after-nearly-every-primitive**
pattern (e.g. agent 5 `RRRWWWRRRWWWFFFWWW...`): complete one primitive, then lose
the whole next period to a plan that didn't line up. This is doubled vs zp=0 and
is the architectural signature, not a localized bug.

### Why predict is self-consistent and zero-predict isn't (code-anchored)
`predict_states_after_action_cost_multitick` (2710-2848) forward-simulates ALL
agents through `action_cost` ticks driven by the **committed old plan**, applying
the SAME `apply_head_conflict_guard` (2744) and `predict_resolve_external` TPG
oracle (2754) and the SAME staged-erase rule (2828-2835) the real Simulator uses.
The worker plans H' from that jointly conflict-resolved future, so when the
agents actually arrive there (executing that same old plan) H' lands cleanly.
Zero-predict plans H' from S_L=actual(B) assuming all agents START at S_L and
follow H' — but during [B,B+period) the agents follow the PRIOR committed plan,
so they reach the old-plan future, a joint configuration H' never modeled. The
re-sync (block 2.4) recovers each ego-offset but cannot fix that H'
coordination was computed for the wrong joint state. iter5 independently
verified the per-tick resolver is a faithful byte-for-byte port → not a fidelity
bug. Matches iter7's "deeper root cause" and the SYNC_STEP=8689 vs STEP≈4399
structural gap.

## Secondary findings (real, reportable)

1. **(idea, low value) Divergent handling in code is keep-old, not W.** Lines
   3508-3516: divergent agent (off<0) does `continue` WITHOUT clearing → keeps
   eroded stale staged. Once exhausted it goes empty (the 11.6%). iter7 measured
   keep-old (−41%) ≈ W (−38%); neither recovers dense. No fix recovers dense
   because the cause is upstream (H' coordination), so this is correctly closed.

2. **(idea, secondary) op_inherit warm-start is doubly-inconsistent under
   zero-predict.** `set_inherited_seed` (epibtx.cpp:3128) shifts the inherited op
   by one iff `action_completed = prev_loc!=curr_loc` between consecutive LAUNCH
   states (async_step_planner.cpp:416-419, 497-501). Under predict both launch
   states are predicted-forward by one period (consistent). Under zero-predict
   they are ACTUAL(B-period) vs ACTUAL(B), and the inherited plan itself
   describes a trajectory from actual(B-period) the agent never executed. So the
   warm-start seed is built from a never-followed plan AND shifted by unrelated
   actual movement → degraded warm-start. Only a seed/bias (pass-2
   `recompute_objective_unbiased` re-solves clean), so it costs solve QUALITY but
   is not the −40% driver. Not worth fixing for a default-off dead-end; noted for
   correctness.

## Non-findings (ruled out)
- offset-search off-by-one: search k=0..min(3,len); with period==maxCounter an
  agent completes ≤1 primitive/period, so realistic offset∈{0,1,2}; offset=3
  (plan-exhaust) effectively impossible. OK.
- spurious (loc,ori) match at wrong k: primitives each take a full period, so
  traj cannot revisit a (loc,ori) within one period (R-R-R 360° needs 9>3 ticks).
  OK.
- mid_actual predicate / filler: traced against Counter (count 0→maxCount,
  reset 0) and Simulator erase (moved → erase front). Filler (non-W = current
  primitive) is correctly consumed on primitive completion, horizon[off]
  preserved. OK.
- head_conflict_guard / invalid-action: guard runs post-write (4281), rejects
  infeasible F; iter7 confirmed no crash / no invalid-action. Safe.

## Actionable takeaway
Zero-predict is a confirmed architectural dead-end as a global STEP mechanism;
leave default-off. The only non-dead-end lever toward fulfill-C's SYNC ceiling
that stays map-agnostic is the existing runtime divergence/reject gates
(`LORR_STEP_SYNC_RESOLVE_DIV` / `_REJ` / `_SMALLMAP`, blocks 2.5) which sync-
resolve only on dirty boundaries (iter5: DIV=25 → 5591, +35%). Zero-predict adds
nothing on top of those.
