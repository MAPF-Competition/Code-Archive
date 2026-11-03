# Iter 1 — review & decision (2026-06-19)

Ideas: `iter1_ideas.json` (14 ideas, 4 lenses; 5th lens `background_reassign_scale` failed on an API
socket error → reassign-policy ideas under-represented, revisit next iter). Review = 3 lenses
(data-impact / code-correctness / cost+portability) verifying each idea against code+CSV, then synthesis.

## Scores (id: score/recommend per lens) — r=run_now, c=code_then_run, d=drop
| lens | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| data-impact | 5r | **8r** | 4c | 3d | 5c | 5r | 5r | 7c | 7c | 4r | 2d | 3d | 4c | 5r |
| code-correct | 7r | **8r** | 4c | 4c | 6c | 6r | 1d | 7c | 8c | 5r | 8r | 3d | 4c | 1d |
| cost/portab | 6r | **8r** | 6c | 3d | 6c | 6r | 1d | 6c | 5c | 5r | 7r | 3d | 5c | 1d |

## WINNER (Iter 1): Idea 2 — scheduler-DHM congestion λ-sweep
Unanimous 8/8/8. **Pure knob sweep, zero code, default-off, zero regression risk.**
- Verified by me in code: `LORR_TOPK_HUNGARIAN_DHM_LAMBDA` exists (config.cpp:360). `recompute_congestion`
  returns early (DHM off, byte-identical) when λ≤0 (topk:199), on IRON (topk:206), and when
  `dhm_random_only && map_type != RANDOM` (topk:209, default random_only=true). cost path is
  byte-identical when `congestion_active=false` (topk:592). BACKGROUND data-race avoided: heatmap
  frozen privately in submit() only when type==TOPK && λ>0 (dispatch:453-458), worker reads the snapshot.
- ⇒ on dense, λ>0 affects ONLY rand-A/B/C/D (RANDOM); maze/room byte-identical; fulfill-A (WAREHOUSE)
  byte-identical. rand-C/A/D = 71% of dense Σ8 volume; rand-C alone 38%.
- Anchor: scheduler-DHM iter0 1-run λ=6 = rand-C +6.45% (same map EPIBTX-DHM also won → plausibly signal).
  This IS the §7-sanctioned open follow-up (3-run median + λ-sweep), not a re-litigation.

**Test command (dense, λ single axis ≤6 values; λ=0 = clean within-run baseline):**
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios dense \
  --planners EPIBTX --guidances ENABLE --executors PRIORITY_TPG \
  --schedulers TOPK_HUNGARIAN_GREEDY \
  --env-sweep LORR_TOPK_HUNGARIAN_DHM_LAMBDA=0,3,6,9,12 \
  --steps 10000 --parallel 16 --threads 1
```
recompute_every stays default 1 (the anchor's setting); it is the iter-2 overhead lever if λ wins but
the recompute overhead (rand-A solve 16→59ms) bites. If a λ wins on dense beyond noise, promote to a
3-run median, then confirm fulfill-A is untouched (byte-identical by RANDOM_ONLY — a formality).

## Runner-up (next iter): Ideas 8+9 — LNS-refine graft onto TOPK + abort-on-fresh
Soundest code_flag premise: graft a bounded top-K-worst swap/replacement pass at end of TOPK solve()
(new `LORR_TOPK_HUNGARIAN_REFINE_ITERS/REFINE_K`, default 0 = byte-identical), and MANDATORY pair it
with abort-on-fresh wiring (`request.refresh_signal` already passed to TOPK at dispatch:557 but
currently ignored) to avoid the documented −11.6% staleness collapse. Reserved as the named code
candidate for Iter 2.

## Dropped / refuted (do NOT re-propose without a new angle)
- **Ideas 7 & 14 (stability_bonus): REFUTED by project data.** Premise (old "no-op" note stale →
  bonus now bites under reassign) is code-true, BUT bench-6 on the live BG+reassign+delta-apply stack
  shows MONOTONIC throughput loss (46368→45003→43437→38773 as bonus rises). The +9% they cite was the
  buggy pre-delta-apply bench-4. → stability_bonus is harmful on the current stack.
- **Idea 4 (DHM first-leg-only):** no incremental value — recompute still builds all waypoint rows; a
  cost-side flag cuts no overhead. Subsumed by idea 2.
- **Idea 12 (first-rebuild cap):** re-treads the rejected §7 persist_dp/capped-rebuild family (with
  persist_dp off, every window is a fresh instance → "first-pass cap" degenerates to the rejected per-window cap).
- **Idea 11 (reassign_cap sweep):** strong premise, but lowering cap<1500 pins the CLOSEST agents
  (dispatch:281-289), stripping the adopted reassign=+10.4% gain, + dense↔fulfill tension (fulfill
  tuned at 3000). Genuine regression risk vs idea 2's zero-risk anchored upside. Secondary knob only.
- Ideas 1/3/6/10/13: weak/neutral expected impact (sw=5 likely still optimal — LNS confirmed monotonic
  sw→5; K-sweep doesn't touch the K-independent rebuild_dp bottleneck; task_metric drop is a coin-flip).
