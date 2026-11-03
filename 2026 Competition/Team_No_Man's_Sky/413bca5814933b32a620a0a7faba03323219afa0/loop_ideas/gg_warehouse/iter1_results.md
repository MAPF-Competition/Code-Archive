# GG warehouse iter1 RESULTS — col_sections sweep — FLAT (default=6 tuned)

**Date:** 2026-06-27. Run from scheduling-14 (regret default-off=inert; baseline cols=6 confirms).
EPIBTX(3) STEP, BACKGROUND+reassign, GG=ENABLE, 10k, p4×t16. `LORR_GG_WAREHOUSE_COL_SECTIONS=2,4,6,8`.
Source = `logs/benchmark_results.csv` finished tasks. rc=0, 8/8.

## Results (finished tasks, baseline cols=6 = default)
| col_sections | fulfill-A | Δ% | fulfill-B | Δ% |
|---|---|---|---|---|
| 2 | 20625 | +0.14% | 30479 | −0.27% |
| 4 | 20345 | −1.22% | 30543 | −0.06% |
| **6 (default)** | **20596** | **base** | **30561** | **base** |
| 8 | 20419 | −0.86% | 30578 | +0.06% |

Baseline cols=6 (20596/30561) ≈ known WAIT baseline → sweep wired + regret-code inert ✓.

## Verdict — FLAT, col_sections=6 already optimal
All deltas within fulfill 1-run noise (~1-3%). No value beats default 6 coherently: cols=2 is +0.14% on A
but −0.27% on B; cols=8 is −0.86% on A but +0.06% on B — no consistent cross-map sign. The largest single
delta (cols=4 A −1.22%) is a within-noise regression, not a signal. **The GG warehouse snake-grid lane
granularity is tuned at 6.** (Note: this lever, despite GG being the biggest warehouse multiplier, was
genuinely never swept before — but the hard-coded 6 turns out to be a good choice.)

## Conclusion — cheap GG param tuned; only high-effort GG-highway remains
col_sections is the primary GG-warehouse lever (lane count); its flatness implies the secondary params
(penalty=90, ok=20, row_sections=1) are unlikely to move fulfill either (low EV to sweep). The cheap GG
env-knob is exhausted. The remaining GG lever is the HIGH-EFFORT structural redesign: a true one-way
highway (paired one-way corridors + dedicated cross-streets, ELTE-style) replacing the bidirectional
alternating snake — a multi-step engineering bet, not knob-tuning.

**Session-wide fulfill-throughput status (iter10-12):** cheap/grounded levers EXHAUSTED across 3 subsystems
this session — DHM (env iter1-9 + code iter10, PR#10 [neg]), scheduler regret (iter11, PR#11 [neg]), GG
col_sections (iter12, flat) — plus scouts confirm planner LNS knobs negative (snapshot-trap) and executor
PRIORITY_TPG bypassed in STEP. Combined-flagship fulfill is at a knob-tuning local optimum. Remaining EV is
high-effort/structural: GG-highway one-way redesign, bitset/uint16 reservation speed-refactor (coin-flip),
or S-track CONGESTION_GREEDY (planner=DEFAULT only). Not knob-tuning.
