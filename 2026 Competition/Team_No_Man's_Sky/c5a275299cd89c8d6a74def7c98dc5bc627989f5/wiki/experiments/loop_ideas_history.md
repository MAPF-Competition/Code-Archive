# Experiment: Loop Ideas History

## Source

The raw `loop_ideas/` tree (45 files) was pruned from the working tree on
`2026-06-07` at user request. It remains recoverable from git history. This page
is the maintained synthesis; the file names below are git-history references,
not live links.

- `loop_ideas/SESSION_SUMMARY.md`
- `loop_ideas/variant_leaderboard.md`
- `loop_ideas/CAPSTONE_ablation.md`

## What Was Ingested

This page summarizes the nine-iteration ultracode loop plus later validation
notes. It is a maintained index; the raw iteration files now live only in git
history.

## File Inventory

The `loop_ideas/` tree held these groups before it was pruned (`2026-06-07`):

| Group | Files |
|---|---|
| Session summaries | `SESSION_SUMMARY`, `variant_leaderboard`, `CAPSTONE_ablation` |
| Iteration 1 | `iter1_backtracking`, `iter1_bughunt`, `iter1_impl`, `iter1_mode-sync`, `iter1_reservation`, `iter1_results`, `iter1_review_1..3`, `iter1_scoring-congestion`, `iter1_scoring-misc` |
| Iteration 2 | `iter2_backtracking`, `iter2_bughunt`, `iter2_mode-sync`, `iter2_reservation`, `iter2_results`, `iter2_review_1..3`, `iter2_scoring-congestion`, `iter2_scoring-misc` |
| Iteration 3 | `iter3_backtracking`, `iter3_bughunt`, `iter3_impl`, `iter3_mode-sync`, `iter3_reservation`, `iter3_review_1..3`, `iter3_scoring-congestion`, `iter3_scoring-misc` |
| Iteration 4 | `iter4_backtracking`, `iter4_bughunt`, `iter4_impl`, `iter4_mode-sync`, `iter4_reservation`, `iter4_review_1..3`, `iter4_scoring-misc` |
| Iteration 5 | `iter5_backtracking`, `iter5_bughunt`, `iter5_impl`, `iter5_mode-sync`, `iter5_reservation`, `iter5_results`, `iter5_review_1..3`, `iter5_scoring-congestion`, `iter5_scoring-misc` |
| Iteration 6 | `iter6_backtracking`, `iter6_bughunt`, `iter6_impl`, `iter6_mode-sync`, `iter6_reservation`, `iter6_results`, `iter6_review_1..3`, `iter6_scoring-congestion`, `iter6_scoring-misc` |
| Iteration 7 | `iter7_backtracking`, `iter7_impl`, `iter7_mode-sync`, `iter7_reservation`, `iter7_results`, `iter7_review_1..3`, `iter7_scoring-congestion`, `iter7_scoring-misc` |
| Iteration 8 | `iter8_backtracking`, `iter8_bughunt`, `iter8_impl`, `iter8_mode-sync`, `iter8_reservation`, `iter8_results`, `iter8_review_1..3`, `iter8_scoring-congestion`, `iter8_scoring-misc` |
| Iteration 9 | `iter9_backtracking`, `iter9_bughunt`, `iter9_impl`, `iter9_mode-sync`, `iter9_reservation`, `iter9_results`, `iter9_review_1..3`, `iter9_scoring-congestion`, `iter9_scoring-misc` |
| Follow-up notes | `bargaining_guard`, `compression_3run_validation`, `congestion_cap_results`, `congestion_ema_results`, `depth_map_gate`, `epibt6_softtail`, `multi_conflict_champion_modes`, `results_mapgate`, `robot_power_exponent_validation`, `room_signal_closed` |

## Shipped Or Positive Evidence

| Source | Result | Current Status |
|---|---|---|
| `SESSION_SUMMARY.md` | log1p distance compression, RANDOM-gated, reported rand `+7.1%` 3-run median. | Historical shipped result; recheck current code before assuming it is still active. |
| `CAPSTONE_ablation.md` | dense 3-run median `+4.7%` for compression + robot-power exponent stack. | Positive but gated; already summarized in [capstone_dense_ablation.md](capstone_dense_ablation.md). |
| `robot_power_exponent_validation.md` | tunnel signal around `+1.5%`, simple near flat/slightly negative. | Tradeoff, not globally shippable from available evidence. |

## Negative Or Default-Off Evidence

Maintained "do not repeat" entries for distinct rejected hypotheses now live in
[negative_results.md](negative_results.md). The table below is the compact
history index for the raw loop files.

| Iteration / Source | Tested Idea | Result |
|---|---|---|
| `iter1_results.md` | op-shape knobs: early-hit, idle-tail, f-streak. | No clean win; keep default-off. |
| `iter2_results.md` | RANDOM-gated multi-conflict replan. | rand regression; reverted. |
| `congestion_ema_results.md` | cell congestion EMA. | Mixed A/B map behavior; not shippable. |
| `iter5_results.md` | EPIBT27 forward-overlap soft mutex. | Did not transfer to EPIBTX; reverted. |
| `iter6_results.md` | piecewise compression floor for maze/room. | Did not fix corridor regressions; reverted. |
| `iter7_results.md` | directed head-on congestion EMA. | Mixed A/B map behavior; reverted. |
| `iter8_results.md` | robot-power exponent. | Real but small tunnel/simple tradeoff; default-off unless gated safely. |
| `iter9_results.md` | adaptive `solve_passes = 3`. | `+2.6%` dense signal but `+50%` solve-cost risk; default-off. |
| `variant_leaderboard.md` | EPIBTX_n hybrids and warm-start tail-seed. | EPIBTX_n hybrids crashed; warm-start caused large losses and was rejected. |

## Current Reading

The loop strongly suggests that incremental EPIBTn mechanism ports are mostly
exhausted for the current EPIBTX design. The cleanest historical win was
distance compression under gates. Dense maze/room remained hard because the same
map family has A/B density variance that defeated one-size parameters.

## Next Check

Before using any loop result as a default-config argument, verify:

- current `kDefaults`;
- whether the relevant env gate is still present and default-on/default-off;
- a raw benchmark artifact or fresh paired remote run.
