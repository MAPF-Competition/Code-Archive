# Archived Research Ingest

This page indexes older deep dives and consensus reviews that used to live under
`solution/research/_archive/` before `origin/main` pruned that tree. They are
maintained as historical evidence, not as current config truth. Recheck code and
newer benchmark evidence before turning any archived recommendation into a code
change.

## Status Summary

| Synthesis | Raw Source | Main Topic | Current Caution |
|---|---|---|---|
| [review_gg_tfog.md](review_gg_tfog.md) | `REVIEW_gg_tfog.md` | GG, TFOG, competitor review | May flagship context. |
| [review_iron_consensus.md](review_iron_consensus.md) | `REVIEW_iron_consensus.md` | iron root cause and HM/ALT failure | Recheck current HM code. |
| [review_perf_arch.md](review_perf_arch.md) | `REVIEW_perf_arch.md` | performance roadmap and per-tick planning | Score targets are stale. |
| [review_sched_exec.md](review_sched_exec.md) | `REVIEW_sched_exec.md` | scheduler/executor/bos/rand-A review | Revalidate defaults. |
| [review_warehouse_consensus.md](review_warehouse_consensus.md) | `REVIEW_warehouse_consensus.md` | fulfill-A/B/C and MSEPIBTX evolution | PMSEPIBTX-era context. |
| [bos_randa_analysis.md](bos_randa_analysis.md) | `bos_randa_analysis.md` | bos and rand-A gap analysis | Needs current paired runs. |
| [bridge_dispatch_mechanics.md](bridge_dispatch_mechanics.md) | `bridge_dispatch_mechanics.md` | bridge dispatch and iron-fix paths | Recheck bridge code. |
| [competitors_techniques.md](competitors_techniques.md) | `competitors_techniques.md` | SOTA competitor techniques | Recheck external sources. |
| [epibt_family_state.md](epibt_family_state.md) | `epibt_family_state.md` | EPIBT family history | Variant wins need EPIBTX validation. |
| [fulfill_ac_analysis.md](fulfill_ac_analysis.md) | `fulfill_ac_analysis.md` | fulfill-A/C modes | Current planner differs. |
| [fulfill_b_cap.md](fulfill_b_cap.md) | `fulfill_b_cap.md` | fulfill-B cap analysis | Later consensus challenged parts. |
| [guidance_graph_state.md](guidance_graph_state.md) | `guidance_graph_state.md` | graph guidance state | Recheck current GG coverage. |
| [heuristic_matrix_deep.md](heuristic_matrix_deep.md) | `heuristic_matrix_deep.md` | HM implementation and iron failure | Recheck parser/fallback code. |
| [hot_path_optimizations.md](hot_path_optimizations.md) | `hot_path_optimizations.md` | MSEPIBTX hot-path optimization | Effect sizes need profiles. |
| [iron_root_cause.md](iron_root_cause.md) | `iron_root_cause.md` | iron catastrophe investigation | Current iron status unknown. |
| [per_tick_msepibtx_plan.md](per_tick_msepibtx_plan.md) | `per_tick_msepibtx_plan.md` | per-tick MSEPIBTX | Predates EPIBTX_TICK handoff. |
| [priority_tpg_deep.md](priority_tpg_deep.md) | `priority_tpg_deep.md` | PRIORITY_TPG executor | Recheck executor code. |
| [schedulers_deep.md](schedulers_deep.md) | `schedulers_deep.md` | scheduler taxonomy | Recheck enum/file lists. |
| [tfog_deep_dive.md](tfog_deep_dive.md) | `tfog_deep_dive.md` | TFOG internals | Later TFLOW screen inconclusive. |

## Feedback Redirects

The feedback redirect files preserve project memory rules that affected
research decisions. Maintained synthesis: [feedback_rules.md](feedback_rules.md).

## Maintenance Rule

When using this archive, cite the archive page as historical evidence and then
add a current-code check to [claims.md](../claims.md) or
[contradictions.md](../contradictions.md) if the claim can affect submission
defaults.
