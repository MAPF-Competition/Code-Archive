# LLM Wiki

This is the entry point for agents working on LoRR26 research.

## Read First

1. [PROTOCOL.md](PROTOCOL.md) - rules for sources, claims, and wiki updates.
2. [current_state.md](current_state.md) - current code/config state.
3. [claims.md](claims.md) - high-impact claims with evidence.
4. [contradictions.md](contradictions.md) - known stale or conflicting notes.
5. [log.md](log.md) - append-only research/wiki log.
6. [coverage.md](coverage.md) - which existing research files are already
   ingested into maintained wiki pages.

## Existing Research

- `solution/research/MASTER_RESEARCH.md`
  - pruned by `origin/main`; maintained summaries remain under this wiki.
- `solution/research/ideas/README.md`
  - pruned by `origin/main`; thematic claims are indexed in maintained pages.
- `solution/research/_archive/`
  - pruned by `origin/main`; source-specific synthesis pages live under
    [archive/](archive/).
- [../solution/readme/](../solution/readme/) - older solution documentation,
  now indexed in [docs/solution_readme.md](docs/solution_readme.md).
- `loop_ideas/` - iterative improvement history (raw files pruned `2026-06-07`,
  recoverable from git), indexed in
  [experiments/loop_ideas_history.md](experiments/loop_ideas_history.md).
- [../autoresearch/](../autoresearch/) - autonomous experiment protocol and
  local run-ledger area. Durable conclusions are synced back into this wiki.

## Wiki Pages

- [current_state.md](current_state.md)
- [claims.md](claims.md)
- [contradictions.md](contradictions.md)
- [coverage.md](coverage.md)
- [gpu_acceleration.md](gpu_acceleration.md) - GPU (A10G) fit analysis: score vs dev-speed.

### Planner

- [planner/README.md](planner/README.md)
- [planner/epibtx.md](planner/epibtx.md)
- [planner/traffic_flow.md](planner/traffic_flow.md)
- [planner/guidance_graph.md](planner/guidance_graph.md)
- [planner/heuristic_matrix.md](planner/heuristic_matrix.md)

### Scheduler

- [scheduler/README.md](scheduler/README.md)
- [scheduler/assignment.md](scheduler/assignment.md)

### Executor

- [executor/README.md](executor/README.md)
- [executor/dispatch.md](executor/dispatch.md)

### Maps

- [maps/warehouse.md](maps/warehouse.md)
- [maps/iron.md](maps/iron.md)
- [maps/dense.md](maps/dense.md)
- [maps/simple_tunnel.md](maps/simple_tunnel.md)

### Experiments

- [experiments/planner_mode_matrix.md](experiments/planner_mode_matrix.md)
- [experiments/epibtx_tick.md](experiments/epibtx_tick.md)
- [experiments/tflow_fulfill_20260604.md](experiments/tflow_fulfill_20260604.md)
- [experiments/capstone_dense_ablation.md](experiments/capstone_dense_ablation.md)
- [experiments/loop_ideas_history.md](experiments/loop_ideas_history.md)
- [experiments/negative_results.md](experiments/negative_results.md)
- [experiments/benchmark_evidence.md](experiments/benchmark_evidence.md)

### Archived And Older Docs

- [archive/README.md](archive/README.md)
- [docs/solution_readme.md](docs/solution_readme.md)

## Source Areas

- [sources/bench/README.md](sources/bench/README.md) - benchmark outputs and summaries.
- [sources/papers/README.md](sources/papers/README.md) - papers and literature notes.
- [sources/web/README.md](sources/web/README.md) - web/gist/source captures.
- [sources/submissions/README.md](sources/submissions/README.md) - submission snapshots.

## Maintenance Commands

```bash
python3 scripts/wiki_lint.py
python3 scripts/autoresearch_validate.py autoresearch/runs/<tag>
```

The lint command checks local markdown links and reports broken targets. It is
intentionally read-only. The autoresearch validator checks a local run ledger
before its durable conclusions are synced into the wiki.
