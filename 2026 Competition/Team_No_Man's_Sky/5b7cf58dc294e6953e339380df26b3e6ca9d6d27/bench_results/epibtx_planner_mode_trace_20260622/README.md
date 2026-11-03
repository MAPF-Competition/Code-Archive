# EPIBTX planner-mode deep-dive — per-tick trace run (2026-06-22)

Сырьё к [`solution/readme/planners/planner_mode_deep_dive.md`](../../solution/readme/planners/planner_mode_deep_dive.md)
(«почему TICK < STEP/SYNC_STEP»).

## Команда
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario tunnel-12 rand-A --planners EPIBTX \
  --env-sweep LORR_PLANNER_MODE=TICK,SYNC_STEP \
  --env-sweep LORR_MICRO_AGENT_TRACE=1 \
  --env-sweep LORR_MICRO_AGENT_TRACE_TICKS=400 \
  --parallel 4 --threads 1 --steps 10000
```
Конфиг: EPIBTX(3), op_inherit=1 (default), scheduler/exec/guidance = CONFIG-дефолты,
10000 тиков, real delay, p4×t1. `action_cost`(agentMaxCounter)=5 на обеих картах.

## Файлы
- `benchmark_results_{tunnel-12,rand-A}.csv` — финиш + метрики (TICK vs SYNC_STEP).
- `micro_agent_trace.<map>.<mode>.<n>ag.<pid>.json` — буферизованный per-agent
  per-tick trace (первые 400 тиков): real `loc/ori/cnt/max/cur/delay`, planner
  `first`/`hor`, `staged`, `task/target`. Парсер —
  `scripts/analyze_micro_agent_trace.py`.

## Итог (finished)
| scenario | TICK | SYNC_STEP | Δ |
|---|---:|---:|---:|
| tunnel-12 | 496 | 513 | +3.4% SYNC |
| rand-A | 11745 | 12934 | +10.1% SYNC |

Ключевой сигнал: `rotation_overhead` TICK 0.861 vs SYNC 0.707 (rand-A) — TICK
тратит «лишний FPS» на orientation-thrashing (rot/fwd 0.88 vs 0.73 по сырью), а не
на прогресс. Полный разбор — в deep-dive doc.

## Инструмент (новый код)
`LORR_MICRO_AGENT_TRACE` — буферизованный per-agent trace в
`next_command_micro_planner` (блок «(9)», `solution/src/executor/executor_dispatch.cpp`):
накопление среза в память O(K)/тик на первые N тиков, по закрытии окна один
detached-поток сериализует ОДИН json (нет I/O в горячем цикле → не отъедает
solver-бюджет, в отличие от per-tick `fflush` у `LORR_MICRO_TRACE`). Default OFF;
флагман (STEP) не трогает — `next_command_micro_planner` на его горячем пути не
вызывается. Env: `LORR_MICRO_AGENT_TRACE=1`, `_TICKS=N` (окно, default 300),
`_AGENTS=K` (cap, default 64).
