# BENCHMARK_BASELINES — перенесено в solution/readme

Реестр эталонных результатов разнесён по компонентам. Вход — методология, шум измерений,
flagship-дефолты и оглавление:

**→ [solution/readme/baselines.md](solution/readme/baselines.md)**

Таблицы по компонентам:

- **Planner** — `solution/readme/planners/`:
  [baselines_maps.md](solution/readme/planners/baselines_maps.md) (fulfill / orz / iron) ·
  [baselines_modes_depth.md](solution/readme/planners/baselines_modes_depth.md) (mode × depth) ·
  [baselines_reservation.md](solution/readme/planners/baselines_reservation.md) (резервационная модель) ·
  [baselines_solvers.md](solution/readme/planners/baselines_solvers.md) (solve-механика / objective / LNS / PEPIBTX-family) ·
  [baselines_refactors_perf.md](solution/readme/planners/baselines_refactors_perf.md) (byte-identity рефакторы, perf)
- **Scheduler** — [solution/readme/scheduler/baselines.md](solution/readme/scheduler/baselines.md)
- **Executor** — [solution/readme/executor/baselines.md](solution/readme/executor/baselines.md)
- **Guidance** — [solution/readme/guidance/baselines.md](solution/readme/guidance/baselines.md)
- **Heuristics / DHM / congestion** — [solution/readme/heuristics/baselines.md](solution/readme/heuristics/baselines.md)

Правило «после КАЖДОГО эксперимента сверься с эталоном и дополни реестр» действует для этих
файлов — закреплено в `solution/CLAUDE.md`, секция «Baseline-трекинг результатов».
