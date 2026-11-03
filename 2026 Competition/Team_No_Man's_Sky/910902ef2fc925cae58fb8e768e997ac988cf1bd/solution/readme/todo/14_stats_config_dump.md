# Статистика и параметризация: всё в out.json (для любых комбинаций)

**СДЕЛАНО (2026-07-02, основной объём).** Остаточные хвосты — внизу.

## Проблема (юзер)
Статистика неполная и неоднородная: не для каждой комбинации планер × шедулер × executor ×
режим видны релевантные метрики. И параметризация запуска (например `source_weight`
шедулеров, LNS-флаги, f_edge_mask) **не сохранялась в out.json** — фактический конфиг
прогона приходилось восстанавливать по памяти, что запрещено правилом baseline-трекинга.

## Что сделано (2026-07-02)
1. **`out.json["config"]` — полный снимок рантайм-конфига** (все ~240 полей после
   env-override, enum'ы строками): `build_config_json()` в
   [`src/motion_metrics.cpp`](../../../src/motion_metrics.cpp), вызывается в
   `append_motion_metrics()`; пишется даже когда метрики посчитать не из чего (ранние
   return-пути). При добавлении поля в `config.hpp` — добавить его и в сериализатор
   (полнота = инвариант, проверяется глазами).
2. **CSV: авто-колонки `config.*`** — [`scripts/benchmark.py`](../../../scripts/benchmark.py)
   разворачивает дерево `config` динамически; `_write_csv` дописывает неизвестные ключи в
   хвост fieldnames. Новый параметр появляется в CSV без правок скрипта (272 колонки).
3. **MT-диагностика PEPIBTX/PEPIBTX_LNS** — `EpibtxMtInfo`
   ([`executor/epibtx_series.hpp`](../../src/executor/epibtx_series.hpp)) по цепочке
   `PEPIBTX_LNS2::get_mt_diag` → `Planner::Result.diag_mt` → `EpibtxInfo.mt` → out.json:
   `mt_workers`, `mt_rounds_avg/max`, `mt_chain_accept_rate`, `mt_commits_ok/failed`,
   `mt_commit_fail_share`, `mt_claim_busy`, `mt_overlay_overflows`, `mt_stale_aborts` +
   per-tick серии `series.mt_*`. Смок rand-A×16thr: rounds_max=4 (упор в construction-cap!),
   accept_rate 0.65, claim_busy ~7.5k/boundary — готовая диагностика для
   [16_pepibtx_quality.md](16_pepibtx_quality.md).
4. **Починен рассинхрон имён CSV↔C++** — десяток колонок были ВСЕГДА пустыми
   (`planner.active.solve_ms_avg` ≠ фактический `solve_time_ms_avg`,
   `scheduler.active.assigned_agents_*` ≠ `agents_without_task_*`, `free_robots_*` ≠
   `free_agents_*`, `solve_budget_remaining_us_*` ≠ `budget_remaining_time_ms_*`,
   `hungarian_ms_avg` ≠ `hungarian_solve_time_ms_avg`, `phase_solve_loop_ms_*` — не
   существовало). Имена CSV-колонок приведены к фактическим dot-путям out.json.
5. **Новые метрики**: p50/p95 solve-времён планера и шедулера (avg прячет хвост),
   `motion.util_avg`, `planner.rotate_share`, `scheduler.tasks_per_agent_max`,
   `executor.p50_ms/p95_ms`; `lns_accept_rate`/`lns_sweeps_accepted_avg`/`lns_recursion_avg`/
   `lns_solve_time_ms_avg` добавлены в CSV; lns_*-снятие расширено на PEPIBTX_LNS
   (single-thread fallback крутит те же свипы); фазовый solve-таймер замеряется и в
   `solve_mt` (было 0 у MT-планеров).
6. Дока: [`tooling/metrics_viewer.md`](../tooling/metrics_viewer.md) — таблица иерархии
   обновлена (config-строка, фактические имена, MT-набор).

## Остаточные хвосты (не блокеры)
- `planner.dispatch.*` наполняется только в PlannerMode::DEFAULT (в STEP/SYNC_STEP для
  EPIBTX-цепочки — owned-инстансы, calls==0). Не чинить каналы диспатча ради этого:
  planner.<type>/active покрывает все режимы.
- Скалярный `stat.planner_type` берётся из конфига — если явный TICK-кейс диспатча подменяет
  солвер (EPIBTX_MICRO и т.п.), namespace останется конфиговым. Косметика.
- Per-sweep разбивка LNS (форма декея свипов) — не здесь, это диагностика задачи
  [17_lns_sweep_count.md](17_lns_sweep_count.md).
- `plannerTimes`/`schedulerTimes` top-level не дублируются в metrics (единицы канала
  симулятора; avg уже в CSV колонками `avg planner/scheduler time (ms)`).

## Acceptance (выполнено)
- Из одного out.json полностью восстановим конфиг прогона — да: `config.*` (смок:
  planner.mode показал фактический SYNC_STEP override, sw=5, f_edge_mask=51).
- CSV содержит `config.*` и ключевые статистики активных подсистем — да (смоки
  simple-1 EPIBTX_LNS/PEPIBTX_LNS + rand-A PEPIBTX_LNS×16thr).

**Связанное:** [16](16_pepibtx_quality.md) (разблокирована — MT-статы доступны),
[17](17_lns_sweep_count.md); правило baseline-трекинга в [`solution/CLAUDE.md`](../../CLAUDE.md).
