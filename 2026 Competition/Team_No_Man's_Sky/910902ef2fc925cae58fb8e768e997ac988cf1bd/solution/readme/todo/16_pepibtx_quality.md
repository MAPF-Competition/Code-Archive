# PEPIBTX: качество MT-постройки (провал на orz)

## Проблема (юзер + замер orz)
PEPIBTX задуман как «параллельно строить супер-качественные решения», а на orz (4000 агентов,
10k тиков, budget 3000ms) он катастрофически хуже всех — лучший PEPIBTX-конфиг **3456**
finished против **6164** у plain EPIBTX в том же STEP+file (−44%) и **6307** у лучшего
EPIBTX-конфига (полная таблица — [18_orz_vein_guidance.md](18_orz_vein_guidance.md)).
Причём в SYNC_STEP PEPIBTX ещё хуже, чем в STEP (2754-2869 vs 3170-3456) — у всех остальных
планеров наоборот.

## Что есть по коду
- `PEPIBTX` ([`environment/info.hpp:160`](../../src/environment/info.hpp)) = MT-постройка без
  LNS-фазы (`do_lns_phase=false`); `PEPIBTX_LNS` (`info.hpp:33`) = то же + LNS-фаза. Движок
  общий — класс `PEPIBTX_LNS2 : public EPIBTX_LNS`
  ([`pepibtx/pepibtx_lns2.hpp`](../../src/planner/pepibtx/pepibtx_lns2.hpp)), вход `solve_mt()`
  ([`pepibtx/pepibtx_lns2.cpp:655`](../../src/planner/pepibtx/pepibtx_lns2.cpp)); K≤1 → fallback
  на серийный solve.
- **Construction-фаза** (`:700-721`): раунды `construct_worker_loop` (`:547`) по priority-order
  через атомарный курсор, cap 4 раунда; под `construction_active_` (`:391`, `:472-476`)
  accept = любая достижимая операция (feasibility, score-гейт отключён).
- **LNS-фаза** (`:741`): random-agent walk, стартует только если остаток бюджета ≥
  `min_worker_budget_ms()` (=5, `:50`).
- Конкуренция: thread-local ChainOverlay (хеш-таблица цепочки) поверх shared
  used/desires, CAS-claim агентов, коммит под общим mutex; переполнение оверлея или stale
  base → вся цепь отбрасывается (счётчики `overlay_overflows`, `stale_aborts`, `claim_busy`,
  `commits_failed` в WorkerContext — сейчас видны только в LOG `:786`).

## Кандидаты на корень (проверять по данным, не наугад)
1. **Отбросы цепей**: на orz push-цепи длинные (узкие «горлышки») → чаще overlay overflow /
   claim-конфликты / stale-abort → работа потоков выбрасывается.
2. **Нет best-incumbent в MT**: серийный `EPIBTX_LNS::solve()` держит снапшот лучшего решения
   (`best_score`/`best_desires`, [`epibtx_lns/epibtx_lns.cpp:489-527`](../../src/planner/epibtx_lns/epibtx_lns.cpp));
   в MT коммиты в shared state необратимы — ухудшающие хвосты остаются.
3. **Порядок постройки размывается**: курсор выдаёт агентов по priority-order, но завершение
   конкурентное — фактический порядок захвата ресурсов не строгий priority (в отличие от
   серийного EPIBTX с multi-pass).
4. **Ранний обрыв конструкции**: cap 4 раунда против `solve_passes=4` полных проходов
   серийного EPIBTX — раунды и проходы не эквивалентны при отбрасываемых цепях.

## Что делать
1. **Сначала диагностика** — вынести WorkerContext-счётчики в out.json metrics (это пункт 3
   задачи [14](14_stats_config_dump.md)) и прогнать orz + fulfill-A: сколько цепей отброшено и
   почему, сколько раундов реально успевает, какой committed_delta по раундам.
2. По данным чинить точечно, каждое изменение отдельным default-off флагом:
   (а) best-incumbent snapshot для MT-фазы (периодический под commit-mutex);
   (б) score-aware выбор в конструкции при равной достижимости (не гейт, а порядок);
   (в) увеличить/динамически расширять overlay, если overflow — заметная доля;
   (г) ужесточить приближение к priority-order (батчи по приоритету вместо свободного курсора).
3. Отдельно объяснить аномалию STEP > SYNC_STEP у PEPIBTX (у EPIBTX наоборот) — вероятно,
   MT-конструкция плохо взаимодействует с частыми короткими SYNC_STEP-бюджетами
   (память [[project_step_vs_sync_verdict]]).

## Тест-протокол
- orz строго серийно `--parallel 1 --threads 16` (RAM пик ~78GB — память
  [[project_orz_ram_serial]]); fulfill-A/B `--parallel 4 --threads 16`; малые регрессия
  `--parallel 64 --threads 1`. 10k тиков, реальный delay.
- Сравнение PEPIBTX vs EPIBTX vs EPIBTX_LNS на одинаковом guidance (program). Цель-минимум:
  PEPIBTX ≥ EPIBTX везде; flagship остаётся один для всех карт (map-гейт планеров запрещён —
  память [[feedback_no_hybrid_planner]]).

**Связанное:** [14](14_stats_config_dump.md) (MT-статы — блокер), [17](17_lns_sweep_count.md)
(LNS-фаза того же движка), память [[project_epibtx_lns_mt_state]],
[[project_epibtx_lns_mt_crash_fulfill]].
