# Идеи/находки (2026-06-15/16): planner · scheduler · executor — рефактор / аудит «треш-оставить» / баги / perf

Сформулировано после разбора иерархии планеров (два слоя: `Planner`-обёртки `final : public
Planner` + `straple::*`-солверы со своим деревом наследования; диспетчер
[`planner_dispatch.cpp`](../../src/planner/planner_dispatch.cpp)).

### 1. TFOG_PIBT = `PIBT` + TrafficFlow (чистый рефактор)

**Цель.** Переделать TFOG_PIBT в аккуратного наследника базового PIBT, добавляющего РОВНО
одно — использование TrafficFlow. Сейчас это отдельный планер вне PIBT-линии.

**Текущее состояние (verified по коду):**
- `straple::PIBT` — standalone single-step солвер ([`planner/pibt/pibt.hpp:11`](../../src/planner/pibt/pibt.hpp:11),
  обёртка `planners::PIBT` `planner_dispatch.cpp:1075`, выдаёт `actions`).
- TFOG_PIBT **НЕ** наследник PIBT: отдельный `class TfogPibtPlanner`
  ([`planner/tfog_pibt/planner.hpp:27`](../../src/planner/tfog_pibt/planner.hpp:27)), идёт
  ОТДЕЛЬНОЙ веткой диспетчера (не через `planners::`-обёртки; `planner_dispatch.cpp:1143,1225`),
  гоняет Frank-Wolfe traffic-optimization своим pipeline'ом.
- TrafficFlow-структура УЖЕ есть ([`planner/traffic_flow/`](../../src/planner/traffic_flow/):
  singleton `get_traffic_flow()`, `traffic_[cell]`, `paths_[r]`, `get_dist_via_path` /
  `get_alignment_score` / `get_off_path_penalty`) — см. секцию «Разработать качественный
  TrafficFlow» выше. Использовать ИМЕННО её, не плодить второй flow.

**Что сделать.** `class TFOG_PIBT : public PIBT`, переопределяющий только cost/выбор соседа,
чтобы консультироваться с `get_traffic_flow()` (align-бонус / off-path-штраф вдоль русла);
базовый priority-push single-step скелет наследуется как есть, без копии FW-логики. Красиво
и минимально.

**Тест.** vs текущий `TfogPibtPlanner` и vs baseline PIBT на тех же картах — не ухудшить (в
идеале улучшить) finished/throughput; подтвердить, что старый `tfog_pibt/`-pipeline
эквивалентен/осознанно заменён. Флагман (EPIBTX) не трогать.

### 2. Аудит шедулеров: какие треш, какие оставить

**Цель.** Пройтись по всем 9 шедулерам, понять что живое/полезное, а что экспериментальный
треш — оставить нужное, остальное задедупить/удалить, протестировать.

**Инвентарь (verified — все плоско `: public bridge::detail::Scheduler`, фабрика
`make_scheduler` [`scheduler_dispatch.cpp:371`](../../src/scheduler/scheduler_dispatch.cpp:371)):**
- **`TopkHungarianGreedy`** ([`hungarian/topk_hungarian_greedy_scheduler.hpp:41`](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.hpp:41))
  — ФЛАГМАН, оставить.
- `HungarianGreedy` (`hungarian/...:33`), `Greedy` (`greedy/...:40`) — базовые; вероятно
  подмножество TOPK (k=0 ≈ full Hungarian; greedy-heap = его же fallback-ветка). Проверить, не
  дублируют ли флагман целиком → kandidaты на удаление/слияние.
- `CongestionGreedy` (`greedy/...:46`) — reference congestion-impl (`zone_load`); фигурирует в
  S-track §«главный апсайд», но НЕ тестился на S-track. Решить: доделать / влить congestion-терм
  в TOPK / треш.
- `MultiTaskGreedy` (`greedy/...:40`), `SspGreedy` (`ssp/...:40`) — экспериментальные, статус
  неясен; замерить или удалить.
- `Lns` (`lns/...:57`), `Lns2` (`lns/...:80`) — improvement-аудит нашёл баги: Lns2-дефолт
  (SINGLE+SOFT_MAKESPAN) = LNS-фаза **полный no-op** (#1), Lns P95_SUM рассинхрон базиса
  cur_score (#2). Перед «оставить» — починить (и перемерить «sweep best») или признать трешем.
- `DefaultScheduler` ([`scheduler_dispatch.cpp:345`](../../src/scheduler/scheduler_dispatch.cpp:345))
  — no-op база (DEFAULT-режим), нужен.

**Что сделать.** Для каждого: чем отличается cost/алгоритм, есть ли реальный use кроме своего
dispatch-case, даёт ли что-то на бенче vs флагман. Не дублировать — инвентарь уже частично
есть: [`loop_ideas/scheduler_strack/01_scheduler_inventory.md`](../../../loop_ideas/scheduler_strack/)
(см. §S-track выше); дедуп флагается в
[`cleanup_audit.md`](../../../refactor_history/cleanup_audit.md) (JV `hungarian_min_sum` ×4 →
`hungarian_solver`; `rebuild_dp` work-stealing ×8 → `parallel_rebuild_rows`). Объединить:
понять → замерить → keep / dedup / удалить (grep-verify zero-ref, как cleanup PASS 2/3).

**Тест.** vs TOPK-флагман на S-track-картах (`planner=DEFAULT`, orz/fulfill — где решает именно
scheduler). Оставить только то, что реально что-то даёт.

### 3. [scheduler, баг] TOPK lookahead joint-mode «крадёт» задачу (фича = net-минус)

**Verified по коду** ([`topk_hungarian_greedy_scheduler.cpp:884-905`](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp:884)).
При `lookahead_k>0` занятый lookahead-робот выигрывает задачу `t` в cost-матчинге
(`task_to_robot[t]=r`), но финальный restore возвращает `desires[r]=robots[r].task_id` (`:904`),
а fallback-раздача свободным роботам (`:884-893`) прошла ДО restore и пропустила lookahead-роботов
(`if (is_lookahead[r]) continue;` `:888`). Итог: `t` не попадает НИ в чьё `proposed_schedule` в
этот тик И недоступна свободному роботу. Коммент `:895-899` оправдывает «достанется ему же, когда
освободится», но инстанс шедулера пересоздаётся каждый тик (`make_scheduler`; `task_to_robot`
сбрасывается в `update()`) → claim НЕ персистентен → задача теряется на тик. На дефиците свободных
(warehouse ~40/10k) включение lookahead **теряет** throughput, а не добавляет.

**Что сделать.** После restore вторым проходом отдать освободившуюся `t` ближайшему свободному
роботу (fallback ПОСЛЕ restore, не до), ЛИБО lookahead только влияет на cost, не клеймит задачу.
A/B `lookahead_k ∈ {0, 50}` именно по assigned-count за тик. Гейт `lookahead_k>0` (флагман default
0 → дремлет; починить ДО того, как оценивать lookahead). Источник: improvement-аудит #7.

**✅ FIXED 2026-06-19 (fix B):** в `solve()` (~`:1071`) restore lookahead-роботов перенесён ДО
fallback + выигранная задача освобождается (`remove`) → она достаётся свободному роботу, не теряется.
НО A/B `LORR_TOPK_HUNGARIAN_LOOKAHEAD_PCT={0,1,5,10,15,20}` на fulfill-A/B (даже с фиксом) throughput
**НЕ улучшает**: fulfill-A шумит (PCT 1/10 ~+1%, PCT 5 −0.4%, PCT 15/20 регресс −2.5%), fulfill-B флэт.
Вывод: фича корректна, но не выигрыш → остаётся **default-off** (lookahead_k/pct=0). Большой пул вредит
(фантомы искажают раздачу свободным). Не включать без нового угла.

### 4. [мост] Привязать improvement-аудит к todo

[`refactor_history/improvement_audit/`](../../../refactor_history/improvement_audit/) (мультиагентный,
2026-06-15, ~115 находок verified по коду) в todo НЕ упомянут. Главное зафиксировать здесь:
- **Мета-вывод (verified):** ни один из 8 P0-багов аудита НЕ срабатывает в флагман-дефолте
  (EPIBTX+TOPK+PRIORITY_TPG, дефолтные флаги) — все за гейтом (non-flagship planner/scheduler или
  default-off флаг). ⭐-пометки «бьют по дефолту» в `HANDOFF.md` — НЕВЕРНЫ (LNS/LNS2 — не
  флагман-scheduler). Приоритеты аудита читать с этой поправкой.
- **Уже сделано (committed UNVERIFIED, ветка `refactor/solution-cleanup`):** iter1 `xcut-1` (HM
  walls-BFS за `ENABLE_ASSERT`), iter2 — 4 byte-identical (EPIBTX scratch-hoist, Matrix std-algo,
  DHM `reset()`, executor nullptr-UB). Нужна ОДНА `run_remote.sh`-сборка на верификацию всей ветки.
  Детали — `improvement_audit/loop_iter{1,2}_results.md`.
- **Очередь под бенч (flag-gated, default-off):** `greedy_source_weight-split` (scheduler; ≈
  §S-track #4 sw=5→1, но РЕЖИМНОЕ разделение Hungarian/heap-ветки, не глобально),
  `predict_resolve` thread_local scratch (executor), `epibtx-priority-tie-eviction` (planner).
  ⚠ priority-tie — СВЕРИТЬ с §«Autoresearch iter1» («priority-PIBT у локального оптимума на rand,
  gate/free-op-попытки futile»), чтобы не перетапливать уже-пробованное.

### 5. [cleanup] Консолидировать избыточные planner-обёртки

Часть `planners::*`-обёрток ([`planner_dispatch.cpp`](../../src/planner/planner_dispatch.cpp)) —
фактические алиасы в main-planner режиме: `EPIBTX_MICRO` ≡ `EPIBTX` (`:870`, конструирует тот же
`straple::EPIBTX`; коммент «inheritance недоступна без per-tick context»), `PEPIBTX_MICRO_LNS` ≡
`PEPIBTX_LNS` (`:881`), `EPIBTX_TICK_MICRO` ≡ `EPIBTX_TICK` (`:902`). Разобраться, нужны ли
MICRO-обёртки отдельными `PlannerType` или схлопнуть. Связано с аудитом MSEPIBTX-портфелей (п. 3)
и cleanup-бэклогом. Низкий приоритет (на throughput не влияет, чисто чистота dispatch).

### 6. [executor audit] Какие политики треш, какие оставить

**Цель.** Аналогично п.3/п.4 — пройтись по executor-политикам, понять что живое/полезное, что
треш; keep / dedup / удалить, протестировать.

**Инвентарь (verified — все плоско `final : public exec::Executor`, фабрика
[`get_executor`](../../src/executor/executor_dispatch.cpp:4029); executor — persistent singleton,
статеен между тиками). 10 `ExecutorType` → 6 классов:**
- **`PriorityTpgExecutor`** ([`executor_priority_tpg_policy.hpp:40`](../../src/executor/executor_priority_tpg_policy.hpp:40))
  — ФЛАГМАН (`PRIORITY_TPG`), оставить.
- `RollingExecutor` (`executor_rolling_policy.hpp:115`) — `ROLLING` + `CHAIN_PUSH` (разный `PolicyConfig`).
- `SmartExecutor` (`executor_smart_policy.hpp:42`) — `SMART` / `_CHAIN` / `_ADAPT` / `_BEST`
  (4 enum-типа в ОДИН класс с внутренним branching) → кандидат на упрощение.
- `LookaheadExecutor` (`...:35`), `MicroExecutor` (`...:43`) — экспериментальные (без
  TPG-pre-reservation / full window-MCP); статус неясен.
- `DefaultExecutor` (`executor_dispatch.cpp:3967`) — starter-kit behaviour, нужен (`DEFAULT`).

**Что сделать.** Для каждого: чем отличается стратегия (`next_command`/`process_new_plan`/`mcp`),
живой ли (есть ли реальный use кроме своего dispatch-case), даёт ли что-то на бенче vs флагман.
Прежде — глянуть `readme/executor/` и `improve_executor.md` (idea-история), не передеривировать.
Особенно SMART-семейство (4 типа → 1 класс): нужны ли все 4 варианта. Замерить → keep / dedup /
удалить (grep-verify zero-ref).

### 7. [executor, perf] hot-path в next_command/predict — buy plan budget

Verified по коду (флагман `PriorityTpgExecutor`, STEP). Все perf-identical / default-off:
- **`predict_resolve`** ([`executor_priority_tpg_policy.cpp:621`](../../src/executor/executor_priority_tpg_policy.cpp:621),
  зовётся `:1126`/`:1441`) — ~12 scratch-векторов + `unordered_map` на ВЫЗОВ, ×action_cost за
  boundary → вынести scratch в член/thread_local pool. (Уже в очереди improvement-аудита, п.6.)
- **`taken_cell`** ([`:954`](../../src/executor/executor_priority_tpg_policy.cpp:954)):
  `std::vector<int>(executor->tpg.size(), -1)` зануляется заново на КАЖДЫЙ MCP-subtick /
  next_command (iron `tpg`~3.4M) → timestamp-схема (версионный счётчик вместо realloc+zero).
- **busy-wait spin** ([`executor_dispatch.cpp:4473-4481`](../../src/executor/executor_dispatch.cpp:4473)):
  spin-loop по `is_running()` жжёт ядро у MT-worker (`--threads>1`) → CV-wait (CV-инфра есть,
  нужна non-consuming обёртка).
- готовый флаг **`LORR_PREDICT_DELAY_PREFIX=-3`** ([`executor_dispatch.cpp:2740`](../../src/executor/executor_dispatch.cpp:2740),
  E[remaining|age], default-off) — A/B на delay-heavy картах. Источник: improvement-аудит P1.

### 10. [executor, баг] column-wrap в PRIORITY_TPG MCP/predict

**Verified:** `orientation_moves(env)` даёт `next_loc = curr_loc + moves[ori]` БЕЗ column-modulo
([`executor_priority_tpg_policy.cpp:1017,1070,1331`](../../src/executor/executor_priority_tpg_policy.cpp:1017)
и др.) → на правом столбце East (`+1`) перетекает в следующую строку, а bounds-only guard
(`0 ≤ next_loc < size`) это пропускает → искажает `predicted_states` / MCP-резолв на границе карты.
`forward_dest_cell` (`executor_dispatch.cpp`) — column-aware и существует (флагман multitick-predict
уже им пользуется). Живёт при `LORR_STEP_USE_EXECUTOR=1` / single-tick predict (флагман default-off
→ дремлет). Фикс: конвертить raw `moves[]`→column-aware на всех MCP/predict-сайтах. Источник:
improvement-аудит medium-correctness.

### 11. [scheduler, perf] rebuild_dp в отдельном фоновом потоке

Сейчас `rebuild_dp` (построение per-robot sorted dp[r]) идёт СИНХРОННО внутри `get_impl`
ПЕРЕД `solve` — solve ждёт его. На крупных картах (fulfill/iron) dp = O(R·M) HM-lookup'ов
доминирует в `get_impl` (видно по новым `scheduler.dispatch.rebuild_dp_ms_avg`). Идея: вынести
`rebuild_dp` в отдельный поток (как scheduler-DHM / movement-heatmap), чтобы `solve` НЕ ожидал
полного пересчёта, а брал готовые/частично-готовые строки. Сочетается с persist-dp
(`scheduler/dp_reuse.hpp`): фоновый поток непрерывно обновляет dp[r] oldest-first, а `solve` на
каждый scheduler-tick читает текущее (возможно слегка stale) состояние — занятые задачи отсеет
lazy-skip, новые подберёт fallback. Эффект: `get_impl` ≈ только `prepare`+`solve`, частота
обновления расписания растёт. Риски: гонка на dp[r] между фоновым builder'ом и solve-читателем
(нужен double-buffer / per-row атомарность, как у MovementHeatmap published_); согласование с
fresh-instance-контрактом (builder должен жить на одном persist-инстансе). Default-off, под флагом.
Источник: идея пользователя (2026-06-19), развитие persist-dp.
