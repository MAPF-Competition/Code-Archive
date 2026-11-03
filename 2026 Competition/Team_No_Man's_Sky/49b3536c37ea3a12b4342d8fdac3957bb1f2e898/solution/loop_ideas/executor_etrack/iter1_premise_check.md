# Executor E-track loop — iter1: верификация премис по коду

Дата: 2026-06-29. Ветка: `execution-1/delay-aware-stop-gate`.
Всё ниже **проверено по коду** (Simulator/ActionModel — корень репо, unmodifiable),
а не по `execution_track_research.md` (вторичный источник, частично опровергнут).

## Рецепт теста executor'а (верифицировано)

Чтобы executor-policy реально вызывалась, планер должен идти в `PlannerMode::DEFAULT`:
- `executor_dispatch.cpp:4294-4298` — `process_new_plan`: при `planner.mode != DEFAULT`
  уход в `process_new_plan_micro` (policy НЕ зовётся); при `== DEFAULT` —
  `get_executor(executor.type).process_new_plan(...)`.
- Флагман `planner.mode = STEP` (config.hpp:1809) → executor обходится (всем GO).

**Команда dev-loop (MSEPIBTX как быстрый планер, executor активен):**
```
--planners MSEPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE \
--executors DEFAULT PRIORITY_TPG \
--env-sweep LORR_PLANNER_MODE=DEFAULT --env-sweep LORR_TEST_OVERRIDES=0
```
- `LORR_PLANNER_MODE=DEFAULT` (config.cpp:249, env) — режим, где policy активна.
- `LORR_TEST_OVERRIDES=0` — иначе per-test override флипает малые карты STEP→SYNC_STEP
  (config.hpp:1801-1808), а SYNC_STEP так же обходит executor → policy тихо выключилась бы
  на simple/tunel/maze/room. **Обязателен для консистентного DEFAULT на всех картах.**
- Эталон «PRIORITY_TPG +24.85% на MSEPIBTX(3)» (config.hpp:2340-2342) мерили в этом же фрейме.
- threading: dense → `--parallel 64 --threads 1`; fulfill → `--parallel 4 --threads 16`.

## EXEC-02 / EXEC-03 (delay-aware STOP) — ПРЕМИСА ЛОЖНА, не имплементить

Research ставил их Tier-1 (priority 72/68): «delayed агенту форсится GO, Simulator
всё равно даёт W → Invalid Actions; STOP чинит ~50-60% reject'ов». **Это неверно:**

1. **`Simulator.cpp:177-181`** — в `move()`, ДО `model->step`:
   ```cpp
   if (curr_states[i].delay.inDelay) { actions[i] = Action::W; }
   ```
   Любой delayed агент форсится в W **независимо** от GO/STOP команды executor'а.
   (Дублируется `validate_actions_with_delay`, Simulator.cpp:349-358.)
2. **`ActionModel.cpp:775-784`** — ошибка («Agent waits instead of …») логируется ТОЛЬКО когда
   `decided==W && requested!=W`. Для delayed агента в `step` приходит уже `actions[i]=W`
   → `requested==W` → условие ложно → **ошибка не генерится**.
3. Вывод: GO vs STOP на delayed агенте → одинаковое действие (W), одинаковый ActionModel-результат,
   ноль изменений в Invalid Actions. EXEC-02 = **no-op**. EXEC-03 в буквальной форме (снять
   in-flight резервацию `next_loc` у delayed mid-primitive агента, policy:1339) — **опасен**:
   агент при снятии delay до-исполнит FW в `next_loc`; если её занял другой → collision → НОВАЯ ошибка.

**Не реализуем EXEC-02/03.** (Запись о негативе; research Tier-1 построен на ложной премисе про
источник Invalid Actions.)

## Реальный механизм Invalid Actions (верифицировано)

`errors.push_back` ровно в двух местах:
- `ActionModel.cpp:775-784` — executor скомандовал GO (requested = staged.front(), напр. FW),
  но recursive-resolver понизил до W (collision/dependency). = «оптимистичный GO → downgrade».
- `ActionModel.cpp:125` (внутри resolve) — конфликт пары агентов в цепочке зависимостей.

`predict_resolve`-финализатор PRIORITY_TPG (policy:1423+) уже зеркалит эту resolve-логику и
STOP'ает would-be-downgrade'ы. Остаточные reject'ы PRIORITY_TPG ~1-1.7% — это ГЭПЫ покрытия
predict_resolve.

## Критично: error-count — НЕ цель

Research-данные: «PRIORITY_TPG edge-model fix: −99.3% errors, но −27% throughput». То есть
агрессивный STOP-всех-конфликтных убивает поток (агенты, которые могли проехать, стоят). Значит:
- Минимизация Invalid Actions ≠ максимизация `numTaskFinished`.
- Оптимистичный GO (с частью downgrade'ов) НУЖЕН — часть «конфликтов» резолвится в нашу пользу.
- **Единственная цель — `numTaskFinished`.** Error-count = диагностика, не objective.

## Следствие для выбора первой идеи

Ранжирование research'а частично завязано на ложную «errors→throughput» связь → доверять нельзя.
Нужны **baseline-данные** (finished + reject-rate по картам для MSEPIBTX×{DEFAULT,PRIORITY_TPG} и
DEFAULT-planner×{…}), чтобы целить реальный bottleneck. Кандидаты-рычаги (валидировать по данным):
- **A. Staging / empty_staged** (process_new_plan): сколько агентов на тик с пустым staged → W.
  Для PRIORITY_TPG надо замерить (45% — цифра DEFAULT-executor'а, не наша).
- **B. Coordination quality** (priority order + predict_resolve gaps) БЕЗ over-STOP: ребаланс
  кто получает GO при contention. Осторожно — −27% урок про over-STOP.
- **C. Сам гэп** PRIORITY_TPG vs DEFAULT executor на этом фрейме — если мал/отрицателен, фокус сместить.

**Гейт: не коммитить код первой идеи до baseline-данных.** Baseline-прогон (dense + fulfill-A/B,
оба планера, оба executor'а) — следующий шаг, как только сервер вернётся.
