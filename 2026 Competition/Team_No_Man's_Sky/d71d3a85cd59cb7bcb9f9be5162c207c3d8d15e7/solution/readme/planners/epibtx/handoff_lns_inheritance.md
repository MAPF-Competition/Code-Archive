# Handoff: EPIBTX_LNS + inheritance of operations (warm-start) + fulfill-A

> Промпт для следующего агента. Контекст ниже самодостаточный — читать ВЕСЬ перед
> кодом. Источник истины — код, не этот файл; всё ниже валидировать по коду.
> Сборка/бенчи ТОЛЬКО через `scripts/run_remote.sh` (хост в скрипте, не подменять).

## TL;DR — что уже найдено (валидировано, simple+maze-A/B+room-A/B+rand-A/B/C/D, steps=10000, 2 повтора)

| config | TOTAL | Δ% vs flagship |
|---|--:|--:|
| OFF flagship (EPIBTX/STEP, solve_passes=2) | 43502 | — |
| warm-start наследование + solve_passes=5 | 48744 | +12.0% |
| **EPIBTX_LNS** (`LORR_ASYNC_STEP_LNS=1`, без наследования) | **53362** | **+22.7%** 🏆 |

**Победитель — EPIBTX_LNS (+22.7%).** Он уже есть в коде, просто default-off. Причина
силы: LNS крутит destroy/repair ДО ДЕДЛАЙНА каждый тик → тратит ВЕСЬ plan-бюджет;
multipass (solve_passes) сходится рано и запас не доедает. На реальном eval (бюджет
даётся на тик) это переносится — LNS его и использует.

Подробный разбор пути (что и почему пробовали) — `movement_analysis.md` в этой папке.

## Текущее состояние кода (всё под флагами, default-off → флагман байт-в-байт)

Новые флаги в `solution/src/utils/config.hpp` (`EpibtxConfig`) + env-парсинг в
`config.cpp` + чтение из kDefaults:
- `op_inherit` (`LORR_EPIBTX_OP_INHERIT`, default false) — warm-start наследование.
- `inherit_bonus` (`LORR_EPIBTX_INHERIT_BONUS`, default 4.0) — сила prefix-bias в pass 1.
- `gait_tiebreak` (`LORR_EPIBTX_GAIT_TIEBREAK`, default false) — отдельный эксперимент,
  маргинален (+1.5%, в шуме), НЕ трогать.
- `solve_passes` (`LORR_EPIBTX_SOLVE_PASSES`, default 2) — число проходов EPIBTX::solve.
- LNS-путь: `LORR_ASYNC_STEP_LNS=1` (читается в `async_step_planner.cpp::async_step_lns_enabled`).

⚠️ Также в `config.hpp` kDefaults флагман переключён на combined (EPIBTX/STEP/ENABLE/
PRIORITY_TPG) — это было для тестов; HEAD-сабмит был S-track (DEFAULT planner). Решить
с владельцем, оставлять combined или вернуть S-track.

### Как устроен warm-start наследования (РАБОТАЕТ, единственный рабочий из 5 вариантов)
Файлы: `epibtx.hpp/.cpp`, `async_step_planner.cpp`.
1. `EPIBTX::set_inherited_seed(prev_desires, prev_loc, prev_ori, tick)` — вычисляет
   `inherited_seed_[r]`: берёт op агента с прошлого boundary; если агент ПРОДВИНУЛСЯ
   (дельта pos/ori) → сдвиг `get_operation_next` (ABC→BCW); если НЕ продвинулся
   (delay/застрял) → оставляет как было (ABC). Валидирует primitive_lock + путь;
   иначе fallback 0 (WWW).
2. Бэктрекер стартует с обычного WWW (clear), но pass 1 идёт со СМЕЩЁННЫМ objective:
   в `get_smart_dist_IMPL` под флагом `inherit_bias_active_` добавляется prefix-bias к
   `inherited_seed_[r]` (op, совпадающий с унаследованным префиксом, получает бонус).
   → pass 1 строит решение, ПОХОЖЕЕ на прошлый план.
3. `EPIBTX::recompute_objective_unbiased()` — снимает bias (`inherit_bias_active_=false`)
   и ПЕРЕ-СЧИТЫВАЕТ `init_smart_dist_dp()` + `init_robot_desires()` БЕЗ него, СОХРАНИВ
   `desires`/`used_pos`/`used_edge` (решение pass 1).
4. pass 2+ — обычный EPIBTX::solve() с ЧИСТЫМ objective, стартует из inherited-like
   решения вместо WWW. Инерция задаёт точку старта, НЕ искажает оптимизацию.

В `async_step_planner.cpp` worker_loop (ветка `can_reuse`):
- перед `clear()`: `set_inherited_seed(...)` + `set_inherit_bias_active(true)`;
- в ветке `else` (multi-pass, НЕ lns): после первого `EPIBTX::solve()` →
  `recompute_objective_unbiased()` → цикл доп-проходов (solve_passes).
- захват плана для следующего boundary: `inherited_prev_desires = get_desires()` +
  позиции `local_robots[i].pos.get_pos()/get_dir()` ПОСЛЕ solve.

### ⚠️ Мёртвый код / провальные попытки (НЕ повторять, можно вычистить)
- `EPIBTX::apply_inherited_desires(...)` (epibtx.cpp) — порт post-solve EPIBTX_MICRO,
  НЕ вызывается (no-op был, 90% revert). Можно удалить.
- pre-solve seed (desires=inherited напрямую) → **−77%** (init_seed_desires Pass 2
  резервирует movement-пути наперёд → коллапс).
- prefix-bias во ВСЕХ проходах (не только pass 1) → **−12%** (искажает objective).
- inherited-first (унаследованную op первой в robot_desires) → **−5.8%** (пере-коммит).

## ЗАДАЧИ

### Задача 1 — solve_passes: вернуть «один прогон», задокументировать +12%
Multipass (`solve_passes>2`) — НЕ выбранный механизм (LNS лучше). Не гонять его свипом
снова. По желанию владельца: `kDefaults.planner.epibtx.solve_passes` оставить дефолтным
(2 — это штатный double-pass флагмана) ИЛИ выставить 1 (single solve). Зафиксировать
факт: **warm-start + `solve_passes=5` даёт +12%** (кривая 1..10: пик 5, плато 4–6,
дальше спад — уже записано в `movement_analysis.md`). Никаких новых свипов passes.

### Задача 2 — добавить warm-start наследование в EPIBTX_LNS (СЕЙЧАС СЛОМАНО) + тест
Проблема: ветка LNS в `async_step_planner.cpp` (`if (lns_enabled) { solve(0xC0FFEEULL); }`)
НЕ делает warm-start. `set_inherit_bias_active(true)` ставится перед `clear()`, но
`recompute_objective_unbiased()` живёт ТОЛЬКО в multi-pass `else`-ветке. Поэтому при
`op_inherit=1 + LNS=1` весь LNS-цикл идёт со СМЕЩЁННЫМ objective (тот самый −12%).

Фикс (привязка к коду — проверить по факту):
- `EPIBTX_LNS::solve(seed)` в `solution/src/planner/epibtx_lns/epibtx_lns.cpp:144`: после
  baseline `EPIBTX::solve()` (стр. ~146, опц. double-base) и ПЕРЕД LNS while-циклом
  (`while (... get_now() < end_time)`, стр. ~189) вставить:
  `if (get_config().planner.epibtx.op_inherit && inherit_bias_active_) { recompute_objective_unbiased(); }`
  → baseline solve строит inherited-like (biased), дальше LNS-цикл крутит destroy/repair
  с ЧИСТЫМ objective из этой точки. `inherit_bias_active_` уже выставлен в true из
  async (перед clear), recompute его снимет.
- Проверить, что `inherit_bias_active_` доступен в EPIBTX_LNS (наследник EPIBTX, поле
  protected — ок) и что `recompute_objective_unbiased()` не ломает LNS-инвариант
  (он трогает только smart_dist_dp + robot_desires, не desires/reservations).
- Прогон: `op_inherit=1 + LORR_ASYNC_STEP_LNS=1` vs чистый LNS (`op_inherit=0 + LNS=1`)
  на simple+maze-A/B+room-A/B+rand-A/B/C/D, steps=10000, ≥2 повтора. Цель — стэкнуть наследование поверх +22.7%.

### Задача 3 — тест fulfill-A (warehouse, реальный бюджет)
fulfill-A — ключевая eval-карта (test-system: 10000 агентов, sim_ticks=30000,
plan_budget=5000ms; см. `scripts/benchmark.py::TEST_SYSTEM_PARAMS`). Цель — проверить
БЮДЖЕТ-ПЕРЕНОС: LNS ест весь бюджет/тик, на fulfill это 5000ms × тысячи boundaries ×
10000 агентов — может быть очень медленно/упереться. Проверить:
- что `op_inherit`/LNS не ломают fulfill (warehouse-гейты, OOM — eval инстанс ≤64GB);
- throughput winning-config (LNS, LNS+наследование) vs flagship на fulfill-A.
- ⚠️ Полный fulfill-A с LNS может считаться очень долго — возможно урезать sim_ticks
  для смока (НО не plan_budget — он определяет LNS-поведение). Показать команду,
  ждать подтверждения (правило раннера).

## Команды (через run_remote.sh; CSV в results/ чистится каждый прогон — грабить по ssh)
```bash
# winning EPIBTX_LNS (baseline для задачи 2):
PULL_LOGS=0 ./scripts/run_remote.sh bench --scenarios simple maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D \
  --planners CONFIG CONFIG --steps 10000 --threads 1 --parallel 24 --combined-mode \
  --executor-env LORR_ASYNC_STEP_LNS=1 --csv results/lns.csv
# LNS + наследование (задача 2, после фикса):
#   добавить --executor-env LORR_EPIBTX_OP_INHERIT=1
```
Метрики «как ходят агенты» — `src/motion_metrics.cpp` (motion.rotation_waste_share /
idle_when_free_share / regress_move_share, все 0=идеал) + `scripts/trace_movement.py`.

## Правила (из solution/CLAUDE.md — соблюдать)
- Изменения под флагом, default-off, обратимо. Стиль файла. Комментарии — как в файле.
- Бенчи серийно (один build-каталог), показывать команду, ждать подтверждения долгих.
- 2 повтора маловато для точной точки (шум ±2-3% на тотале, dense rand ±10%/сценарий) —
  для тонких эффектов брать ≥3 повтора/медиану. +22.7% сильно выше шума, +12% — тоже.
- Гейтить нельзя по типу карты (владелец просил) — net должен оставаться плюсовым.
