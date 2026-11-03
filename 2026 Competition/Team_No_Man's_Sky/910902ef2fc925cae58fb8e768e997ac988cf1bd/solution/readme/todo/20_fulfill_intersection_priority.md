# FULFILL: повышенный приоритет агентов в клетках пересечения туннелей

**ЧАСТИЧНО СДЕЛАНО (2026-07-02, ветка planning-27):** реализован ОБОБЩЁННЫЙ механизм —
**ручное поле per-cell множителей приоритета из GG-редактора** (запрос юзера):
- слой "agent priority" в editor.html (`scripts/visualize_gg.py`): кисти paint/rect/pick
  по float-множителям, сохранение PRIORITY-блоком в тот же `guidance_graphs/<map>.txt`;
- C++: [`environment/priority_field.hpp`](../../src/environment/priority_field.hpp),
  загрузка в bridge (авто из `<map>.txt` или `LORR_LOAD_PRIORITY_FIELD=<path>`),
  применение в `EPIBTX::recompute_order_and_power`
  ([`epibtx/epibtx.cpp`](../../src/planner/epibtx/epibtx.cpp)) — `robot_power[r] ×
  field[pos_r]` ПОСЛЕ всех power-модификаторов, сортировка build-order по домноженному
  power (в т.ч. в uniform-ветке);
- режим-параметр `LORR_PRIORITY_FIELD` = DISABLE (default) / ENABLE / FILE / PROGRAM —
  зеркало `--guidances` (в benchmark.py — ось `--priority-fields`); байт-в-байт при DISABLE.

Осталось из исходной идеи: (а) нарисовать поле для fulfill (перекрёстки туннелей ×10-100)
и замерить по тест-протоколу ниже; (б) опционально автодетект intersection-клеток и
условие «домножать только сворачивающим» (п.2 ниже) — если ручное поле покажет сигнал.

## Идея (юзер)
Агент, стоящий на пересечении туннелей и желающий свернуть (например, наверх), выталкивается
«паровозиком» сзади дальше по горизонтали — пропускает свой поворот и ходит кругами. Дать
таким клеткам per-cell множитель приоритета (везде 1, на пересечениях 10-100): приоритет
агента, стоящего в такой клетке, домножается — его желание свернуть удовлетворяется раньше,
чем колонна его вытолкнет. Возможное место — GraphGuidance («клетка с повышенным приоритетом»).

## Что есть по коду
- Приоритет агентов — глобальный, per-cell множителя НЕТ:
  сортировка `order` по `robots[r].priority`
  ([`epibtx/epibtx.cpp:731-733`](../../src/planner/epibtx/epibtx.cpp)), затем `robot_power`
  (`:773-819`): база из order_weight, экспонента `robot_power_exponent` (cap 2.0 на
  WAREHOUSE/IRON `:798`), stuck-flatten (`:758+`), near-goal deprio RANDOM-only (`:839`);
  финальная сортировка по power (`:816-818`), stuck-tiebreak (`:852+`).
- Семантика power: агенты с большим power строятся раньше → их операции захватывают ресурсы
  первыми; в push-рекурсии порядок тоже решает, кто кого вытесняет.
- GraphGuidance ([`environment/graph_guidance.hpp`](../../src/environment/graph_guidance.hpp))
  хранит только веса действий `graph[pos][dir][action]` — клеточного канала приоритета нет,
  нужен отдельный вектор (в GraphGuidance или в планере).

## Что делать
1. **Детект intersection-клеток (precompute при init):** клетка узкого коридора, где
   открываются ортогональные выходы — свободна, лежит в сегменте ширины 1 и имеет свободных
   соседей и по горизонтали, и по вертикали. Начать с warehouse-регулярности; хранить
   `intersection_multiplier[pos]` (1.0 по умолчанию).
2. **Применение:** `robot_power[r] *= multiplier[pos_r]` после базового расчёта, до финальной
   сортировки (`epibtx.cpp:816`). ⚠ Домножать только агентам, чей желаемый ход — **поворот из
   коридора** (первый FORWARD лучшей операции ведёт в ортогональ / ΔHM минимален у
   ортогонального соседа), иначе поднимем весь «паровозик» и эффект обнулится.
3. **Env-knob:** `LORR_EPIBTX_INTERSECTION_POWER` (double, default 1.0 = чистый no-op),
   свип {3, 10, 100}.
4. **Сначала дёшево подтвердить гипотезу** «пропускает поворот и ходит кругами»: по
   series/логам — повторные посещения клетки одним агентом, осцилляции HM-dist к цели, WAIT у
   перекрёстков. Если картина не подтверждается — закрыть негативом без имплементации.
5. Взаимодействия: stuck-flatten (`:758`) поднимает уже застрявших — наш множитель
   превентивный (агент ещё не stuck); power-cap 2.0 на WAREHOUSE (`:798`) — множитель
   применять ПОСЛЕ капа, иначе срежется; uniform_power гейтится RANDOM-only и warehouse не
   трогает (память [[project_dense_noise_floor_flagship_ceiling]]).

## Тест-протокол
fulfill-A/B `--parallel 4 --threads 16`, 10k тиков, реальный delay, GG ENABLE; регрессия iron
(коридорный) `--parallel 4 --threads 16` и малых `--parallel 64 --threads 1`. Vs
[`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md), вывод вне шума (fulfill ~1-3%).

**Связанное:** [19_fulfill_corridor_flow.md](19_fulfill_corridor_flow.md) (та же зона, рычаг
«направление потока» вместо «приоритет на выходе»), [`../improve_fulfill.md`](../improve_fulfill.md).
