# Отдельная структура взвешивания агентов (AgentWeightModel)

## Что есть по коду (почему это рычаг)

`robot_power` — центральный вектор весов планера, он входит СРАЗУ в три места:
1. **build-order**: сортировка агентов по power desc
   ([`epibtx.cpp:865`](../../src/planner/epibtx/epibtx.cpp),
   [`epibtx_build.cpp:61`](../../src/planner/epibtx/epibtx_build.cpp));
2. **greedy-ценность операции**: `op_value = progress × robot_power[r]`
   ([`epibtx_build.cpp:563`](../../src/planner/epibtx/epibtx_build.cpp));
3. **LNS-objective**: `cur_score += sign · diff · robot_power[r]`
   ([`epibtx_score.cpp:701`](../../src/planner/epibtx/epibtx_score.cpp); там же
   obj_follow `:752`, arrive_bonus `:774`) — т.е. power = веса ОПТИМИЗИРУЕМОЙ функции:
   LNS буквально решает, чьим прогрессом жертвовать, по этим весам.

Сегодня вес = статичный rank-полином `((max_w − rank)/max_w)^exp` от `robots[r].priority`
(exp=3 на {SIMPLE,RANDOM,ROOM,MAZE}, иначе 2) + ad-hoc СТЕК default-off модификаторов в
[`recompute_order_and_power`](../../src/planner/epibtx/epibtx.cpp) (`epibtx.cpp:728+`):
`obj_uniform_power` (RANDOM-only, **+4.86% LNS** — доказанный вин), `obj_power_floor`,
`obj_stuck_flatten` (WAIT-стаж → 1.0), `PriorityField` (**fulfill +12.8%**),
`heat_priority` (movement_heatmap), `neargoal_deprio`, `stuck_tiebreak`. Каждый — точечный
хак со своим гейтом; базовый rank НЕ видит фактическое движение агента.

## Идея (юзер)

Отдельная структура, которая **грамотно задаёт веса агентам: наблюдает, как агент ходит
(хорошо/плохо), и выдаёт вес** — единая точка формирования весов вместо россыпи хаков.
**Тестировать ОБЯЗАТЕЛЬНО не только на EPIBTX, но и на EPIBTX_LNS**: именно LNS
оптимизирует функцию Σ diff·power и «скажет, как лучше ходить» — изменение весов сильнее
всего меняет поведение там.

## Дизайн-скетч

- Класс `AgentWeightModel`, persistent через solve'ы (паттерн `epibtx_deadlock_state`):
  per-agent аккумуляторы наблюдений —
  - EMA фактического прогресса HM-dist за окно K тиков (соединяется с 21B);
  - WAIT-стаж (`consec_wait_per_agent` уже есть);
  - реализуемость плана: доля исполненных vs запланированных ходов (delay/replan);
  - опционально позиционные сигналы (PriorityField / heatmap) — те же множители, но
    из одной точки.
- `weight(r) = base_rank_power(r) × g(наблюдения)`; форма g — env-knobs (λ, окно, decay,
  cap); **оба знака экспериментально**: «плохо ходит» → понизить (уступает потоку) vs
  повысить (вытащить) — урок 21B, знак неочевиден.
- Интеграция: одна точка вызова в `recompute_order_and_power`; default-off → байт-в-байт.
- Осторожности: starvation на ветке γ<1 (смотреть zero_task_pct); положительная обратная
  связь (обязательны decay+cap); **веса ≠ reward**: `obj_path_progress` reward в objective
  уже пробован и был НЕГАТИВ вне шума на fulfill+DHM (антагонист DHM, память
  [[project_dhm_fulfill_tuning]]) — не переизобретать reward-члены, менять именно веса.

## Тест-протокол

- **Оба планера обязательны**: `EPIBTX` (power → build-order + consider) И `EPIBTX_LNS`
  (power → objective); вердикт per-planner (они уже расходятся: fulfill-A EPIBTX>LNS).
  Финальное подтверждение — флагман `PEPIBTX_LNS`.
- Карты: dense-набор `--parallel 64 --threads 1` + fulfill-A/B `--parallel 4 --threads 16`;
  10k тиков, GG ENABLE, delay real, 2 прогона (среднее + разброс).
- Базы сравнения: (1) дефолт-стек (exp3); (2) **лучшие существующие рычаги как
  конкуренты** — `obj_uniform_power_random_only` на rand, `PriorityField` PROGRAM на
  fulfill: новая структура должна бить/поглощать их, а не только DISABLE.

## Связи

[21_dynamic_agent_priority.md](21_dynamic_agent_priority.md) (B = per-agent динамика —
прямой прекурсор, эта задача — её структурное обобщение),
[12_lns_objective_metric.md](12_lns_objective_metric.md) (форма слагаемого той же функции;
power — его сомножитель, менять согласованно),
[20_fulfill_intersection_priority.md](20_fulfill_intersection_priority.md) (PriorityField),
память [[project_dense_noise_floor_flagship_ceiling]] (uniform_power win),
[[project_dhm_fulfill_tuning]] (path_progress reward негатив).
