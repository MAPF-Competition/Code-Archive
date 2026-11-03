# iter1 — анти-thrash scheduler (maze/room, flagship plain EPIBTX SYNC d3, eval-ticks)

Фокус: reassign 49-66% на ВСЕХ семьях (крупнейшая боль room: 64-66%, plan_err 26-46k).
Все идеи — env-gated, default-off, reversible, **без пересборки** (флаги парсятся из env в `config.cpp`).

## Верификация по коду: срабатывают ли guard'ы на maze/room?

**Где живут guard'ы:** `src/scheduler/scheduler_dispatch.cpp`, BACKGROUND apply-pass (строки 948-1153).
Внешние гейты (все выполнены на флагмане maze/room):
- `is_straple_scheduler` = `sch_type != DEFAULT` — флагман `TOPK_HUNGARIAN_GREEDY` (config.hpp:3534) ✔
- `scheduler.mode == BACKGROUND` (config.hpp:3540) ✔
- `reassign_active = scheduler.enable_reassign` = **true** (config.hpp:3684) ✔
- `strack_profile` (opt-in `LORR_SCHEDULER_STRACK_PROFILE=1`) — **default-off** (shared_env_bridge.cpp:330),
  значит per-map strack-override НЕ применяется на флагмане → держатся kDefaults. Даже если бы применился,
  для MAZE/ROOM он форсит `{BACKGROUND, reassign=1}` (config.hpp:2816-2824) — reassign всё равно ON.

**Классификация карт** (`infer_map_type_from_map_basename`, shared_env_bridge.cpp:140-144):
`maze-*`→`MapType::MAZE`, `room-*`→`MapType::ROOM`. **Ни одна не RANDOM и не WAREHOUSE.** Отсюда:
- `bg_reassign_guard_random` (деф 0) переопределяет `bg_reassign_guard` ТОЛЬКО при `map==RANDOM`
  (dispatch:1016-1020) → **NO-OP на maze/room**. Живёт общий `bg_reassign_guard=6`.
  ⚠ Комментарий config.hpp:1872 («guard=3 → maze-A/B+room-A/B+rand...») **вводит в заблуждение**: по коду
  `LORR_SCHEDULER_BG_REASSIGN_GUARD_RANDOM` на MAZE/ROOM не срабатывает (там map_type=MAZE/ROOM, не RANDOM).
- `reassign_switch_margin_pct_warehouse` (деф 5) применяется ТОЛЬКО при `map==WAREHOUSE`
  (dispatch:936-940) → на maze/room используется ОБЩИЙ `reassign_switch_margin_pct` (деф 0).

Ни один из четырёх thrash-guard'ов НЕ гейчен по track (в отличие от `active_nearest_fraction`,
который track==SCHEDULER → no-op на Combined). → все живут на Combined-флагмане.

## Разбор флагов (имя / деф по коду / где срабатывает / что делает)

| флаг | parse | деф | anchor (guard) | механизм |
|---|---|---|---|---|
| `LORR_SCHEDULER_REASSIGN_PINGPONG_GUARD` | bool (cfg:574) | **false** (hpp:3704) | dispatch:1112 | внутри `worker_switch`: блок смены если `w_out == previous_task(agent)` (задача до текущей) → гасит осцилляцию T1→T2→T1 |
| `LORR_SCHEDULER_REASSIGN_MIN_HOLD_TICKS` | nonneg_uint (cfg:571) | **0** (hpp:3701) | dispatch:1093-1099 | ВНЕ worker_switch: пинит задачу с `assignment_age < min_hold` (cooldown по времени). Ловит ДАЛЬНИХ молодых, которых Manhattan-guard пропускает |
| `LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT` | nonneg_uint (cfg:572) | **0** (hpp:3702) | dispatch:1127-1147 | внутри worker_switch: держит cur если новая цель ближе по HM менее чем на margin% |
| `LORR_SCHEDULER_REASSIGN_MAX_SWITCHES_PER_WINDOW` + `_SWITCH_WINDOW_TICKS` | nonneg / pos_uint (cfg:575-576) | **0** / **50** (hpp:3705-3706) | dispatch:1117-1124 | внутри worker_switch: заморозить агента если `switches_in_window >= max` (частотный лимит) |
| `LORR_SCHEDULER_BG_REASSIGN_GUARD` | nonneg_uint (cfg:568) | **6** (hpp:3685) | dispatch:1076-1088 | ЕДИНСТВЕННЫЙ живой guard сейчас: пинит НЕоткрытую задачу если владелец в Manhattan≤guard от её waypoint'а (анти-lag-error). ↑guard = консервативнее |

Тред-трекер (`ReassignThrashTracker`, dispatch:341-520) наполняет данные для guard'ов на planner-track
(observe при `is_straple_scheduler`, dispatch:929-932): `assign_system_tick_` (для min-hold),
`task_before_current_` (для ping-pong), `switch_count_window_` (для частотного лимита). Данные РЕАЛЬНЫЕ,
не заглушка. Guard'ы только ПИНЯТ задачу за владельцем → агент не простаивает (correctness ок).

## Что уже прогнано (не повторять)
`SWITCH_MARGIN_PCT={0,5,10,20,40}` (todo 53 §6): reassign 51%→21%, но finished ~плоско (в шуме),
по Σ семейств лёгкий минус (maze −3..−9%). НО: (а) грубая сетка, низ 1-3 НЕ мерян; (б) три других
механизма (min-hold / ping-pong / max-switches) НЕ трогали ни разу; (в) maze base шумит ±22%.
`stability_bonus` (cost-discount) REFUTED — но это ДРУГОЙ класс (порог-на-cost, не порог-на-APPLY).

⚠ **Тики масштабируются с action_cost:** maze-A ac10, maze-B ac5, room-A ac3, room-B ac10. Планер-окно
предположительно ≈ action_cost тиков → `min_hold` интерпретировать в ДЕЙСТВИЯХ (min_hold=20 = ~2 действия
на ac10, ~7 на ac3), а не «тиках». Значение ниже action_cost пинит лишь на 1 окно (тик назначения).

---

## Идеи (2-4, конкретные флаги + значения для свипа)

### И-A3. Ping-pong guard — cheapest, binary, UNTESTED
`LORR_SCHEDULER_REASSIGN_PINGPONG_GUARD=1`
- **Деф false** (hpp:3704), fires на maze/room (нет map/track-гейта; внутри worker_switch, dispatch:1112).
- **Боль:** reassign 49-66%. Точечно бьёт осцилляцию A→B→A (по `previous_task`).
- **Ожидание:** самый дешёвый первый зонд (нет тюнинга, бинарный). reassignment_rate ↓ на долю ping-pong-смен;
  если A→B→A часты на узких maze-коридорах/room-дверях — committed-путь перестаёт выбрасываться → +throughput.
  Риск: узкий guard, может не покрыть достаточно смен.

### И-A2. Min-hold cooldown — time-based, UNTESTED, ортогонален switch-margin
`LORR_SCHEDULER_REASSIGN_MIN_HOLD_TICKS ∈ {5,10,20,30}` (свип; scale-aware по action_cost)
- **Деф 0** (hpp:3701), fires на maze/room (нет map/track-гейта; dispatch:1093, ВНЕ worker_switch).
- **Боль:** reassign 64-66% room + plan_err 26-46k (per-tick re-target churn). Ловит ДАЛЬНИХ молодых
  (Manhattan-guard их пропускает — он только про близких к waypoint).
- **Ожидание:** «дрожь» цели окно-в-окно гаснет, агент успевает ПОЕХАТЬ к задаче вместо разворотов
  (rot_oh). Механизм ≠ дистанция (switch-margin flat) → отдельный шанс. ⚠ 20-30 на room-A(ac3)=~7-10 окон,
  на maze-A/room-B(ac10)=~2-3 окна — эффект по семьям разный.

### И-A1. Fine switch-margin — низкая полоса 1-3, НЕ мерена
`LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT ∈ {1,2,3}` (опц. +5)
- **Деф 0** (hpp:3702) — на maze/room активен ОБЩИЙ field (warehouse-вариант не применяется, map!=WAREHOUSE,
  dispatch:936-940). fires на maze/room.
- **Боль:** reassign, малополезные смены (<N% выигрыша по HM). Гипотеза todo 47 = 1-5%, свип 5-40 пропустил низ.
- **Ожидание:** отсекает копеечные смены не трогая крупные. Ниже 5 может дать сигнал, которого не было на 5-40.
  Риск: прошлый свип был плоским → низкий приоритет vs A2/A3.

### И-A6. Комбо (механизмы ортогональны: осцилляция/время/частота)
После A1-A3 взять best-of-each и прогнать попарно:
- `LORR_SCHEDULER_REASSIGN_PINGPONG_GUARD=1` + `LORR_SCHEDULER_REASSIGN_MIN_HOLD_TICKS=<best>` (напр. 20)
- опц. добавить частотный лимит: `LORR_SCHEDULER_REASSIGN_MAX_SWITCHES_PER_WINDOW ∈ {2,3}` при
  `LORR_SCHEDULER_REASSIGN_SWITCH_WINDOW_TICKS ∈ {50,100}` (деф 0/50, hpp:3705-3706, dispatch:1117).
- вторичный knob — единственный ЖИВОЙ guard: `LORR_SCHEDULER_BG_REASSIGN_GUARD ∈ {10,15}` (деф 6, hpp:3685)
  = БОЛЕЕ консервативный near-waypoint пин (↑ = анти-thrash; ↓3 = pro-reassign, обратное направление).
- **Ожидание:** три разных механизма могут складываться там, где один плоский. Судить по Σ семейств
  (room надёжнее maze: N=200 vs N=50 ±22%), 2 прогона, дельта вне шума.

## Методология прогона
maze: `run_remote.sh --scenario-group maze-ab --eval-ticks --delay-scale 20`; room:
`--scenario-group room-ab --eval-ticks`. `SSH_OPTS="-p 2222"`. Метрики-компаньоны:
`scheduler.reassignment_rate` (ДОЛЖЕН падать) + `finished` (главное). Судить по Σ семейств + стабильным
вариантам (-1/-2/-3/-4), НЕ по шумным эталонам maze A/B. Приоритет цели = room (reassign 64-66%).
