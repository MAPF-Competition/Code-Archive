# 47. Reassign: штраф за смену задачи (анти-thrash / гистерезис)

**Компонент:** scheduler. **Ветка:** `scheduling-<N>`. **Статус:** идея (не начата).
**Приоритет:** P2 (плаузибельный рычаг, сначала дешёвая диагностика).

## Гипотеза (юзер, 2026-07-09)
При включённом **reassign** агент может **слишком часто менять назначенную задачу**. BACKGROUND-scheduler
пересчитывает расписание каждый фоновый цикл, и пока агент ещё не доехал до первого waypoint'а своей
задачи, его могут переназначить на другую (более близкую на текущий тик). Если задача-цель «дрожит»
цикл-к-циклу, агент разворачивается / петляет → потерянный travel и раскоординация. Особенно дорого на
warehouse (длинные коридоры, действие держится долго). Идея: **штрафовать смену задачи** — переназначать
только если новая задача выигрывает у текущей с запасом (гистерезис), а не при любом малом улучшении.

## Что уже есть в коде (проверено)
- **reassign включён во флагмане**: BACKGROUND, `bg_reassign_guard = 6`, `reassign_cap` ([config.hpp:3186-3189](../../src/utils/config.hpp)),
  сама логика — [scheduler_dispatch.cpp:238-284](../../src/scheduler/scheduler_dispatch.cpp) (сброс назначений
  + пин `reassign_cap` самых дальних) и `bg_reassign_guard` ([scheduler_dispatch.cpp:767-770](../../src/scheduler/scheduler_dispatch.cpp)).
- **`stability_bonus`** — уже реализованный «бонус за удержание текущей задачи»: в `get_dist` вычитается из
  cost задачи, которую робот уже везёт, делая её «ближе» → Hungarian реже переключает
  ([topk_hungarian_greedy_scheduler.cpp:122-124](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp),
  зеркало в [hungarian_greedy_scheduler.cpp:130-151](../../src/scheduler/hungarian/hungarian_greedy_scheduler.cpp)).
  Исходная задача робота трекается через `robot_prev_task`
  ([topk_hungarian_greedy_scheduler.hpp:124](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.hpp)).
  **Дефолт `stability_bonus = 0`** ([config.hpp:3090, 3111](../../src/utils/config.hpp)) — свип показал 0 лучшим
  (коммент config.hpp:3084), НО свип не изолировал именно thrash и мерил bonus, а не switch-margin.
- **Метрики числа смен задачи НЕТ** (grep `task_switch/reassign_count/times_reassigned` — пусто) → гипотезу
  сейчас нечем подтвердить данными.

## План
1. **Диагностика (дёшево, zero-perf-risk, СНАЧАЛА).** Добавить счётчик: сколько раз задача агента менялась
   ПОКА он ещё не доехал до первого waypoint'а (истинный thrash, не легитимное завершение), и распределение
   «сколько раз задача переназначалась до её выполнения». Вывести в out.json/CSV (по образцу mt.*-метрик,
   [config dump задача 14](14_stats_config_dump.md)). **Подтвердить по данным, что thrash реально высокий**
   на fulfill-A/B/C — иначе ось закрыть.
2. **Гистерезис-штраф (если thrash подтверждён).** Новый knob `LORR_SCHEDULER_REASSIGN_SWITCH_PENALTY`
   (default 0 = no-op, флагман байт-в-байт): переназначать на новую задачу только если её выигрыш по cost
   **больше** penalty (а не любое ε-улучшение). Отличается от `stability_bonus` тем, что это **порог на
   переключение**, а не постоянный бонус текущей. Альтернатива — пере-свипнуть `stability_bonus` конкретно
   под reassign-ON на warehouse, уже с новой диагностикой.
3. **A/B.** fulfill-A/B/C (warehouse — там reassign двигает +40..65%, thrash дороже всего) + dense-regression.
   Критерий: throughput ↑ вне шума без просадки малых карт.

## Риск / что помнить
- `stability_bonus = 0` был **sweep-оптимумом** → наивная «стабильность» уже проверялась и была нейтральна/
  вредна. Новизна оси — (а) сначала ДОКАЗАТЬ thrash диагностикой (её раньше не было), (б) порог-на-
  переключение (switch-margin), а не постоянный bonus. Без данных из шага 1 не тюнить.
- reassign_cap уже частично ограничивает переназначения (пинит все, кроме `reassign_cap` самых дальних) —
  учесть при интерпретации: сильный thrash возможен только среди reassignable-подмножества.
- Всё default-off / reversible, флагман байт-в-байт.

## Родня
- [35. Disabling agents / fleet-throttle](35_disabling_agents.md), [26. S-track gap](26_strack_gap_sjf.md) —
  соседние scheduler-оси. Механика reassign — [scheduler/improve.md](../scheduler/improve.md),
  память `project_background_scheduler_state`.
