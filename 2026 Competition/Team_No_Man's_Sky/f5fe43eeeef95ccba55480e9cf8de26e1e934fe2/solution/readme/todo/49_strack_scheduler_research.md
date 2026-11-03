# 49. S-track: улучшить scheduler (throttle исчерпан → orz-коридоры)

**Компонент:** scheduler (TOPK BACKGROUND+reassign) на Scheduling-track. **Статус:** ✅ РЕШЕНО
частично — найден **spatial-spread active set** (+9-10% на orz, scheduling-21, 2026-07-11), первый
рычаг сверх throttle-потолка; вшит per-map orz. Остальные scheduler-механики исчерпаны (корень: orz
корридоры безальтернативны → reroute/confinement мертвы). **Приоритет:** P1 закрыт по scheduler-only
рычагам; дальнейший orz-прогресс к конкуренту (9915) требует flow-контроля, недоступного на S-track.

## ✅ Найдено: spatial-spread active set (scheduling-21, 2026-07-11)
Держать активный throttle-флот РАЗНЕСЁННЫМ по зонам (round-robin), а не F·N ближайших → параллельные
коридоры → +9-10% (baseline ~3520 → ~3850, 2-run). Флаг `LORR_SCHEDULER_SPREAD_ACTIVE_ZONE` default-off,
вшит orz=48. Полный разбор — `readme/scheduler/results.md` + `loop_ideas/strack_orz/results.md`.

## Что уже сделано (fleet-throttle свип #57–#66) — ЗАКРЫТО

Полный свод + мастер-таблица (tasks по всем картам × F, per-map оптимумы, сравнение с конкурентом):
[`scheduler/strack_uniform_throttle_sweep.md`](../scheduler/strack_uniform_throttle_sweep.md).

Кратко (на #68-базисе):
- **Пик единого F = 0.8** (Total 5.201) — бьёт прошлый per-map тюнинг #58 (5.051), т.к. #58 над-троттливал
  fulfill-B (+10%) и rand-A (+24%).
- **Потолок «лучший F на карту» (гибрид) = 5.590** (uniform-0.8 + orz 0.4 + fulfill-A/C 0.6 + bos 0.85).
  Per-map оптимумы: bos ~0.85, warehouse-B/rand/room/maze ~0.8, fulfill-A/C ~0.6, orz ~0.4.
- **Разрыв с конкурентом (5.720) в максимуме = −0.130, и это ВЕСЬ orz** (orz −0.193; всё кроме orz =
  **+0.063**, т.е. без orz мы ВПЕРЕДИ). **Закрой orz — мы первые на S-track.**
- Выигрываем 5 карт (rand-A +2523 крупно, maze-B, fulfill-C, bos, room-B).

## Шаг 0 (дёшево, сразу): гибрид-сабмит ≈5.59

Собрать сабмит-кандидат = **uniform-0.8 база + per-map override**: orz 0.4, fulfill-A 0.6, fulfill-C 0.6,
bos 0.85 (остальные 0.8). Ветка `scheduling-2X/strack-hybrid`, `track=SCHEDULER`. Ожидаемо новый лучший
S-track ≈5.59 (+0.5 над стартовым #57 5.107). Значения `active_nearest_fraction` per-map — в
`config.hpp::test_config_override` (гейт `track==SCHEDULER`).

## Шаг 1 (главный рычаг): orz-коридоры (−0.193 = весь гэп)

**Диагноз:** глобальный/per-map throttle orz исчерпан (весь свип 3981→5884, пик 5884@F=0.4). Конкурент
делает **9915 тем же stock-планером** → чисто scheduler-провал коридоров. На S-track guidance DISABLE →
lane-GG (наш combined-прорыв orz 20899) НЕДОСТУПЕН → лечить только scheduler'ом.

**Кандидаты (по приоритету):**
1. **`throttle_stuck_zone`** — динамический fleet-throttle по stuck-зонам (уже в `config.hpp`, default
   `0`=off): троттлит агентов ТОЛЬКО в застрявших зонах-коридорах, не глобально. Прямой кандидат под
   orz-гридлок (глобальный F душит остальные карты, точечный — нет). Свип
   `LORR_SCHEDULER_THROTTLE_STUCK_{ZONE,TICKS,MIN,PARK_OWNERS}` на orz. **⚠ Механизм 2 из задачи 35 —
   на сервере НЕ проверялся** (ночной свип убит).
2. **congestion-aware назначение** / SJF-вес `task_metric_weight` (гипотеза occupancy-blindness из
   задачи 26): назначать задачи, разгружающие коридоры.

**Фрейм S-track (обязательно):** пин `LORR_PLANNER_MODE=DEFAULT` (иначе SIGSEGV, см. задачу 22/26);
`track=SCHEDULER`. Якоря: [`topk_hungarian_greedy_scheduler.cpp`](../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp)
(fleet-throttle v2 + stuck-зоны), `config.hpp::test_config_override` / базовый `scheduler.throttle_stuck_*`.

## Шаг 2 (вторично): warehouse fulfill-A/B (−0.087)

fulfill-A хочет 0.6 (уже в гибриде); дальше — congestion-cost в матчинге (scheduler-DHM) под склад.

## Связанные задачи
- [26. S-track: закрыть gap (SJF)](26_strack_gap_sjf.md) — occupancy-blindness / SJF-вес.
- [35. Disabling agents](35_disabling_agents.md) — throttle-механизмы (1 = свип этой задачи, ЗАКРЫТ;
  2 = stuck-зоны = шаг 1 здесь).
- Свод свипа: [`scheduler/strack_uniform_throttle_sweep.md`](../scheduler/strack_uniform_throttle_sweep.md).
