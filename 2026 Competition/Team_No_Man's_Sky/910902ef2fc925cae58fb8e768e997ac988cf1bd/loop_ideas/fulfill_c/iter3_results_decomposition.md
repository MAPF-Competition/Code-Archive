# fulfill-C iter3 — окончательная декомпозиция + архитектурная развилка

Все прогоны: `run_remote.sh --scenarios fulfill-C --parallel 2 --threads 16`,
10000 тиков, EPIBTX флагман.

## Полная таблица (10000 тиков)
| mode | dijkstra | finished | thr | вывод |
|---|---|---:|---:|---|
| STEP | ON (флагман) | 4399 | 0.440 | baseline |
| STEP | OFF | 3896 | 0.390 | dijkstra в STEP даёт +13% |
| **SYNC_STEP** | ON* | **8689** | 0.869 | *SYNC не пересчитывает dijkstra |
| **SYNC_STEP** | OFF | **8971** | 0.897 | ≈ON → dijkstra в SYNC не работает |
| DIV=25 / 35 | ON | 5591 / 3662 | | гейт интермиттентен → thrashing |
| REJ=0 / 30 | ON | 5957 / 4294 | | REJ=0 каждый boundary → 5957 (overhead) |

## Диагноз (окончательный, conf 9/10)
- **Коллапс fulfill-C = чисто PIBT-prediction.** STEP (план на предсказании
  action_cost=10 тиков вперёд) ≈ 4000; SYNC (план на actual) ≈ 8800. ~2×.
- **dijkstra ни при чём:** в STEP +13%, в SYNC не считается. Не он причина.
- **Гейты RESOLVE_DIV/REJ не работают:** интермиттентное срабатывание +
  overhead async-машинерии (poll + predict_resolve oracle на 10000 + launch
  воркера + дискард-solve) → потолок 5957, не дотягивает до чистого SYNC 8689.
- **Окно нельзя укоротить** (iter3_step_period): staged-примитив держится
  action_cost тиков, переплан mid-primitive (66% агентов) — no-op.

## Архитектурная развилка (почему нельзя просто переключить)
- **dijkstra HM пересчитывается ТОЛЬКО в async-воркере STEP-режима.** Глобальный
  SYNC_STEP выключит dijkstra на ВСЕХ картах → потеря +24%/+13% на fulfill-A/B
  (рывок #36) + fulfill-A теряет speculation-бонус (#31→#32 −8%) → fulfill-A
  падает с LH 1.000. Net по total — отрицательно.
- Чинить fulfill-C (нужен SYNC/actual) И сохранить dijkstra+STEP на остальных =
  **посценарная развилка mode по action_cost** (fulfill-C ac=10 vs A/B ac=5/3).
  ac=10 карты: fulfill-C, maze-A, room-B, rand-B (разные map_type).
- Это **policy change** (AGENTS.md: «Do not implement map-type-specific planner
  dispatch unless the user explicitly authorizes»). Формально это не map_type и
  не planner-type dispatch (planner всегда EPIBTX, меняется только mode), и
  проект уже гейтит эффекты флагами (*_RANDOM_ONLY, dijkstra_warehouse) — но
  решение по флагману за пользователем.

## Ожидаемый эффект фикса
SYNC_STEP fulfill-C: ~8800 @ 10k → eval ~11820 @ 25k → score 11820/17454 =
**0.677 vs текущие 0.517 (+0.16)**. Сильное улучшение, как просил юзер.
По физике: SYNC на малых ac=10 картах (maze-A/room-B) тоже должен доминировать
(memory: «на малых/средних SYNC доминирует STEP»). Нужна валидация.
