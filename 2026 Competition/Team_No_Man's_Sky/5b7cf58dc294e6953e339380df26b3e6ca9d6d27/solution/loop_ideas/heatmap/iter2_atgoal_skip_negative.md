# iter2 — at-goal heatmap-poisoning skip — НЕГАТИВ (2026-06-23)

Гипотеза (backlog #2): executor-side PRESENCE-коллектор
(`collect_movement_heatmap_from_execution`, executor_dispatch.cpp:433) эмитит heatmap
для КАЖДОГО активного агента, включая припаркованных НА цели (ждущих next-task). Они
раздувают field_max → MAXNORM душит реальные пробки. Планер-сторона уже не награждает
at-goal (epibtx.cpp:1363); executor-side НЕТ (комментарий :425 — цель executor-side
недоступна, env->goal_locations пуст).

Фикс (реализован, ОТКАЧЕН): флаг `LORR_EPIBTX_STUCK_SKIP_ATGOAL` (default-off) —
снимок целей из bridge-кэша (раз на тик под мьютексом) + skip emit для агентов где
`loc == goal_cell`. Поверх включённого cheby-spread (iter1).

## Результат: НЕ помогает (1-rep A/B, small/dense, OFF→ON)
| family | OFF | ON | Δ |
|---|--:|--:|--:|
| rand | 50995 | 51358 | +0.71% (в шуме) |
| tunnel | 4389 | 4311 | −1.78% |
| simple | 862 | 745 | −13.57% |
| maze | 1266 | 1264 | −0.16% |
| room | 2216 | 2209 | −0.32% |
| **TOTAL** | 59728 | 59887 | **+0.27%** (в шуме) |

## Вывод: REJECT (default-off, код откачен)
- Чистого выигрыша нет: rand +0.71% и total +0.27% — внутри ~2.5% dense-шума;
  small-карты (simple −13.6%, tunnel −1.8%) в минус.
- **Почему гипотеза не сработала:** присутствие агентов, сходящихся НА популярную цель,
  — это РЕАЛЬНАЯ пробка (hotspot, который стоит объезжать), а не «poison». Снятие
  at-goal-сигнала = neutral на dense (убирает и шум, и полезный сигнал) + вредит на
  мелких. At-goal presence ≈ legit congestion, не артефакт.
- Реализация корректна (компилируется, ран чистый), но рычаг пустой. Не повторять.
  Снимок целей из кэша + per-tick mutex добавляли бы overhead при ON (no-op при OFF).
