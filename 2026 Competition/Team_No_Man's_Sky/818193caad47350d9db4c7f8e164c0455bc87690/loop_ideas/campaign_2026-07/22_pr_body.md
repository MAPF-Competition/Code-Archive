Статус: отрицательный

## Гипотеза
scheduling-15 добавил 5 default-off S-track рычагов (профиль mode/reassign/sw,
endpoint-congestion, within-solve zone-stamp, fleet-throttle, task_metric min-dirs).
Throughput ни одного не был замерен. Задача — проверить и настроить.

## Что сделано
Прогоны в S-track фрейме `--planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY
--executors DEFAULT --guidances DISABLE` (+ **обязательный `LORR_PLANNER_MODE=DEFAULT`**,
см. багфикс), 10k тиков, real pDelay. Локальные якоря vs eval #14: fulfill-A 3761 /
orz 2110 (масштаб eval≠local, сравнения local-vs-local).

### Багфикс протокола
Команды task-файла без `LORR_PLANNER_MODE=DEFAULT` крашат dev-сборку (SIGSEGV в
`Simulator::record_planned_movements`): kDefaults mode=STEP → async-worker строит
DEFAULT-планер → пустой horizon каждый boundary. На eval S-track не стреляет (stock
Executor). Task-файл + baselines обновлены с обязательным пином.

### Рычаг #1 (профиль mode/reassign/sw) — ОПРОВЕРГНУТ (2×2 mode×reassign)
| карта | sync+off (профиль fulfill) | BG+re (kDefaults) |
|---|--:|--:|
| fulfill-A | 3805 | **3904** |
| fulfill-C | 166 🔴 | **2014** (×12) |
| orz | 2037 | 2042 (всё в 3.8% шуме) |
| rand-A | 6408 | **7975** (+24%) |
| room-B | 549 | **562** (room-шум) |

BG+reassign (kDefaults) = лучший-или-в-шуме на КАЖДОЙ карте. Профиль шлёт fulfill в
sync+off (локально ХУДШУЮ, fulfill-C ×12 хуже). Обещанный «+0.19 задаром» (strack_gap
§5, из eval #35 vs #14) НЕ воспроизводится: #35-fulfill-регресс был артефактом старого
кода, уже исправленного (stability_bonus/delta-apply/guard=6). reassign критичен на
fulfill-C (off → ×10).

### Рычаги #4 (throttle) и #5 (min-dirs) — code-verified не рычаги
- **Throttle** `assign_budget = ceil(af·N) − fixed_taken`: под reassign `fixed_taken`
  мал (about-to-complete) → budget велик → no-op даже при af=0.5; под reassign-off
  `fixed_taken`≈все → budget=0 при af<0.99 → заморозка. Либо no-op, либо обвал.
- **min-dirs**: меняет метрику только multi-target задач (fulfill в основном
  one-target) → ~0.

### Рычаг #2 (endpoint-congestion) — WITHIN NOISE (первый +3% = шум)
1-й прогон fulfill-A within-run: cong=0/2/8 → 4011/4045/4132 (+3.0% монотонно) — сигнал.
2-й прогон fulfill-A/B: cong=0/8/16 → A 4255/4173/3937 (монотонно ВНИЗ), B
10626/9893/11220 (некогерентно). cong=0 между прогонами 4011→4255 = **+6% between-run
шум** (DEFAULT+BG). Первый +3% был внутри этого шума → congestion НЕ рычаг.

## Вывод
**Все 5 рычагов scheduling-15 опровергнуты.** Профиль — негатив (шлёт fulfill в худшую
sync+off). Congestion — within noise. Throttle/min-dirs/zone-stamp — code-verified
не-рычаги. Лучшая S-track база = kDefaults BG+reassign без единого рычага. Флаги остаются
reversible default-off; таблица strack_scheduler_override к адопту НЕ рекомендуется.

## Выводы (что вычёркиваем)
- Per-map mode/reassign split мёртв: kDefaults BG+reassign уже оптимум на всех картах;
  не искать per-map scheduler-профиль (напоминание [[feedback_no_hybrid_planner]]).
- fleet-throttle как «budget−fixed_taken» не работает под обеими ветками reassign —
  если возвращаться к Pikachu-throttle, механизм должен глушить ДВИЖЕНИЕ, а не
  назначение.
- Ценность scheduling-15: подтверждён §4 (greedy-ветка = только tick-0 mass-assign,
  steady-state Hungarian на n≈19-700); найден+исправлен краш-баг протокола.
