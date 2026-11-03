# Iter: STEP idle-redirect (per-tick fill пустых горизонтов) — НЕГАТИВ

Идея (юзер): в STEP EPIBTX коммитит горизонт по predicted-state; агент, доехавший
раньше / получивший новый таск, имеет ПУСТОЙ staged → стоит W (Simulator.cpp:164) до
next boundary. Per-tick pass даёт такому свободному idle-агенту жадный шаг к цели
(HM-дистанция, как PRIORITY_TPG), collision-safe через predict_resolve_external, НЕ
трогая committed-движения. Цель — закрыть STEP→SYNC gap на малых картах (simple −30%,
tunel −5%), не жертвуя fulfill.

Флаг `LORR_STEP_IDLE_REDIRECT` (default-off). Реализован, отлажен, прогнан, ОТКАЧЕН.

## Результат: НЕ РАБОТАЕТ (no-op + регресс от overhead)
| scenario | STEP (REDIR=0) | STEP+REDIRECT | дельта |
|---|--:|--:|--:|
| rand-C | 20308 | 17095 | **−15.8%** |
| rand-D | 10515 | 8065 | **−23%** |
| simple/rand-C/rand-D | — | hm_dist НЕ вызвался ни разу (idledbg=0) | no-op |

- **Функционально NO-OP:** на simple/rand-C/rand-D редирект-ядро (hm_dist) НЕ
  выстрелило ни разу. Причина: «пустой staged + есть цель» в STEP практически НЕ
  возникает. Агент, доехавший раньше, БЕЗ ЦЕЛИ (ждёт scheduler-назначения); к моменту,
  когда цель назначена, worker EPIBTX уже спланировал ему ход (staged НЕ пуст).
  scheduler+planner-пайплайн закрывает дыру синхронно → редиректить нечего.
- **Регресс несмотря на no-op:** per-tick `apply_step_idle_redirect` (lock
  task_data_cache_mutex + ensure_backend + цикл по агентам КАЖДЫЙ тик) даёт overhead;
  на boundary-тике (где main и так ждёт worker + worker держит cache-mutex в launch)
  это толкает next_command > move_time_limit(100ms) → move_all_wait tax → −15..−23%.
- **Баги по пути (исправлены, но не спасли):** (1) straple pos = env cell + 1
  (sentinel-offset, bridge_state_convert.cpp:162; sync_hm_targets:638) — без +1
  get_node → ASSERT 184 «invalid pos»; фикс = +1 offset + Position::is_valid() guard.
  (2) первая версия редиректила committed-W (coordination-уступки EPIBTX) → воевала с
  координацией. Ограничил пустым staged. (3) v2-«краши» денс-карт = ТАЙМАУТЫ от
  overhead (rand-A 19x медленнее), не asserts.

## Вывод / чему научились (НЕ повторять)
1. **STEP не оставляет «пустой горизонт + есть цель» дыр** — scheduler+planner
   закрывают их синхронно. «Fill пустых горизонтов» бьёт по несуществующей проблеме.
2. **STEP→SYNC gap на малых = prediction-error в COMMITTED ходах** (план по неверному
   predicted-state), НЕ простой пустых горизонтов. Чинить это = переопределять
   committed-ходы дивергентных агентов = воевать с joint-координацией (прив-арт
   `LORR_STEP_USE_EXECUTOR` уже показал регресс) ИЛИ полный re-solve = SYNC (теряет
   на fulfill). Free lunch'а нет (подтверждает E1/E2).
3. **Per-tick pass в STEP опасен:** любой O(n)+lock на каждый тик рискует move_all_wait
   tax на boundary (как E1 full-budget). Если делать реактивный слой — он должен быть
   почти-бесплатным И не лочить cache-mutex (контест с worker).

Рекомендация: эта ветка идей (улучшать STEP реактивным репэйром) — низкий EV. Score-
прирост искать в другом (scheduler matching, guidance/DHM, heatmap-spread +4.5% dense,
ClusterPDB — см. project backlog), а не в STEP-mode-репэйре.
