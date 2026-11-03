# 11 — uniform (robot_power=1) на всех картах + shuffle-passes под uniform

**Статус:** открыто. Follow-up к win `uniform-RO` (PR #15, флаг `LORR_EPIBTX_OBJ_UNIFORM_POWER` +
`_RANDOM_ONLY`, eval rand-A +6.3%). Сейчас эффект загейчен RANDOM-only (full-gate вредил maze/room
−14..−16%), систематического per-map замера НЕ делали.

## Задача A — перепроверить uniform (вес=1 в планере) на fulfill И остальных картах
Прогнать A/B `LORR_EPIBTX_OBJ_UNIFORM_POWER=0,1` **БЕЗ** random_only-гейта по картам: fulfill-A/B/C,
iron, orz + simple/tunnel/maze/room (rand — контроль). Выяснить: помогает / вредит / нейтрал И
**НАСКОЛЬКО** на каждой.
- Особенно **fulfill** (warehouse) — там uniform НИКОГДА не тестили (random_only гейт его исключает
  → сейчас байт-в-байт). Цель: понять, где гейт можно расширить за пределы RANDOM, а где вреден.
- Threading: fulfill/iron → `--parallel 4 --threads 16`; orz серийно (`--parallel 1 --threads 16`,
  ~78GB); мелкие → `--parallel 64 --threads 1`. НЕ смешивать крупные и мелкие в одной команде.
- Шум: мелкие single-scenario карты ±5-6% (см. память `project_dense_noise_floor_flagship_ceiling`)
  → byte-identical контроль / >6% порог; rand/fulfill (большой объём) детектируемее.

## Задача B — shuffle agent-order в solve-passes под uniform
Идея (юзер): раз при uniform `robot_power=1` у ЛЮБОГО r, priority-сортировка в
`recompute_order_and_power` **вырождается** (все веса равны → порядок build'а почти произвольный,
tie-break по индексу). → делать несколько solve-проходов, КАЖДЫЙ с РАЗНЫМ случайным порядком агентов
(`std::shuffle(order)`), брать лучший по `cur_score`. Под uniform это даёт дешёвое разнообразие
best-of-N, которого flat-вес лишает (в обычном EPIBTX порядок задан priority — тут его нет).
- Точки: [`planner/epibtx/epibtx_solve.cpp`](../../src/planner/epibtx/epibtx_solve.cpp) (`EPIBTX::solve`,
  multi-pass) + [`epibtx.cpp`](../../src/planner/epibtx/epibtx.cpp) `recompute_order_and_power`
  (~стр. 794, где под uniform сорт скипается).
- ⚠ LNS уже шафлит order между свипами (`epibtx_lns.cpp:358`) — проверить, не дублируется ли;
  идея именно для **GREEDY-passes** (EPIBTX base / seed), не для LNS-цикла. Связано с
  [06](06_epibtx_multipass_why.md) (почему multi-pass даёт +19%).
- Флаг default-off; замер на rand (детектируемо, floor ~0.3%) + dense.

**Связанное:** [06](06_epibtx_multipass_why.md), память `project_dense_noise_floor_flagship_ceiling`,
`project_micro_planner_state`; `loop_ideas/uniform_power_random_only/results.md`.
