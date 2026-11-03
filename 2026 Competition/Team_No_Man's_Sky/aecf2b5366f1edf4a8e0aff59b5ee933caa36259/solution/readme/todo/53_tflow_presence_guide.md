# 53. Доработать presence-heatmap TrafficFlow guide (русло уходит вбок, слабое следование)

**Статус:** механизм собран и работает, но недоведён. Ветка `planning-38/tflow-presence-heatmap-orz`.
Всё **default-off** (флагман байт-в-байт): мастер-свитчи `tflow_presence` / `tflow_follow` /
`tflow_dump` = false.

## Что сделано (работает)

Presence-heatmap TrafficFlow для EPIBTX/EPIBTX_LNS:
- Поле присутствия агентов `presence_[cell]` (затухание ×`tflow_presence_decay`/тик, diamond-разлёт
  радиуса `tflow_presence_radius` с `falloff`), наполняется каждый boundary из позиций агентов.
- Per-agent A* сквозь поле → guide-путь к цели, огибающий скопления
  (`traffic_flow.cpp::compute_presence` / `compute_one_path`, ветка `use_presence_source_`).
- EPIBTX следует: reward `dist -= λ·alignment` + penalty `dist += λ·off_path`
  (`epibtx_score.cpp`, снимок фонового `EpibtxTrafficFlowService`).
- **Параллель + staleness-rolling:** пул тёплых A*-скретчей + `launch_threads(tflow_presence_threads)`,
  агенты сортируются по тику последнего обновления, перестраиваются самые старые «сколько успеет за
  TL» (`tflow_presence_rebuild_cap=0` = только по deadline). На rand-1500: интервал пересчёта снимка
  36→3 тика.
- Дамп для визуализации: `out.json["guidePaths"]` (≤10 клеток/агент) + `out.json["trafficFlow"]` (всё
  поле) + виджеты во `scripts/viewer.html` (клик по агенту → cyan-русло; чекбокс TrafficFlow).
  Гейт `LORR_TFLOW_DUMP`; дамп по ЗАЗОРУ тиков (устойчив к delay-сдвигам boundary'ев).

Замеры: rand follow-rate on_guide ~80% / follow ~50% (reward λ=2). **orz A/B: 8080 vs 7905 baseline =
+2.2%** (1-run, orz-шум 1–3% → нужен 2-й прогон для уверенности).

## Что НЕ доведено (открытые проблемы — цель задачи)

1. **Русло уходит вбок от реально нормального пути.** Найденный и исправленный корень: A* брал
   `graph.get_weight` (GG-стоимость потока) как основную стоимость ребра при HM-эвристике в
   ходах-клетках → минимизировал GG-поток, а не расстояние → русло текло по GG (часто ОТ цели).
   Фикс — стоимость ребра = 1 ход + `tflow_presence_weight·presence` (согласовано с HM). НО остаётся:
   - **Цель tflow (`robots[r].target`), похоже, не всегда текущая цель агента.** Диагностика на orz
     (агент 1418): дампнутая цель tflow оказалась (113,863) — далеко и не совпадала с waypoint'ами
     задачи агента. Русло К ЭТОЙ цели идёт корректно (BFS-дист падает), но если цель устаревшая/не та —
     русло «правильно» ведёт не туда. **Проверить:** дампить `robots[r].target` vs фактический
     current goal (pickup/delivery) агента; если расходятся — чинить публикацию цели в
     `maybe_publish_epibtx_tflow_follow` (брать актуальный target на момент boundary, не stale roll).
   - **`tflow_presence_weight` тюнинг.** Дефолт 0.2 (с base=1). Слишком высокий → переизбыточный обход
     congestion (детур вбок); слишком низкий → чистый HM-кратчайший без обхода. Свип {0, 0.05, 0.2, 0.5}
     на orz/fulfill + проверка goal-directedness (walls-BFS вдоль русла к ЦЕЛИ TFLOW должна убывать).
   - Дамп режет русло до 10 клеток — изгибы HM вокруг стен за окном не видны; при отладке дампить
     полный prefix (сделать длину настраиваемой, сейчас хардкод 10 в `record`-вызове).

2. **Агент не очень следует за руслом.** Следование мягкое (reward λ — намеренный лёгкий толчок).
   - Свип `tflow_reward_lambda` / `tflow_penalty_lambda` / `tflow_free_radius` на orz; проверить
     `tflow_follow_trace` (follow%), реально ли reward флипает op-ordering.
   - Рассмотреть потребление через `get_dist_via_path` (ribbon-distance, как DefaultPlanner
     get_dist_2_path) вместо аддитивного alignment — сильнее тянет на русло (см. `tflow_guide_mode=1`).
   - Проверить, что follow не избыточен с GG (история: на fulfill+GG follow нейтрален — GG уже даёт
     flow). presence-источник ≠ GG (динамика), но на orz это ещё не изолировано.

## Ключи / где смотреть

- Флаги: `LORR_EPIBTX_TFLOW_FOLLOW`, `LORR_EPIBTX_TFLOW_PRESENCE`,
  `LORR_EPIBTX_TFLOW_PRESENCE_{WEIGHT,DECAY,RADIUS,FALLOFF,DEPOSIT,THREADS,REBUILD_CAP}`,
  `LORR_EPIBTX_TFLOW_REWARD_LAMBDA`, `LORR_MSEPIBTX_TFLOW_PREFIX`,
  `LORR_TFLOW_DUMP{,_EVERY,_FIELD,_FIELD_EVERY}`.
- Код: `solution/src/planner/traffic_flow/{traffic_flow,epibtx_tflow_service,guide_path_log}.{hpp,cpp}`,
  потребление — `solution/src/planner/epibtx/epibtx_score.cpp`, публикация —
  `solution/src/executor/async_step_planner.cpp::maybe_publish_epibtx_tflow_follow` (зовётся и из
  `executor_dispatch.cpp::run_micro_solver` для SYNC_STEP).
- Виз: `src/heatmap.cpp::append_guide_paths` (пишет guidePaths/trafficFlow), `scripts/viewer.html`.
- Виз-прогон orz (пример): `--env-sweep LORR_EPIBTX_TFLOW_FOLLOW=1 --env-sweep
  LORR_EPIBTX_TFLOW_PRESENCE=1 --env-sweep LORR_TFLOW_DUMP=1 --env-sweep LORR_TFLOW_DUMP_EVERY=3
  --env-sweep LORR_TFLOW_DUMP_FIELD_EVERY=99` → `scripts/view.sh logs/out/out_orz_*.json`.
