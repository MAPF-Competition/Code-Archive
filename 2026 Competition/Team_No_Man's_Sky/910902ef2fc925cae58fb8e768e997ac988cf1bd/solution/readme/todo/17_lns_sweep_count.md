# LNS: свипов катастрофически мало (orz ~20→3) — ускорить и прунить рекурсию

## Проблема (юзер + замер)
- LNS-свипов очень мало: на orz solve стартует с ~20 свипов и деградирует до ~3 — LNS
  физически не успевает улучшать решение.
- Как следствие на orz EPIBTX_LNS **хуже** EPIBTX во всех 6 конфигурациях mode × guidance:
  лучшие 5333 (LNS) vs 6307 (EPIBTX) = −15% (таблица —
  [18_orz_vein_guidance.md](18_orz_vein_guidance.md)). Тот же знак, что fulfill-A
  (память [[project_epibtx_lns_sync_step_fulfill]]: −7.9%; вред = не только «не успел», но и
  раскоординация при частичных перестройках).

## Что есть по коду
- Свип = одна итерация `while (!skip_loop && get_now() < end_time)`
  ([`epibtx_lns/epibtx_lns.cpp:499-522`](../../src/planner/epibtx_lns/epibtx_lns.cpp)):
  shuffle порядка + полный проход агентов с `try_build(r)` (`:192-299`, рекурсия в блокеров
  `:255`); счётчики `lns_sweeps_`/`lns_sweeps_accepted_` (`:510-512`) → CSV через
  [`executor/epibtx_series.hpp:36-38`](../../src/executor/epibtx_series.hpp)
  (sweeps / sweeps_accepted / recursion). Best-incumbent (`:489-527`) и `skip_loop` (`:39`) —
  env-гейты.
- Стоимость свипа = Σ `try_build`: `get_used` на каждую кандидат-операцию
  ([`epibtx/epibtx.cpp:382`](../../src/planner/epibtx/epibtx.cpp), ~56% hot-path — см.
  [04](04_epibtx_lns_speedup.md)) + `add_path`/`remove_path` (`:483`/`:561`); пересборок
  reservation-структур per-sweep нет (инкрементально), но push-цепи не ограничены.
- Spatial-cluster destroy — default-off (`epibtx_lns.cpp:313`).
- **Per-agent статистики через свипы НЕТ** (проверено): `visited_counter++` на каждый свип
  (`:455`) сбрасывает знание, fail-счётчиков/табу не существует.

## Что делать
**A) Диагностика формы декея.** Сейчас видны только суммы за solve; добавить per-sweep
разбивку (время свипа, recursion, accepted) в series — понять, свипы *дорожают* (растут
push-цепи: первые свипы чинят дешёвое, хвост — тяжёлые агенты) или их мало из-за фикс-цены
до LNS (baseline + pre-solve, это [04](04_epibtx_lns_speedup.md)).

**B) Сокращать работу свипа** (микро-ускорение примитивов закрыто негативом: SIMD/prefetch —
[01](01_what_to_try.md), occ-bitset — память [[project_epibtx_lns_speedup_occ_gate]]):
- **dirty-set:** перепробовать в свипе только агентов, чья окрестность изменилась с прошлого
  свипа (touch-биты из `add_path`/`remove_path` соседей); полный проход — раз в K свипов.
- **fail-статистика через свипы** («аккумулировать статистику рекурсий» из формулировки
  юзера): `failure_count[r]` / `last_fail_sweep[r]`; агент, стабильно FAILED с тем же блокером
  при нетронутой окрестности, — скип с нарастающим tabu-tenure.
- **прунинг ветвей рекурсии:** кэш «(r, desired) упёрся в блокера B; B с тех пор не менялся» →
  срезать ветку без get_used-прохода. Инвалидация — по touch B.

**C) Бюджет на цепи.** Если A покажет, что хвостовые свипы съедаются сверхдлинными
push-цепями — ограничить recursion budget на свип (адаптивно, default-off).

**D) Связка с метрикой.** Если `sweeps_accepted/sweeps` низкий — свипы «пустые» не из-за
скорости, а из-за accept-гейта/objective; это территория
[12_lns_objective_metric.md](12_lns_objective_metric.md), не этой задачи.

## Тест-протокол
- Быстрые итерации — snapshot-replay стенд (память [[project_epibtx_lns_improvement_campaign]]),
  подтверждение — lifelong: orz `--parallel 1 --threads 16` (серийно), fulfill-A/B
  `--parallel 4 --threads 16`, малые `--parallel 64 --threads 1`, 10k тиков.
- Корректность: прунинг/скип не должен менять семантику принятых решений — только пропускать
  заведомо провальные попытки; контроль по finished и accepted-rate vs
  [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md).
- Цель: рост числа свипов × accepted-rate → `EPIBTX_LNS ≥ EPIBTX` на orz и fulfill-A
  (совместно с [04](04_epibtx_lns_speedup.md)).
