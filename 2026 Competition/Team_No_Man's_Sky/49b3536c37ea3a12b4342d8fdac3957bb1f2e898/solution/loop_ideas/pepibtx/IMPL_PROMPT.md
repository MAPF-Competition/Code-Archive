# PEPIBTX — промпт на имплементацию (Фаза 1: кластеры → Фаза 2: shared-state MT)

Это исполняемый бриф для агента-кодера. Контекст и обоснование — в [SUMMARY.md](SUMMARY.md) и линзах [A](A_solve_internals.md)/[B](B_prior_art.md)/[C](C_cluster_partition.md)/[D](D_cooperative_recursion.md)/[E](E_portfolio_done_right.md). Цель — параллельный planner на базе **plain EPIBTX** (не LNS), повышающий `numTaskFinished` в рамках per-tick plan-budget.

Делаем В ДВА захода: **Фаза 1 = PEPIBTX (кластеры)** → тест → **Фаза 2 = PEPIBTX2 (shared-state MT)**. Каждая фаза — отдельная ветка/PR.

---

## Жёсткие правила (соблюдать на обеих фазах)

- **Сборка/прогон/проверка компиляции — ТОЛЬКО через `./scripts/run_remote.sh`.** Локальный `cmake`/`make`/бинарники запрещены.
- **Новый `PlannerType` ОБЯЗАН попасть в `planner_is_epibt_family()`** ([src/bridge/shared_env_bridge.cpp:293](../../src/bridge/shared_env_bridge.cpp)) и быть подключён в диспатче (`epibtx_persistent_round`, [src/planner/planner_dispatch.cpp:855](../../src/planner/planner_dispatch.cpp), switch ~:889, dispatch ~:1408/1750). Иначе **0 finished**.
- **Default-off / reversible.** Старый `EPIBTX` не трогаем (byte-identical при дефолтах). PEPIBTX включается только через `planner.type`. Все параметры — runtime через `config.hpp`+env по образцу существующих `LORR_EPIBTX_*` (НЕ новые `-DLORR_*`).
- **Budget-гейт в КАЖДОМ потоке** (`get_now() >= end_time`, [epibtx_build.cpp:136](../../src/planner/epibtx/epibtx_build.cpp)). Урок MT-краша на fulfill-B: выход за budget → dead-tick overflow → SIGSEGV. Новый тип также обязан попасть в adaptive-budget гейт `async_step_lns_enabled_here()` (см. [B_prior_art.md](B_prior_art.md)).
- **Метрика — только lifelong `numTaskFinished`** по всем картам, дельта вне between-run шума (~2.5%, fulfill 1-run ~1-3%). One-step `get_score()` НЕ использовать как критерий (геймабелен, даёт обратный вердикт). Внутренний tie-break — число arrival'ов (`obj_arrive`).
- **Threading при бенче по размеру карты:** fulfill — крупные → `--parallel 4 --threads 16`. `config.threads` внутри планера = бюджет потоков на кластеры; не оверсабскрайбить (planner threads × bench parallel ≤ ядра). Сборка не в 1 поток: `--build-jobs 64`.
- **MT не должна порождать невалидные планы** (data race → Invalid Actions/Schedules на eval). После merge — debug-verify (порт `verify_consistency`, [pepibtx_lns2.cpp:567](../../src/planner/pepibtx/pepibtx_lns2.cpp)): ноль double-claim по pos И edge.
- Перед бенчем — показать команду; после — записать строку в `BENCHMARK_BASELINES.md` и разбор в `readme/planners/results.md`.

---

## Фаза 1 — PEPIBTX (кластеры с cap на размер)

### Идея (от пользователя)
Разбить агентов на **кластеры с ограничением на число агентов в кластере** — параметр конфига, напр. `cluster_max_agents = 200`. Каждый кластер решается независимым `EPIBTX::solve()` в своём потоке. **Корректность на произвольном разрезе достигается удалением операций, вылезающих в чужие кластеры:** у агента маскируются (удаляются из набора кандидатов) все операции, чьи резервации/push-chain затрагивают клетки/агентов другого кластера. Итог склеивается конкатенацией desires.

> ⚠ Отличие от существующего `run_decomp` ([pepibtx_lns.cpp:134](../../src/planner/pepibtx/pepibtx_lns.cpp), [pepibtx_lns_decomp.cpp](../../src/planner/pepibtx/pepibtx_lns_decomp.cpp)): тот делит по **связности** (Manhattan ≤ depth+2), и корректность держится на пороге — кластеры конфликт-изолированы by construction. Здесь разрез **произвольный (по cap)** → кластеры НЕ изолированы → cross-cluster операции ОБЯЗАТЕЛЬНО удалять (это и есть механизм корректности, ценой потери части опций у boundary-агентов).

### Что реализовать
1. **`PlannerType::PEPIBTX : public EPIBTX`** (новый тип; default-off; в `planner_is_epibt_family()`; подключить в `planner_dispatch.cpp` по образцу подключения EPIBTX/PEPIBTX_LNS2). Переопределяет только верхнеуровневый `solve()` — кластеризация + параллельный прогон + merge; внутри каждого кластера зовётся штатный `EPIBTX::solve()` на срезе агентов.
2. **Кластеризация с cap.** Алгоритм:
   - Базис — conflict-граф связности (как `build_components`, но рекомендуется по **пересечению op-путей** `robot_desires`, линейно O(N·depth), а не O(N²) по позициям — см. [C_cluster_partition.md](C_cluster_partition.md), идея C).
   - Компоненты ≤ `cluster_max_agents` → готовый кластер. Компоненту > cap (типичный fulfill — почти всё один компонент) **доразбить на под-кластеры ≤ cap**, группируя ПРОСТРАНСТВЕННО-СМЕЖНЫХ агентов (сортировка по пространственному ключу — row-major/Morton по позиции — и нарезка чанками ≤ cap), чтобы минимизировать число boundary-операций (меньше потерь качества).
   - Деградация: если получается ≤1 кластер — звать обычный `EPIBTX::solve()` (no-op параллелизм).
3. **Удаление cross-cluster операций.** Для агентов кластера C при build замаскировать любую кандидат-операцию, чья push-chain/резервация ([for_each_op_reservation, epibtx.cpp:166](../../src/planner/epibtx/epibtx.cpp); push-chain в [build_impl, epibtx_build.cpp:135](../../src/planner/epibtx/epibtx_build.cpp)) затрагивает клетку, занятую/целевую для агента другого кластера (или вытесняет агента не из C). Точный механизм — на усмотрение кодера, но инвариант: **после merge ни одна клетка/ребро не заклеймлены двумя кластерами** (иначе continuous-time коллизия → Invalid Actions, особенно из-за 6 перпендикулярных edge-плеч на FORWARD, [epibtx_build.cpp:44](../../src/planner/epibtx/epibtx_build.cpp); см. [C_cluster_partition.md](C_cluster_partition.md) «риск границ»).
4. **Параллельный прогон** через `launch_threads` ([src/utils/tools.hpp:12](../../src/utils/tools.hpp)), кластер → поток (round-robin `comp_idx % config.threads`), каждый со своим срезом `Robots` и своим `used_pos`/`used_edge`. Read-only шарят `smart_dist_dp`/`robot_desires`/граф/HM (3-arg shared ctor, [epibtx.hpp:456](../../src/planner/epibtx/epibtx.hpp)).
5. **Merge** desires конкатенацией + **debug-verify** double-claim (pos+edge) перед сабмитом.
6. **Config:** `pepibtx_cluster_max_agents` (env `LORR_PEPIBTX_CLUSTER_MAX_AGENTS`, default 200) по образцу существующих `LORR_EPIBTX_*` в `src/utils/config.*`.

### Память
Каждый кластер — свой `used_pos` размером всей карты ([epibtx.cpp:955](../../src/planner/epibtx/epibtx.cpp)). На fulfill (тестовые карты) приемлемо; на iron N×full-map = риск OOM (≤128GB) — для iron позже либо confined-region used_, либо N=1. На Фазе 1 целимся в fulfill, iron не тестируем.

### Тест Фазы 1
- Карты: **fulfill-A, fulfill-B**, 10000 тиков.
- Baseline: `planner.type = EPIBTX` (single, тот же конфиг) — взять из текущего флагмана/журнала.
- Прогон PEPIBTX с `cluster_max_agents` (свип 100/200/400) через `run_remote.sh`, `--parallel 4 --threads 16 --build-jobs 64`, реальный pDelay (НЕ `--delay disable`).
- **Acceptance:** PEPIBTX `numTaskFinished` ≥ single EPIBTX вне шума на fulfill-A И fulfill-B (иначе — фиксируем причину: переразбиение/потеря опций на границах/contention и закрываем негативом с разбором).
- Записать: `BENCHMARK_BASELINES.md` + `readme/planners/results.md` + строку в журнал сабмитов, если уйдёт в submit.

---

## Фаза 2 — PEPIBTX2 (кооперативный shared-state MT)

После Фазы 1. Идея #1 из [SUMMARY.md](SUMMARY.md): переиспользовать `PEPIBTX_LNS2::solve_mt()` ([pepibtx_lns2.cpp:609](../../src/planner/pepibtx/pepibtx_lns2.cpp)) — master строит baseline один раз через plain `EPIBTX::solve()`, K воркеров кооперативно улучшают ОДНО общее состояние (`ChainOverlay` copy-on-touch → без полных копий, iron-safe; CAS-claim; validated commit под mutex; `verify_consistency` гард; budget-гейт воркеров). Воркер уже делает single-agent push-chain (EPIBTX-семантика), не LNS destroy/repair → нужен новый `PlannerType::PEPIBTX2`, у которого master зовёт plain `EPIBTX::solve` вместо `EPIBTX_LNS`. Источник разнообразия воркеров (диверсифицированные priority-порядки по регионам) встроить сразу, иначе compute впустую (высокий `commits_failed`). Тест — те же fulfill-A/B + сравнение с Фазой 1.

---

## Точки кода (изучить перед стартом)
- Ядро: [epibtx_solve.cpp](../../src/planner/epibtx/epibtx_solve.cpp) (`solve()` :19, multipass :199), [epibtx_build.cpp](../../src/planner/epibtx/epibtx_build.cpp) (`build_impl` :135, edge-плечи :44), [epibtx.cpp](../../src/planner/epibtx/epibtx.cpp) (`get_used` :382, `for_each_op_reservation` :166), [epibtx.hpp](../../src/planner/epibtx/epibtx.hpp)/[epibtx_internal.hpp](../../src/planner/epibtx/epibtx_internal.hpp).
- Декомпозиция (база Фазы 1): [pepibtx_lns_decomp.cpp](../../src/planner/pepibtx/pepibtx_lns_decomp.cpp), `run_decomp`/`build_components` в [pepibtx_lns.cpp:134](../../src/planner/pepibtx/pepibtx_lns.cpp).
- Shared-state MT (база Фазы 2): [pepibtx_lns2.cpp](../../src/planner/pepibtx/pepibtx_lns2.cpp) (`solve_mt` :609, `ChainOverlay`, `verify_consistency` :567).
- Подключение типа: [planner_dispatch.cpp:855](../../src/planner/planner_dispatch.cpp), [shared_env_bridge.cpp:293](../../src/bridge/shared_env_bridge.cpp).
- Параллелизм-примитив: [utils/tools.hpp:12](../../src/utils/tools.hpp). Config: `src/utils/config.*`.

## Чеклист сдачи Фазы 1
- [ ] `PlannerType::PEPIBTX` добавлен, в `planner_is_epibt_family()` + диспатче + adaptive-budget гейте, default-off.
- [ ] Кластеризация с cap `pepibtx_cluster_max_agents` (env), пространственное доразбиение больших компонент.
- [ ] Удаление cross-cluster операций; debug double-claim verify (pos+edge) = 0 нарушений.
- [ ] Деградация в single `EPIBTX::solve()` при ≤1 кластере; byte-identical EPIBTX при дефолтах.
- [ ] Компиляция через `run_remote.sh` (rc=0).
- [ ] Бенч fulfill-A/B 10k, свип cap, vs single EPIBTX; вердикт по `numTaskFinished` вне шума.
- [ ] Записи в `BENCHMARK_BASELINES.md` + `readme/planners/results.md`; ветка+PR с тегом статуса.
