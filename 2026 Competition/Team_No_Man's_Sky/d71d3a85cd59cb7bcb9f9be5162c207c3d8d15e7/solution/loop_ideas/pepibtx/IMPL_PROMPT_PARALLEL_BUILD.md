# PEPIBTX редизайн — параллельная ПОСТРОЙКА + LNS-улучшение (исполнительный промпт)

Это бриф для агента-кодера. Контекст: Фаза 1 (кластеры) — провал (−53…−75% на fulfill,
см. [phase1_results.md](phase1_results.md)); Фаза 2 (кооперативный shared-state MT,
`PEPIBTX2`) — рабочая архитектура (+16-17% над plain EPIBTX, ≈ EPIBTX_LNS), но её мастер
строит baseline ОДНОПОТОЧНО (`EPIBTX::solve()`), а воркеры крутятся до таймера
([phase2_results.md](phase2_results.md)). Цель редизайна — распараллелить саму постройку,
чисто разделить «построить» и «улучшать», и убрать мёртвый кластерный код.

Архитектура движка (читать ОБЯЗАТЕЛЬНО перед стартом):
[pepibtx_lns2.cpp](../../src/planner/pepibtx/pepibtx_lns2.cpp) — `solve_mt()` (:609),
`worker_loop_mt` (:507, цикл `while get_now()<end_time` берёт случайного агента),
`run_chain`/`try_build_chain` (single-agent push-chain destroy+repair, :442/:360),
`ChainOverlay` copy-on-touch (:80), `try_claim_agent` CAS (:333), `commit_chain`
validated-под-mutex (:471). Это и есть многопоточный слой, который переиспользуем.

---

## Жёсткие правила (НЕ нарушать)
- **Сборка/прогон/проверка компиляции — ТОЛЬКО `./scripts/run_remote.sh`.** Локальный билд запрещён.
- **Метрика — только lifelong `numTaskFinished`** по всем тестовым картам, дельта вне
  between-run шума (dense ~2.5%, fulfill 1-run ~1-3%). One-step `get_score()` НЕ критерий.
  Перед бенчем — показать команду; после — строка в `BENCHMARK_BASELINES.md` + разбор в
  `readme/planners/results.md` + архив `bench_results/<run>/`.
- **Threading по карте (для MT-планеров нужен `--threads > 1`, иначе K=1 → fallback и
  параллелизм воркеров НЕ тестируется):** dense → `--parallel 16 --threads 4`; fulfill →
  `--parallel 4 --threads 16`. РАЗНЫМИ командами (не смешивать). `--build-jobs 64`.
  Реальный pDelay (НЕ `--delay disable`). Всегда 10000 тиков.
- **`end_time` остаётся ЖЁСТКИМ потолком безопасности.** Деттерминированный стоп по
  сходимости — это НОРМАЛЬНЫЙ выход, но если постройка не сошлась до `end_time` — обязан
  всё равно остановиться и отдать что построено. Урок MT-краша на fulfill-B: выход за
  budget → dead-tick overflow → SIGSEGV. Бюджет-гейт (`get_now() >= end_time`) в КАЖДОМ
  воркер-цикле обязателен. Новый тип обязан быть в `planner_is_epibt_family()`
  ([shared_env_bridge.cpp:293](../../src/bridge/shared_env_bridge.cpp)) И в
  `async_step_lns_enabled_here()` ([executor_dispatch.cpp:2153](../../src/executor/executor_dispatch.cpp)),
  иначе 0 finished / краш.
- **Корректность:** после постройки/улучшения ноль double-claim по pos И edge
  (`verify_consistency`, [pepibtx_lns2.cpp:567](../../src/planner/pepibtx/pepibtx_lns2.cpp))
  — гонять с `LORR_PEPIBTX_LNS2_VERIFY=1` на dense/fulfill, mismatch обязан быть 0.
- **Reversible / default-off** там, где это новый knob. Флагман `EPIBTX`/`EPIBTX_LNS` не
  трогаем (байт-в-байт). Не трогать unmodifiable-файлы (`default_planner/*`,
  `src/Executor.cpp`, `inc/SharedEnv.h`).

---

## Задача 1 — PEPIBTX: МНОГОПОТОЧНАЯ постройка, стоп по СХОДИМОСТИ (не по таймеру)

**Сейчас (`PEPIBTX2`):** `solve_mt` делает `EPIBTX::solve()` ОДНОПОТОЧНО (мастер, :625),
затем K воркеров крутятся `while get_now()<end_time`. Требование: **убрать однопоточный
`EPIBTX::solve()` полностью**; строить план K потоками; останавливаться, когда план
**ПОСТРОЕН** (сошёлся), а не когда истёк таймер.

**Что остаётся однопоточным (это НЕ «solve», это дешёвый init — оставить):** ctor/`clear()`
кладёт seed: `init_smart_dist_dp`/`init_robot_desires` (уже параллельны по агентам,
[epibtx.cpp:1284/1349](../../src/planner/epibtx/epibtx.cpp)) + `init_seed_desires`
(:965, O(N), размещает forced/in-primitive агентов + WAIT-seed свободным, бесконфликтно).
**Параллелить надо именно build-цикл `EPIBTX::solve()`** — его и заменяем.

**Дизайн (рекомендуемый — переиспользует готовый MT-слой):**
1. В `solve_mt` НЕ звать `EPIBTX::solve()`. Указатели shared-состояния (`shared_used_pos_`
   и т.п.) навести на SEED-состояние сразу после `clear()` (forced размещены,
   свободные = WAIT).
2. Воркеры строят кооперативно тем же `run_chain`/push-chain (overlay + claim + validated
   commit), НО вместо бесконечного `while<end_time` со случайным агентом — **раундами по
   priority-порядку** (`order`): общий atomic-индекс раздаёт агентов воркерам; каждый
   воркер пуллит следующего, делает `run_chain`. **Раунд = один проход по всем
   не-disable/не-skipped агентам.**
3. **Стоп по сходимости:** после полного раунда, в котором суммарно по всем воркерам было
   **0 коммитов** (fixpoint — никого больше не улучшить) → СТОП. Это и есть
   «детерминированный момент, когда решение построено» (условие state-based, а не по часам).
   `end_time` — только safety-cap (если не сошлось — стоп и отдать построенное).
4. Деттерминизм: MT по своей природе недетерминирован run-to-run (порядок воркеров) →
   итоговый план может отличаться побитово. Требование «детерминированный момент» трактуем
   как ДЕТЕРМИНИРОВАННОЕ УСЛОВИЕ ОСТАНОВА (сходимость плана), не bit-identical план. Это
   явно зафиксировать в комментарии/PR (не выдавать MT за детерминированный солвер).

**Альтернатива (если raunds-сходимость даёт плохое качество):** parallel-PIBT волнами —
агенты priority-уровнями, внутри уровня пространственно-непересекающиеся размещаются
параллельно. Сложнее, ближе к детерминизму. Держать как план Б.

**Ожидание по качеству (честно):** bare-PEPIBTX (только постройка) ≈ plain `EPIBTX`
(одна жадная постройка, просто параллельная) — он НЕ обязан бить EPIBTX, он база для
PEPIBTX_LNS. Если параллельная постройка заметно ХУЖЕ однопоточного `EPIBTX::solve()`
(порядок в жадности важен) — это находка, замерить и решить (raunds vs волны).

---

## Задача 2 — PEPIBTX_LNS: PEPIBTX (постройка) → потом MT-LNS до таймера

`PEPIBTX_LNS` = сначала PEPIBTX-постройка (Задача 1, стоп по сходимости), ЗАТЕМ — оставшийся
бюджет до `end_time` те же K воркеров продолжают `run_chain`-улучшения (LNS-фаза, случайный/
любой агент, как текущий `worker_loop_mt`). Чисто: **фаза 1 «построить» (детерминированный
стоп) + фаза 2 «улучшать» (timer-bound).** Это даёт +16-17% над plain (как текущий PEPIBTX2).
Реализация: один движок, две фазы; флаг `do_lns_phase` (PEPIBTX=false, PEPIBTX_LNS=true).

---

## Задача 3 — удалить кластеры + переименовать (консистентность имён)

**Удалить (кластеры — доказанный провал):**
- `PlannerType::PEPIBTX` (Фаза 1) + [epibtx_cluster.cpp](../../src/planner/epibtx/epibtx_cluster.cpp)
  + `EPIBTX::solve_clustered()` ([epibtx.hpp](../../src/planner/epibtx/epibtx.hpp)) +
  флаги `suppress_xtick_epilogue_` (если больше нигде не нужны) +
  `config.planner.epibtx.pepibtx_cluster_max_agents` + env `LORR_PEPIBTX_CLUSTER_MAX_AGENTS`.
- `PlannerType::PEPIBTX_LNS` (старый decomp/portfolio) + [pepibtx_lns.cpp](../../src/planner/pepibtx/pepibtx_lns.cpp)
  (`run_decomp`/`build_components`) + [pepibtx_lns_decomp.{cpp,hpp}](../../src/planner/pepibtx/pepibtx_lns_decomp.cpp)
  + env `LORR_STRAPLE_PEPIBTX_LNS_DECOMP*`. (Это и есть «кластеры» в LNS-обёртке.)

**Переименовать (убрать «2»):**
- `PlannerType::PEPIBTX2` → `PEPIBTX` (новый смысл из Задачи 1).
- ввести `PlannerType::PEPIBTX_LNS` (Задача 2). C++-движок сейчас — класс `PEPIBTX_LNS2`
  ([pepibtx_lns2.hpp](../../src/planner/pepibtx/pepibtx_lns2.hpp)); он же persistent-солвер в
  `epibtx_persistent_round`. **Решение оставить кодеру:** либо переименовать класс
  `PEPIBTX_LNS2`→`PEPIBTX_MT` (движок), либо оставить класс, убрав только enum-значение
  `PlannerType::PEPIBTX_LNS2`. Главное — ОДИН движок, режимы construct-only / construct+lns.
- **Тронуть ВСЕ точки подключения** (иначе 0 finished / FAILED_ASSERT): enum
  [info.hpp](../../src/environment/info.hpp) + строковые карты [info.cpp](../../src/environment/info.cpp)
  (массив `planner_type_to_string` ПОЗИЦИОННЫЙ — порядок = enum) + `planner_is_epibt_family`
  + `async_step_lns_enabled_here` + `epibtx_persistent_round` switch + `planners::*` классы +
  `get_planner` + `make_planner` ([planner_dispatch.cpp](../../src/planner/planner_dispatch.cpp))
  + whitelist `ALL_PLANNERS`/`EPIBT_FAMILY_PLANNERS` в [benchmark.py](../../../scripts/benchmark.py)
  (иначе argparse отвергнет имя ДО сборки).
- **region-diversity (`pepibtx2_region_diversity`) — выпилить:** доказанный негатив
  (phase2_results.md), не тащить в новый PEPIBTX.

---

## Задача 4 — тест + качественное сравнение

Карты: **dense** (`--parallel 16 --threads 4` — MT-планерам нужен threads>1) и
**fulfill-A, fulfill-B** (`--parallel 4 --threads 16`), 10000 тиков, реальный pDelay,
разными командами. Свип: `--planners EPIBTX
EPIBTX_LNS PEPIBTX PEPIBTX_LNS` (4 типа в одном свипе по каждой группе карт). 2 прогона на
конфиг для оценки шума (правило: не 3-run median, 2 прогона + явный разброс).

**Что показать пользователю (таблица finished по картам):**
- PEPIBTX vs EPIBTX (parity постройки? параллельная постройка не должна сильно проседать).
- PEPIBTX_LNS vs EPIBTX_LNS (главное: бьёт ли кооперативный MT single-thread LNS — на dense
  ОЖИДАЕМ выигрыш, т.к. dense меньше упирается в общий budget/quality-потолок, чем fulfill).
- Дельты % + честный вердикт (вне шума / в шуме / регресс) per карта.
- `LORR_PEPIBTX_LNS2_STATS=1` диагностика: iterations / commits_ok / commits_failed /
  raunds-до-сходимости — для объяснения ПОЧЕМУ (особенно где MT бьёт/не бьёт LNS).

**Acceptance:** PEPIBTX_LNS ≥ EPIBTX_LNS вне шума хотя бы на dense (ниша MT — там, где
single-thread LNS не успевает свипнуть; fulfill оба упёрлись в общий потолок — там допустим
паритет). Если PEPIBTX_LNS нигде не бьёт EPIBTX_LNS — зафиксировать негативом с разбором по
данным (что именно лимитирует: commit-contention / потолок / постройка).

---

## Чеклист сдачи
- [ ] PEPIBTX: MT-постройка raundами, стоп по сходимости (0 коммитов за раунд), `end_time`
      только safety-cap; `EPIBTX::solve()` однопоточно НЕ вызывается.
- [ ] PEPIBTX_LNS: PEPIBTX-постройка → MT-LNS до таймера (флаг фазы).
- [ ] Удалены: кластерный PEPIBTX (+epibtx_cluster.cpp, solve_clustered, cluster_max_agents),
      decomp PEPIBTX_LNS (+pepibtx_lns.cpp, pepibtx_lns_decomp.*), region-diversity.
- [ ] Переименование во ВСЕХ точках (enum/строки/family-gate/async-gate/диспатч/фабрики/
      benchmark.py); enum-порядок = строковый массив.
- [ ] Компиляция через run_remote (rc=0); `verify`=0 double-claim на dense/fulfill.
- [ ] Бенч dense + fulfill-A/B (10k, правильный threading, 2-run), таблица vs EPIBTX/EPIBTX_LNS.
- [ ] Записи: `BENCHMARK_BASELINES.md` + `readme/planners/results.md` + `bench_results/<run>/`;
      ветка `planning-N/...` + PR с тегом статуса.
