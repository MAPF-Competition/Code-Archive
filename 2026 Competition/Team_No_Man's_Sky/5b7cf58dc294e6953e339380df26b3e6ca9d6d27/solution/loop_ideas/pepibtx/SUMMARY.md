# PEPIBTX — синтез идей (фаза «Идеи», 5 агентов)

Цель: **PEPIBTX** = параллельная (многопоточная) версия planner **plain EPIBTX** (не LNS) — за тот же per-tick plan-budget получить больше throughput (`numTaskFinished`).

Линзы: [A solve-внутренности](A_solve_internals.md) · [B prior-art](B_prior_art.md) · [C кластеры](C_cluster_partition.md) · [D кооперативная рекурсия](D_cooperative_recursion.md) · [E портфель по-умному](E_portfolio_done_right.md).

---

## Главный вывод (на нём сходятся A, B, E)

**`EPIBTX::solve()` ([epibtx_solve.cpp:19](../../src/planner/epibtx/epibtx_solve.cpp)) — ОДИН детерминированный greedy-проход**, не рандомизированный и почти не тратящий бюджет (solve_ms≈0 на малых картах). Следствия:
- **Наивный портфель best-of-N бесполезен И вреден.** N идентичных EPIBTX дают ОДИН И ТОТ ЖЕ ответ (нет источника разнообразия). А на больших картах N полных копий состояния делят RAM/LLC → дилюция (подтверждённый негатив #45: portfolio 9.249 < single LNS 9.526; fulfill-C 8306 vs 13188; на iron N копий = OOM).
- **«Больше бюджета = лучше» (как у LNS) к plain EPIBTX не применимо.** Параллелизм должен давать либо **разнообразие** (разные priority-порядки/seed), либо **декомпозицию** (делить агентов/карту), либо **кооперацию** (потоки улучшают ОДНО общее состояние).
- **Валидировать только по lifelong `numTaskFinished`.** One-step `get_score()` геймабелен (даёт ОБРАТНЫЙ вердикт на snapshot-стенде, +13.9% за счёт sacrificial-ходов) и немонотонен с finished.

## Thread-safety (из A)
- **Шарить НЕЛЬЗЯ (per-worker копия / непересекающийся регион):** `used_pos`/`used_edge`, `desires`, `cur_score`, `visited*` — push-chain в `build_impl` ([epibtx_build.cpp:135+](../../src/planner/epibtx/epibtx_build.cpp)) мутирует слоты произвольных агентов.
- **Budget-гейт в КАЖДОМ потоке** (`get_now() >= end_time`, epibtx_build.cpp:136) — урок MT-краша на fulfill-B (выход за budget → dead-tick overflow → SIGSEGV).
- **Шарить можно read-only:** `smart_dist_dp`, `robot_desires`, граф, HM — RO весь solve (3-arg shared ctor уже это делает); init этих структур уже потоковый (disjoint по r).
- **Память:** `used_pos` = размер всей карты → N копий = OOM на iron. Декомпозиция/shared-state это лечат, портфель — нет.

## Готовая переиспользуемая инфра (из B, D, E)
- `launch_threads` ([utils/tools.hpp:12](../../src/utils/tools.hpp)) — fork-join примитив, `config.threads`.
- **`PEPIBTX_LNS2::solve_mt()` ([pepibtx_lns2.cpp:609](../../src/planner/pepibtx/pepibtx_lns2.cpp)) — боевой кооперативный shared-state MT-слой** (НЕ портфель): master строит baseline один раз, K воркеров улучшают ОДНО общее состояние через `ChainOverlay` (copy-on-touch, без полных копий → iron-safe), CAS-claim `agent_claims_`, validated commit под mutex, `verify_consistency()` гард «не родить невалидный план», budget-гейт воркеров. **Worker `try_build_chain` делает single-agent push-chain (EPIBTX-семантика), а master зовёт plain `EPIBTX::solve()` — то есть ~100% инфры переиспользуется для plain PEPIBTX.**
- Подключение нового типа: `epibtx_persistent_round` ([planner_dispatch.cpp:855](../../src/planner/planner_dispatch.cpp)) + switch + `planner_is_epibt_family()` ([shared_env_bridge.cpp:293](../../src/bridge/shared_env_bridge.cpp)). Иначе **0 finished**.
- Декомпозиция уже есть, но LNS-only и мёртвая на флагмане: `run_decomp` ([pepibtx_lns.cpp:134](../../src/planner/pepibtx/pepibtx_lns.cpp)).

---

## Ранжированное меню подходов

### ★ 1. Кооперативный shared-state MT (РЕКОМЕНДАЦИЯ начать) — стоимость **S**
Перенести `solve_mt` на plain EPIBTX: master = plain `EPIBTX::solve()` baseline, K воркеров кооперативно улучшают одно общее состояние push-chain'ом с **диверсифицированными priority-порядками** (разные регионы/seed на воркер). Compute **складывается**, не дублируется → прямо бьёт дилюцию #45; ChainOverlay → iron-safe по RAM; переиспользует верифицированный sync-слой (`verify_consistency` исключает невалидные планы). Реализация: `PlannerType::PEPIBTX : public EPIBTX`, default-off, в `planner_is_epibt_family()` И в adaptive-budget гейте `async_step_lns_enabled_here()` (иначе MT-краш). **Риск:** contention на commit-mutex + высокий `commits_failed`, если воркеры слабо диверсифицированы (близкие порядки лезут в одни слоты) → митигация: пространственное разделение порядков по регионам + мониторинг `LORR_PEPIBTX_LNS2_STATS`.

### 2. Кластеры / декомпозиция (split задачи, не дублирование) — стоимость **M**
Разбить агентов на кластеры по conflict-графу (лучшая схема из C — по **пересечению op-путей** `robot_desires`, линейно O(N·depth), а не O(N²) по позициям), каждый кластер → свой `EPIBTX::solve()` в потоке, склейка конкатенацией. Семантически точно (push-chain не пересекает границу > depth) → нет гонок, детерминизм. **Главный риск корректности:** EPIBTX резервирует 6 перпендикулярных directed-edge плеч на FORWARD ([epibtx_build.cpp:44](../../src/planner/epibtx/epibtx_build.cpp)) — партиция только по вершинам → edge-плечи на границах кластеров пересекутся → Invalid Actions; обязателен double-claim verify склейки. **Честный приор (из C):** ниша узкая — плотные карты (fulfill/iron/tunnel) вырождаются в 1 кластер; разреженные plain-EPIBTX и так укладывается в budget. Может закрыться как «корректно, но не окупается».

### 3. Кооперативный multipass / speculative (из D) — стоимость **M/L**
(a) K воркеров гоняют полный sweep с разными priority-порядками поверх общего incumbent, коммитят только улучшающие ходы; (b) параллельная рекурсия на ветвлениях build с beam-width + work-stealing (риск экспоненты — только усечённый вариант); (c) speculative-потоки переставляют «застрявшие» подгруппы и предлагают патч, принимаемый если улучшает objective (переиспользует `try_cluster_destroy`). Сильно пересекается с #1 (a — это и есть диверсификация воркеров #1).

### ✗ 4. Наивный портфель best-of-N — ОТКЛОН�ёН
Известный негатив #45 (дилюция) + для детерминированного plain EPIBTX даёт идентичный ответ. Не делать.

---

## Рекомендация
**Начать с #1** (кооперативный shared-state MT поверх готового `solve_mt`): минимальная стоимость (S), переиспользует верифицированную инфру, iron-safe, прямо отвечает на «параллельный EPIBTX», by-design бьёт оба известных негатива (дилюция #45 + MT-краш через budget-гейт). Источник разнообразия для воркеров (#3a) — встроить сразу, иначе compute впустую. #2 (кластеры) — как второй эксперимент, если #1 упрётся в contention; держать как отдельный default-off режим.

**Критерий «брать или нет»:** только lifelong `numTaskFinished` по всем картам, дельта вне between-run шума (~2.5%); внутренний tie-break — число arrival'ов (`obj_arrive`), не one-step score.
