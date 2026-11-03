# PEPIBTX_ALNS: план «много потоков — одно состояние» + качество LNS-шагов

Дата: 2026-07-03. Статус: этап 2 реализован (ветка planning-33/pepibtx-alns),
идёт A/B на fulfill. Автор анализа: сессия по запросу «распараллелить
EPIBTX/EPIBTX_LNS, улучшить качество LNS».

## 0. Реализация этапа 2 (2026-07-03)

Код в `solution/src/planner/pepibtx/pepibtx_lns2.{hpp,cpp}`, всё под
`LORR_PEPIBTX_ALNS=1` (default-off → worker_loop_mt байт-в-байт прежний):
- `worker_loop_alns`: roulette-выбор оператора по адаптивным per-worker весам
  (см. «адаптация весов» ниже);
- операторы: replace (D5), gap-target (D1, gap-ранжированный список в
  `rebuild_alns_candidates` — обобщение regret-селектора), stuck-chain (D2,
  WAIT-якорь + блокеры его топ-3 op'ов через `collect_blockers_shared`),
  hotspot (D3, топ клеток congestion-EMA / фоллбэк WAIT-якорь; окно по всем
  depth), cluster (D4, окно вокруг gap-якоря);
- совместный repair `run_set_chain`: V вариантов порядка вставки
  (`LORR_PEPIBTX_ALNS_ORDERS`, default 3), вставка через `try_build_chain` с
  push-chain'ами (`suppress_consider` — accept один раз по суммарной дельте
  набора), WAIT-fallback, replay лучшего варианта, commit через общий
  validate-путь;
- лестница acceptance-температур: воркер i получает
  `accept_tol = LORR_PEPIBTX_ALNS_TOL * i/(K-1)` (i=0 strict);
  best-снапшот/restore включается при любом допускающем спуски acceptance;
- followup-каскад включён внутри ALNS всегда;
- адаптация весов: накопленный за solve ratio «закоммиченная дельта / время
  оператора» + warm-up 32 попытки + eps-greedy 10% (бинарный EMA-reward
  отвергнут по смоуку: гаснет к floor'у между редкими wrote-событиями →
  вырождался в uniform);
- ручки: `LORR_PEPIBTX_ALNS_SET_CAP` (6), `_ORDERS` (3), `_TOL` (0),
  `_HOT_RADIUS` (2), `_HOT_TOP` (64);
- диагностика: per-operator attempts/wrote_rate/delta/time в
  `EpibtxMtInfo::alns_*` → out.json `planner.active.mt_alns_<op>_*` →
  CSV-колонки в benchmark.py; LOG-дамп per-op под `LORR_PEPIBTX_LNS2_STATS`.

## 1. Диагноз (по коду и данным)

### 1.1 Почему EPIBTX однопоточен — и почему это НЕ надо ломать
Сам greedy-проход последователен по конструкции: общие таблицы резерваций
`used_pos`/`used_edge` (`epibtx.hpp:157,160`) мутируются каждым `build(r)`,
рекурсивные push-chains смещают чужих агентов, `cur_score` инкрементален,
обход — в порядке `order` (`epibtx_solve.cpp:154-168`). Параллелить сам проход
пробовали — MT-конструкция раундами: fulfill-A −8.4%, качество базы хуже серийной
(`bench_results/pepibtx_{dense,fulfill}_cap4_20260629`). Ось закрыта: строим
серийно, параллелим улучшение.

### 1.2 «Куча потоков решают одно состояние» уже существует — PEPIBTX_LNS2
`solution/src/planner/pepibtx/pepibtx_lns2.{hpp,cpp}`:
- claim агентов через CAS (`agent_claims_`), thread-local `ChainOverlay`
  (спекулятивные правки поверх shared-массивов), commit с валидацией base-значений
  под глобальным `commit_mutex_` (`pepibtx_lns2.cpp:642-697`);
- no-op цепочки (re-place в тот же op) коммитятся без мьютекса (`:653-656`);
- best-инкумбент: снапшот под mutex + restore после джойна (`:703-744`) — но
  только при `lns_anneal_tol() > 0`;
- ST-CONSTRUCT шипнут 2026-07-02 (`config.hpp:411-417`): серийная постройка
  `EPIBTX::solve_multipass()` + все K воркеров на MT-LNS. **Первый реальный плюс
  параллельного планера: fulfill-A 24078 vs EPIBTX_LNS 23351 (+3.1%), fulfill-B шум,
  dense Σ +0.18%.**

### 1.3 Где на самом деле зарыт выигрыш: потоки работают ВХОЛОСТУЮ
При дефолтном MT-LNS (selector/followup/cluster выключены) воркер берёт
**равномерно случайного агента** (`worker_loop_mt`, `pepibtx_lns2.cpp:922-925`) и
пытается re-place. На качественной ST-базе это почти всегда no-op:
noop_share ≈ 0.998 (planning-28). 16-30 потоков жгут CPU, полезной работы ~0.2%.
Параллельная инфраструктура готова — не хватает содержательных шагов.

### 1.4 Слабости качества шага (по коду)
- **Выбор жертвы**: uniform random; regret-селектор есть (`rebuild_lns_candidates`,
  `:750-771` — «агент не на лучшем op»), но default-off и бинарный (не ранжирует
  по величине потери).
- **Repair кластера — примитивный**: `run_cluster_chain` (`:804-903`) кладёт
  каждого агента first-fit greedy БЕЗ push-chain, fallback WAIT. Совместные
  перестроения, ради которых кластер и затевался, не ищутся.
- **Acceptance один на всех**: строгий (tol=0). Аннилинг только глобальным флагом.
- **Отката нет**: все успешные коммиты прилипают; глобального отбора состояний
  нет (best-snapshot гейтится tol>0).
- **Малые/random карты не budget-bound** — LNS выходит на плато задолго до
  конца бюджета → там нужны escape-механизмы, а не «больше потоков».

### 1.5 Закрытые оси (не повторять)
- Партиционирование агентов/регионов (cluster-decomposition): fulfill-A −74.9% —
  warehouse один conflict-component.
- MT-конструкция раундами: негатив (см. 1.1). `max_rounds=4` — костыль вокруг
  осцилляций feasibility-accept.
- revisit 10→20 и multi-conflict в LNS: snapshot +9.7% → lifelong −5.5%
  (fulfill budget-bound; `loop_ideas/epibtx_lns_improve/`). Snapshot-стенд как
  критерий — геймабелен, только lifelong numTaskFinished.
- Пересортировки candidate-order (EPIBTX_ASTAR, EPIBTX4) — паритет/регресс.

## 2. Идея

**PEPIBTX_ALNS**: MT-LNS фаза становится адаптивным крупно-шаговым LNS над одним
shared-инкумбентом. Потоки делают целевые destroy-repair шаги разных типов; веса
операторов адаптируются по фактической committed-дельте; часть воркеров
исследует с аннилингом; лучшие состояния фиксируются снапшотами. Уровень 2 —
несколько инкумбентов-«островов» с миграцией.

## 3. План

### Этап 1 — нулевой код: A/B уже написанных default-off ручек
Прогнать на fulfill-A/B (10k, GG ENABLE, p4 t16, 2 прогона) поверх
PEPIBTX_LNS(ST):
1. `LORR_PEPIBTX_LNS_SELECTOR=1` (+ explore period);
2. `LORR_PEPIBTX_MT_CLUSTER_PROB_INV=8|32` (+ radius/K свип узкий);
3. followup-очередь (`lns_followup_enabled`);
4. `LORR_PEPIBTX_LNS_ANNEAL_TOL` малый (включает best-snapshot/restore).
Цель: снять mt_*-статы (noop_share, committed_delta, stale_aborts) на каждом
режиме — данные для этапа 2; возможен дешёвый плюс сразу.

### Этап 2 — ядро: ALNS-операторы в worker_loop_mt
**Destroy-пул** (вместо uniform random):
- **D1 gap-target**: бакет агентов по величине потери
  `smart_dist(desires[r]) − smart_dist(best op)` (обобщение rebuild_lns_candidates
  с ранжированием; пересборка списка с cooldown — паттерн уже есть).
- **D2 stuck-chain**: агент в WAIT + его блокеры (владельцы клеток его топ-опов
  через chain_get_used) — совместный destroy множества.
- **D3 hotspot**: горячие клетки congestion-EMA (`epibtx_solve.cpp:326-350`,
  собирается при `congestion_lambda>0`) → destroy агентов, проходящих через
  клетку в окне depth.
- **D4 cluster** (есть) — с новым repair R2.
- **D5 re-place** (текущий) — остаётся как дешёвый фоновый оператор.

**Repair**:
- **R1**: текущий `try_build_chain` (push-chains в overlay).
- **R2 multi-order**: для destroy-набора K∈[2..6] перепробовать 2-4 случайных
  порядка вставки (сброс overlay между вариантами), взять лучший по дельте —
  классика MAPF-LNS (random PP orders). Push-chain внутри разрешён.

**Адаптация (ALNS)**: per-worker веса операторов,
`w ← (1−α)·w + α·(committed_delta / elapsed_us)`, roulette-выбор. Per-worker —
без синхронизации.

**Acceptance-diversity**: половина воркеров strict, половина с anneal_tol
(лестница температур). Best-snapshot включить для MT-LNS безусловно (не только
при tol>0) + restore после джойна.

**Contention**: сейчас mutex почти свободен (no-op без лока). С ростом полезных
коммитов вырастут stale_aborts/commits_failed → только тогда шардировать
commit-lock (по регионам/kind). Не делать заранее.

**Диагностика**: расширить `EpibtxMtInfo` per-operator:
attempts/accepted/commits/noop/delta/time_us (имя CSV-колонки = точный dot-путь).

Все новые механизмы — под env-флагами, default = текущее поведение (D5-only).

### Этап 3 — кардинальное: мульти-инкумбент (острова)
2-4 полных состояния (desires + СВОИ копии used_pos/used_edge; HM,
OperationsMap, smart_dist_dp — общие read-only). Воркеры делятся по островам,
у островов разные seeds/температуры/веса операторов. Каждые T мс — миграция:
худший остров перезаписывается лучшим (copy desires + пересборка used через
add_path). Это даёт глобальный отбор состояний, которого принципиально нет в
«все коммиты прилипают».
- Память: used-копии ~десятки MB/остров на крупных картах; ПЕРЕД включением —
  точный расчёт для orz/iron (orz уже ~78GB пик из-за HM).
- Fallback-вариант, если острова тяжелы: portfolio конструкций — 2-4 серийные
  постройки с разными shuffle-порядками параллельно, взять лучшую, затем весь
  пул воркеров в MT-LNS на ней.

## 4. Валидация
- Одна ветка = один этап (`planning-<next>/pepibtx-alns-*`), флаги default-off.
- Бенч: fulfill-A/B 10k GG ENABLE p4 t16, 2 прогона + разброс. Якоря:
  PEPIBTX_LNS(ST) 24078/35311, флагман EPIBTX_LNS 23351/35664.
- dense Σ p64 t1: при threads=1 MT сам выключается → этот протокол НЕ видит
  малые карты с MT. Для честного сигнала малых с MT нужен отдельный прогон с
  threads>1 (напр. p16 t4) — согласовать отдельно (отступление от стандартного
  threading-правила).
- iron/orz: RAM-чек (особенно этап 3), orz p1 t16 серийно.
- Критерий успеха: fulfill вне шума (≥+2-3%) над PEPIBTX_LNS(ST); малые не хуже
  флагмана; без крашей.
- Snapshot-стенд НЕ критерий (геймабелен) — только lifelong.

## 5. Риски
- Contention коммитов вырастет вместе с полезностью шагов (лечится шардированием
  по данным).
- Малые карты: MT-грубость на крошечных состояниях; возможно, нужен гейт по
  числу агентов.
- Острова: RAM orz/iron; миграция в неудачный момент теряет локальный прогресс
  (лечится миграцией только после снапшота).
- Дев-замер t16 консервативен относительно eval (30 воркеров на 32 ядрах).
