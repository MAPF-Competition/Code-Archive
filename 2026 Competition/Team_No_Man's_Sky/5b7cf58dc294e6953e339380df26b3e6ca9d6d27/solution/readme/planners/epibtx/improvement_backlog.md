# EPIBTX improvement backlog — ideation sweep (2026-05-29)

> Источник: параллельный прогон **10 research-агентов (opus)** по углам улучшения
> EPIBTX как STEP-планера + executor + взаимодействие. Это **backlog идей для
> возврата** — ничего ещё не реализовано. Каждая идея проверяется env-gated A/B
> (`--env-sweep`) через `run_remote.sh`, threads≤64 (см. правило parallel×threads≤64,
> threads=30 для eval-репрезентативности).
>
> Текущий flagship (kDefaults, ~commit 4f22e45): `EPIBTX(3)` + **WAIT_RETRY** (вшит,
> passes=10/push=2), mode=**STEP** (переключён с SYNC_STEP 2026-06-01),
> scheduler=**TOPK_HUNGARIAN_GREEDY**, guidance=**DISABLE**, threads=30.
> Валидация WAIT_RETRY OFF→ON:
> tunnel +65.5%, simple +15.7%, maze-A +16%, maze-B +113%, fulfill-A +12%
> (stuck→0.03%), fulfill-B +0.7%, maze-A/B+room-A/B+rand-A/B/C/D net +0.5%, iron −1.4% (не падает), rand-A −5.5%.

---

## ⚠ ОБНОВЛЕНИЕ 2026-06-12 (autoresearch iter1): maze-A/B+room-A/B+rand-A/B/C/D-ось из этого backlog ИСЧЕРПАНА

Прогнан мульти-агентный sweep + design-спринт по maze-A/B+room-A/B+rand-A/B/C/D-потолку (подробно: [`todo.md`
§«Autoresearch iter1»](../../todo.md) + [`loop_ideas/autoresearch_iter1/`](../../../../loop_ideas/autoresearch_iter1/)).
**3 принципиальных new-code попытки на maze-A/B+room-A/B+rand-A/B/C/D — ВСЕ мимо** (корректны, default-off):
zero-predict −40%, free-op congestion-band flat/neg, inter-pass yield flat. **Диагноз
(code+EXEC_DIAG):** rand-WAIT = priority-gate queue-block; WAIT_RETRY УЖЕ применяет max-push
(`g_force_top_inheritance=0`) → rand-затор в основном **генуинный**. **Вывод: priority-PIBT у
локального оптимума на open rand 37%** — идеи из этого backlog в осях dense-scoring / free-op /
build_impl-push (напр. §«best-of-feasible», congestion-в-scoring) → доказанно low-EV.

**Закрыто:** STEP_PERIOD-порт (Agent-6 ниже) — глобально регрессит maze-A/B+room-A/B+rand-A/B/C/D (rand-A −36%@p2),
non-shippable. **Реально незакрытые рычаги (НЕ dense-scoring):** (1) `solve_passes=4` — +11-12%
documented, `kDefaults=2` не зашиплен; (2) large-map scheduler greedy-heap dispersion
(`CongestionGreedyScheduler` reference, congestion-blind frozen dp на n≥2000).

---

## 0. Архитектура flagship — ВЕРИФИЦИРОВАНО по коду (важные коррекции)

Опровергает ярлыки «executor=PRIORITY_TPG» и «E-track» из ранних заметок:

- **В SYNC_STEP PRIORITY_TPG НЕ исполняется.** `Executor::process_new_plan`
  ([executor_dispatch.cpp:3093](../../../src/executor/executor_dispatch.cpp)): при
  `mode != DEFAULT` → `process_new_plan_micro` и `return` ДО ветки PRIORITY_TPG (:3114,
  достижима только при `mode==DEFAULT`). `Executor::next_command` (:3231): при SYNC_STEP →
  `next_command_sync_step_planner`, тоже мимо PRIORITY_TPG. → `kDefaults.executor=PRIORITY_TPG`
  в этом flagship — **мёртвый конфиг**.
- **Исполнение в SYNC_STEP:** EPIBTX-solver на step-boundary (раз в `action_cost` тиков)
  пишет depth-3 horizon прямо в `staged_actions` через side-channel `g_simulator_staged_ptr`;
  между boundary Simulator потребляет staged по одному действию. Сверху только тонкие
  коррекции: **STEP_STALE_FLUSH** (:3202 — отвергнутый front→W) + **head_conflict_guard**.
- **Финальный резолв коллизий = ActionModel самого Simulator'а** (стартер-кит,
  неизменяемый): конфликтующие F даунгрейдятся в W (это и есть `planner_errors` и
  «reason for waiting: motion conflicts» на iron/rand).
- **Validation (E-track/combined) — моот для SYNC_STEP:** `validate_staged_actions_prefix`
  зовётся только в `process_new_plan` ([Simulator.cpp:114](../../../src/Simulator.cpp)),
  а горизонт пишется в `next_command` → запись не валидируется. Эмпирически #25
  (SYNC_STEP)=7.554 работал на eval → совместимо.
- **Executor-рычаг НЕ используется вообще.** Конкурент в Execution-track «отыграл»
  **+10%** throughput тем же DEFAULT-планом, но умным executor'ом (submission.md §218) —
  у нас этот рычаг пустой. Opportunity + риск.

**Где разрыв (agent-10, submission.md):** iron −0.36, **fulfill-B −0.66 (2.7×)**,
fulfill-A/C 2×/1.8×, bos/rand-A хвост. Закрыть warehouse+iron ≈ **+1.5 total**.
Мы ~7.5 vs конкурент ~9.5.

---

## 1. Топ-идеи (по сходимости агентов × ROI)

### 1.1 ★ПРОРЫВ Reclaim wasted budget: синхронный anytime/LNS-loop на boundary  [agents 7,9,10; +1]
- **Находка (agent-9):** SYNC_STEP юзает ~80ms solver, а между boundary простаивает
  **280–980ms** (main thread свободен, sim не sleep'ит) → **70–90% compute выбрасывается**.
- **Механизм:** на boundary после baseline EPIBTX-solve крутить deadline-loop (доп.
  WAIT_RETRY-passes / iter-deepening / try_build) до `tick_start+action_time-margin`,
  accept-if-better со **score-guard snapshot/revert**. Синхронно (без async predict-mismatch).
- **Почему:** PEPIBTX_LNS2 давал +29%/+10% (simple/maze-A/B+room-A/B+rand-A/B/C/D) до отката 2026-05-29; sync-loop
  может вернуть и больше.
- **Эффект:** budget-bound (fulfill, rand-A 250ms) +30–80%, maze-A/B+room-A/B+rand-A/B/C/D +10–25%.
- **Риск:** низкий (тратим простаивающее время). Watch: `move_time_limit` overrun (margin 5ms);
  revert восстанавливать used_pos/used_edge, не только desires.

### 1.2 ★ Per-tick reservation (порт EPIBTX_TICK в STEP) — корень «паровозиков»  [agents 5,9,10]
- **Механизм:** `used_pos[node][depth]` → `used_pos[node][tick]` (H=depth×action_cost):
  колонна F-F-F перестаёт само-блокироваться на vertex-конфликте. **Код уже есть**
  (`epibtx_tick.cpp`), standalone **+12–41%** на rand. В SYNC_STEP (replan на boundary,
  не per-tick) эффект может сохраниться (теряется только при per-tick replan).
- **Эффект:** fulfill-B/A +10–25%, rand +10–40% (+0.3–0.5 total).
- **Риск:** средний — память per-tick H больше → усугубляет iron OOM; интеграция в STEP-boundary.

### 1.3 ★ Best-first multi-blocker push (фикс `-2` skip)  [agents 1,3,5]
- **Механизм:** `get_used`→`-2` (≥2 блокера) сейчас **бросает op целиком**
  ([epibtx.cpp:893](../../../src/planner/epibtx/epibtx.cpp), build_impl, push только single).
  Собрать всех блокеров (код сбора есть в diag :943-960), пушить best-first (дальний от
  цели первым), ACCEPT если все разъехались. Gate `LORR_EPIBTX_MULTI_PUSH=K`.
- **Почему:** в плотной колонне почти любой полезный op задевает ≥2 (RRF из tunnel-trace) →
  массовый skip → WAIT.
- **Эффект:** tunnel densest +10–30%, fulfill +5–15%, maze-A/B+room-A/B+rand-A/B/C/D +3–7%.
- **Риск:** высокий — рекурсия ×K (бюджет rand-A 250ms), корректный rollback всех partial
  removes. **Связать со score-guard (1.4/1.7).**

### 1.4 Budget-aware WAIT_RETRY cap (фикс rand-A −5.5%)  [agents 1,7] низкий риск
- **Механизм:** перед WAIT_RETRY-loop ([epibtx.cpp:2163](../../../src/planner/epibtx/epibtx.cpp))
  вычислить `remaining = end_time - now`; если `remaining < frac*call_budget` — skip; иначе
  cap passes по `retry_deadline`. Аналог `kMinResidualBudget=100ms` guard для TFLOW
  (shared_env_bridge.cpp:3029). Также budget-adaptive `passes` (вместо фикс 10).
- **Эффект:** rand-A +5% восстановление; щедрые без изменений.
- **Риск:** низкий. Sweep `frac`.

### 1.5 Congestion/flow-aware сигнал (TFLOW + priority)  [agents 2,4,10]
- **Механизм:** TFLOW-инфраструктура (`planner/traffic_flow/`) есть, plain EPIBTX не
  подключает (`tflow_lambda=0`, config.hpp:1150). (a) addend в `get_smart_dist_IMPL` после
  :630; (b) congestion-boost в `recompute_order_and_power` (:1284) — магистральные потоки
  обрабатывать раньше боковых. FW-deviation priority-boost (shared_env_bridge.cpp:2757)
  сейчас работает только в TFOG-пути, не в flagship.
- **Эффект:** warehouse/fulfill +10–25%, congestion-карты.
- **⚠ Грабли:** dynamic decaying traffic-counter и `op_weight_lambda>0` УЖЕ регрессили
  warehouse (−90%). Нужна аккуратная интеграция + sweep, амортизация FW (раз в N тиков).

### 1.6 Depth-decay inheritance reset  [agents 3,4,5] untried
- **Механизм:** `inheritance_priority` фиксирован на корне chain (build:1111). Сделать
  функцией глубины: `eff = inh * max(0, 1 - chain_depth/K)` → глубокий агент может push'нуть
  ближнего соседа (closer-to-goal). Это «root cause #2» из stuck_resolution.md.
- **Эффект:** tunnel densest +5–20%, warehouse +5%.
- **Риск:** средний-высокий — агрессивный decay → хаос push'ей, рост planner_errors на больших.

### 1.7 Anytime refinement + score-guard snapshot/revert  [agents 1,3,7] untried
- **Механизм:** снапшот `best_desires/best_score` + `used_pos/used_edge` перед агрессивным
  pass; при `cur_score < best` — откат. Снимает downside push/multi-push, позволяет
  агрессивнее на щедром бюджете. Это untried «Score-guard snapshot/revert»
  (stuck_resolution.md «осталось»).
- **Эффект:** защита (убирает регрессы maze-A/B+room-A/B+rand-A/B/C/D/rand-A) + апсайд щедрых карт.
- **Риск:** средний — revert всей reservation-table, не только desires.

### 1.8 Adaptive depth по density  [agent 6, код-данные]
- **Механизм:** `density = active_agents/free_cells` (один скаляр, НЕ имя карты → single-flagship
  не нарушен) → depth=4 на открытых, depth=3 на плотных. `available_operation_depth`
  (epibtx.cpp:874) дёшево кэпит.
- **Данные:** depth=4 → simple **+5%** (1119 vs 1067), rand-A **−27%**.
- **Риск:** depth=4 — 1.3-1.5x wall; на тесном budget partial; depth≥4 → память iron.

### 1.9 ★★ LaCAM как inner solver — единственный «настоящий прорыв», дорого  [agent 10]
- **Механизм:** LaCAM/LaCAM* (Okumura AAAI'23): configuration-space search, PIBT как
  successor-генератор + lazy constraint-tree backtracking. EPIBTX = «PIBT без backtracking
  над конфигурациями»; LaCAM добавляет именно это (low-level=текущий push-resolve,
  high-level=backtracking). Anytime до `end_time`. Топ-команды LORR на LaCAM/PIBT2.
- **Эффект:** широко +5–15% (+0.3–0.6); вероятно главный путь догнать конкурента.
- **Риск:** высокий, новый планер ~1–2 недели.

### 1.10 Executor-рычаг — ТОЛЬКО если задействовать (сейчас моот)  [agents 8,9]
- В SYNC_STEP executor пустой (см. §0). Варианты задействовать:
  - **(a) combined-track micro-planner** (1-step FPS-коррекция поверх горизонта; STEP_STALE_FLUSH
    → локальный re-plan отвергнутых агентов в тот же тик) [agent-9 #2].
  - **(b) переключить mode→DEFAULT**, чтобы заработал PRIORITY_TPG — НО теряем прямую
    horizon-запись SYNC_STEP (давала +193% vs async). Спорно.
  - **agent-8** про улучшение PRIORITY_TPG (conditional flow pass-through orz +40-60%,
    flow-aware priority via get_weight, in-flight/delay edge fix, adaptive max_passes) —
    применимо ТОЛЬКО в mode=DEFAULT.

---

## 2. Детали по углам (per-agent, сжато)

**Agent-1 (operations & search):** Best-of-K по результирующему score вместо first-accept
(build_impl:881) maze-A/B+room-A/B+rand-A/B/C/D +2-5%; adaptive multi-pass до budget (вместо фикс 2 `solve()`)
fulfill/maze +3-8%; tie-break по op-длине (длинные F при равном dist) +1-3%; кэш `get_used`
внутри build (speedup). | avoid: depth4/5, CHAIN_DEPTH_LIMIT≤4, голый ITER_DEEPENING/TWO_PHASE.

**Agent-2 (cost & heuristic):** HM уже direction-aware exact (не Manhattan). Port TFLOW
(get_smart_dist_IMPL:630) warehouse +10-25%; static density-addend (graph_guidance density
loop) maze/room +3-8%; per-action GG-scaling (F vs R/C/W) ±5%; explicit tie-break
forward>rotate>wait +1-4%. | avoid: decaying traffic-counter (regress), λ>2 (collapse),
**FIRST/DISCOUNTED agg сломаны (WAIT-trap → 0 finished)**.

**Agent-3 (stuck/deadlock):** #1 multi-blocker push (`-2`) ★; #2 coordinated column-flush
(расширить `deadlock_force_rotate` до вектора forced — лидеру ROTATE наружу, хвосту F)
fulfill +4-10%; #3 MUTUAL_SIDE_STEP detection (пара взаимных push → side-step старшего)
tunnel +3-8%; #4 score-guard; #5 STUCK_SORT final + OP_WEIGHT_STUCK_BOOST. | force-rotate
side-channel **не трогает reservation** (безопасен), но override не валидируется → коллизия
возможна, gate-выключатель на closed.

**Agent-4 (ordering & priority):** priority = суммарная HM-дистанция через waypoints
(shared_env_bridge.cpp:2945). #1 congestion-aware priority via TrafficFlow (recompute_order_
and_power:1284) ★; #2 stuck-age как мягкий вклад в priority (не tie-break, consec_wait
доступен из deadlock_force_rotate) +5-10%; #3 tie-break dist-DESC tail-first +2-5%;
#4 inheritance depth-decay; #5 leader-pull bonus; #6 randomize order при stall.

**Agent-5 (push/train):** edge6[1]=swap-protection hard-блокирует встречный swap. #1
coordinated chain-MOVE (leader тянет, хвост идёт за ним — не push-с-места) fulfill +15-40% ★;
#2 multi-blocker push; #3 depth-decay inheritance; #4 EPIBTX_TICK_MICRO strict-threshold
(код есть) rand +10-23%; #5 active column formation via op_weight follow-bonus.

**Agent-6 (cadence & horizon):** sync boundary жёстко `%action_cost` (LORR_STEP_PERIOD
читает только async!);
`stable_plan` default OFF (каждый boundary честный пересчёт). #1 adaptive depth by density ★
(depth4 simple +5%/rand-A −27%); #2 порт STEP_PERIOD в sync
(диагностика). | avoid: depth2 catastrophe, depth5 over-tune, stable_plan carryover −84%,
TICK period=1 (52% mid-primitive forced), warm-start desires (forbidden).

**Agent-7 (budget & anytime):** plain EPIBTX **конструируется заново каждый call** (полный
предпосчёт каждый раз). #1 budget-aware soft-reserve cap WAIT_RETRY (фикс rand-A) ★ low-risk;
#2 anytime refinement + best-incumbent snapshot/revert ★; #3 кэш предпосчёта между тиками
(clear()-reuse, incremental smart_dist) rand-A +3-8%; #4 budget-adaptive passes-cap;
#5 early-exit по stuck-fraction gate (`agents_with_wait_final_/n`).

**Agent-8 (PRIORITY_TPG) — ⚠ МООТ для текущего flagship (TPG не исполняется в SYNC_STEP):**
релевантно только при mode=DEFAULT. #1 conditional priority override (flow pass-through на
свободных путях, priority только при конфликте) orz +40-60%/bos +15-25% ★; #2 flow-aware
priority via `Graph::get_weight`; #3 in-flight+delay edge fix (committed_in_flight без
delay-чека, L1328-1346); #4 adaptive max_passes по ширине карты (maze-B +5%); #5 pessimistic
predicted via mcp_sweep_check. | avoid: swap_check (−3%), chain_bonus>0 (−3%),
keep_prev_staged (−48%).

**Agent-9 (interaction):** [нашёл §0-коррекции]. #1 sync LNS-loop reclaim budget ★ (=1.1);
#2 STEP_STALE_FLUSH → локальный re-plan отвергнутых агентов в тот же тик fulfill +5-15%;
#3 predict_resolve как horizon-trim фильтр (⚠ FINALIZE дал mixed: rand-C +16% но maze-B
−60% — применять только trim первого slot, не recursive STOP); #4 EPIBTX_TICK как inner
solver SYNC_STEP rand +10-41%; #5 guard на edge-swap. | avoid: async (predict-mismatch 17%),
force-commit (crash), op_weight_lambda>0 plain EPIBTX (warehouse −90%).

**Agent-10 (breakthrough/external):** #1 per-tick reservation (=1.2) ★ highest ROI;
#2 LaCAM* (=1.9) ★★; #3 TFOG-priority-boost в EPIBTX (FW deviations как bonus, амортизация)
fulfill +5-10%; #4 CAT (conflict avoidance table, soft `cat[node][tick]++` addend, ECBS-style)
+2-5% + fingerprint для LNS-workers; #5 memory-aware EPIBTX arena для iron (persistent
reservation tables вместо 281MB alloc/free — корень iron OOM) +0.2; #6 MAPF-LNS over STEP
(EPIBTX_LNS/PEPIBTX_LNS как inner solver, heterogeneous workers).

---

## 3. Уже пробовали — НЕ повторять (консолидировано)
- depth 4/5 + конфиг: регресс simple −6.7%/−16.1% (escalation-push на глубоком горизонте
  разрушителен). Выигрыш только depth-3.
- async STEP pipeline: predict-mismatch 17% → провал. TICK period=1: 52% mid-primitive forced.
- голый traffic-counter (decaying) / `op_weight_lambda>0` для plain EPIBTX: warehouse −90%.
  λ>2 collapse; λ=1 пик. FIRST/DISCOUNTED aggregation сломаны (WAIT-trap).
- CHAIN_DEPTH_LIMIT≤4 (режет полезные deep chains); HIGH_PRI_PREPASS_TOPK (захват популяции
  на sparse); STUCK_PUSH_THR alone (без multi-pass ≈ baseline); TWO_PHASE/NPHASE combo хуже.
- stable_plan carryover −84%; keep_prev_staged trim −48%; force-commit crash 5/8.
- PRIORITY_TPG: enable_swap_check −3%, chain_bonus>0 −3%, max_passes≠2 хуже.
- per-map dispatch и warm-start/horizon-memory/перенос desires — **запрещены как класс**.

---

## 4. Рекомендованный порядок внедрения (quick wins → bets)
1. **1.4** budget-aware WAIT_RETRY cap — дёшево, фиксит известный rand-A −5.5%.
2. **1.1** sync anytime/LNS-loop reclaim budget — огромный простаивающий бюджет, низкий риск,
   вероятно вернёт LNS-гейн (+29%/+10%).
3. **1.3 + 1.7** multi-blocker push со score-guard — структурный фикс `-2` skip.
4. **1.2** per-tick reservation (код EPIBTX_TICK готов) — корень «паровозиков».
5. **1.5** TFLOW/congestion (аккуратно, помня грабли op_weight).
6. **1.9** LaCAM — большой bet на догон конкурента.
7. **agent-10 #5** memory-arena для iron — разблокирует iron (+0.2).

Все — env-gated same-build A/B (`--env-sweep LORR_..._=0,1`), real delay, threads≤64.
fulfill/большие карты — `--threads 20-30`, iron — `--parallel 1` (память) + короткие тики
(benchmark.py analyze_run тратит часы на iron, см. tooling/benchmark_scripts.md).
