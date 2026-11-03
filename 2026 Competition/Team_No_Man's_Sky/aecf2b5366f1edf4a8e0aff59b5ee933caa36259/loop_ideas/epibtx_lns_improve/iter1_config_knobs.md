# iter1 — EPIBTX_LNS / PEPIBTX_LNS config-knob & flag mining (LENS: CONFIG)

Цель: найти НЕДОИССЛЕДОВАННЫЕ tunable-параметры и default-off флаги, влияющие на
inner-solver EPIBTX_LNS (он же inner-loop flagship PEPIBTX_LNS), которые могут
поднять one-step EPIBTX-objective в рамках фикс. per-tick бюджета.

Все утверждения ниже проверены ПО КОДУ (file:line), не по комментариям.

---

## 0. Архитектура исполнения (КЕМ реально крутится inner LNS) — ПРОВЕРЕНО

Flagship (kDefaults, config.hpp:1283/1306): `planner.type = PEPIBTX_LNS`, `mode = STEP`.

Две точки диспатча PEPIBTX_LNS:
- **STEP (flagship)** — `async_step_planner.cpp::worker_loop`, case PEPIBTX_LNS (строки 555-633).
  `async_step_portfolio_n = max(1, get_config().threads)` (строки 217-228). Если pn>1 →
  `launch_threads(pn)`, каждый поток — персистентный `EPIBTX_LNS`, вызывает
  `solver.solve(0xC0FFEE*(thr+1)+426136423)` (строка 618) → best-of-N по `get_score()`
  (622-628). horizon берётся из best desires (683-687).
- **SYNC (`--planners PEPIBTX_LNS` без STEP)** — `executor_dispatch.cpp:983-988`:
  `PEPIBTX_LNS::solve` → `pepibtx_lns.cpp::run_portfolio` (тоже `get_config().threads`-wide,
  каждый поток — `EPIBTX_LNS::solve(thr_seed)`, best-of-N, portfolio_mode=2 default).

**ВЫВОД:** в ОБОИХ путях inner solver = `EPIBTX_LNS::solve(seed)`. Ширина портфеля =
`get_config().threads` (= env `LORR_THREADS` = CLI `--threads`, benchmark.py:3295).
PEPIBTX_LNS2 НЕ на flagship-пути (flagship = PEPIBTX_LNS, не PEPIBTX_LNS2) — его флаги
(`LORR_PEPIBTX_LNS2_*`) НЕ влияют на сабмит.

**Критическое следствие для threading:** на мелких картах протокол = `--parallel 16 --threads 1`
→ `pn=1` → портфель схлопывается в ОДИН инстанс EPIBTX_LNS (base solve + LNS-loop, без
best-of-N разнообразия). На крупных (`--parallel 1 --threads 16`) → pn=16, полный портфель.
То есть весь «portfolio diversity» (RAND_REVISIT/PRUNE_PROB) на мелких картах не работает —
там рычаг только сам одиночный LNS-loop. Это объясняет, почему диверсификационные флаги надо
мерить на крупных картах ИЛИ через явный `LORR_THREADS>1` на мелких.

---

## 1. Inner-LNS solve loop (epibtx_lns.cpp) — ПОЛНЫЙ разбор

`EPIBTX_LNS::solve(seed)` (epibtx_lns.cpp:198-312):
1. `rnd = Randomizer(seed)`; `effective_revisit_ = rand_revisit_cfg ? rnd.get(lo,hi) : 0` (201).
2. `EPIBTX::solve()` — base greedy (202). (+ optional `LORR_LNS_DOUBLE_BASE` второй base.)
3. Если `op_inherit && inherit_bias_active_` → `recompute_objective_unbiased()` (216-218)
   = снять warm-start bias, пересчитать smart_dist_dp + robot_desires (epibtx.cpp:1170-1174).
4. LNS-loop `while (!skip_loop && get_now() < end_time)` (258-268): `shuffle(order)` (если не
   no_shuffle) + `call_epibtx()` (для каждого r из order: `try_build(r)`).
5. Опц. `best_incumbent` restore (270-295).

`try_build(r, counter)` (102-174) — destroy/repair push-chain:
- `consider()` (95-100): `old_score - 1e-6 <= cur_score` → принимаем ход, ТОЛЬКО если score
  не упал (с допуском 1e-6). **Монотонный hill-climb** (модуло 1e-6 дрейф).
- revisit-лимит (140-147): `effective_revisit_ != 0 ? effective_revisit_ : config.epibt.revisit`
  (=10). Сколько раз агента можно вытеснять в одной цепочке = **главный рычаг глубины рекурсии**.
- prune (149-151): `if (prune_prob>0 && rnd.get(1,1e6) <= prune_threshold) continue;` — пропуск
  вытеснения блокера.
- **multi_conflict НЕ здесь.** try_build использует `get_used(r)` напрямую (119); multi_conflict /
  build_multi_conflict живёт только в `EPIBTX::build_impl` (base greedy фаза, epibtx.cpp:1661+).
  То есть multi_conflict влияет на base-seed, НЕ на LNS destroy/repair.

---

## 2. ТАБЛИЦА: все флаги/параметры, трогающие LNS/portfolio путь

Колонки: имя | default | где CONSUMED (file:line) | что РЕАЛЬНО делает (verified) | гипотеза |
риск | already-swept?

### A. Inner-LNS diversity / depth knobs (epibtx_lns.cpp) — ПРЯМО на inner solver

| flag | default | consumed | verified effect | hypothesis | risk | swept? |
|---|---|---|---|---|---|---|
| `LORR_EPIBTX_LNS_RAND_REVISIT=lo:hi` | off (→ revisit=10) | epibtx_lns.cpp:58-74 (parse), :140-147 (use), :201/:317 (sample) | Каждый инстанс портфеля семплит `revisit ∈ [lo,hi]` своим rnd, заменяет config.revisit=10 в try_build push-chain limit. Малый revisit=мелкие быстрые правки, большой=глубокая распутка заторов. off → rnd НЕ трогается → байт-в-байт. | Дефолтный revisit=10 фикс для ВСЕХ инстансов → портфель решает ОДНУ глубину. Семпл `2:20` даёт разнообразие глубин → лучший best-of-N на крупных картах (pn=16). На pn=1 (мелкие) бесполезно (1 draw) — мерить с threads>1. Sweep `off,2:20`, `off,4:16`, `off,8:24`. | Низкий (default-off byte-identical; ход всё равно gated consider() → не gameable, монотонный score). | **НЕТ.** iter4 «pending», таблица пустая. |
| `LORR_EPIBTX_LNS_PRUNE_PROB=p` | 0.0 (off) | epibtx_lns.cpp:81-91 (parse), :114-115,:149-151 (use) | С шансом p пропустить вытеснение блокера (continue на след. op) → дешевле обход → больше LNS-итераций за бюджет; разные инстансы рубят разные ветки. p∉(0,1) → off, rnd не трогается → байт-в-байт. | Больше итераций за тот же бюджет + diversity. Но рубит полезные распутки → ожидаемо вреден при больших p. Sweep `0,0.05,0.1,0.2`. Best-of-N маскирует вред отдельного инстанса → может дать чистый плюс на pn=16. | Сред. (высокий p рубит репэйр → одиночный инстанс хуже; портфель страхует, single — нет). | **НЕТ.** iter4 «pending». |
| `config.epibt.revisit` (`LORR_EPIBT_REVISIT`) | **10** | config.cpp:265; epibtx_lns.cpp:142 (fallback) | Глобальный push-chain revisit-лимит для ВСЕХ инстансов (когда RAND_REVISIT off). | 10 выбран без явного sweep'а в доках. Прямой sweep `{6,10,14,20}` дешевле RAND_REVISIT (один общий) — найти, выгоднее ли monotone-higher revisit (глубже распутка) в рамках бюджета. Влияет и на base build_impl push (epibtx.cpp). | Сред. (бОльший revisit = дороже рекурсия → меньше LNS-проходов; tradeoff надо мерить). | **НЕ найдено sweep'а revisit как такового** в loop_ideas/readme. |

### B. Portfolio-уровень (pepibtx_lns.cpp + async_step_planner.cpp)

| flag | default | consumed | verified effect | hypothesis | risk | swept? |
|---|---|---|---|---|---|---|
| `LORR_THREADS` (`--threads`) | 30 (kDefaults config.hpp:1814); тест-протокол ставит 1 или 16 | async_step_planner.cpp:225, pepibtx_lns.cpp:59/65 | Ширина портфеля best-of-N = `max(1,threads)`. На мелких картах протокол `--threads 1` → pn=1 (НЕТ портфеля). | Это НЕ алгоритмический knob (это ресурс), НО критично: при `--threads 1` весь best-of-N механизм flagship'а мёртв. Гипотеза: на мелких картах поднять inner-портфель через `LORR_ASYNC_STEP_PORTFOLIO=N` БЕЗ роста threads (см. ниже) — диверсификация без занятия ядер. | — (ресурс, не submit-knob; default eval = config.threads=30). | Threads-by-map зафиксирован, но pn-на-мелких vs diversity НЕ изучено. |
| `LORR_ASYNC_STEP_PORTFOLIO=N` | 0 (→ для PEPIBTX_LNS = max(1,threads)) | async_step_planner.cpp:217-228 | ЯВНО задаёт ширину STEP-портфеля независимо от threads. Для EPIBTX_LNS включает портфель; для PEPIBTX_LNS переопределяет (вместо threads). | **Развязка портфель↔threads.** На мелких картах (`--threads 1`, 16 параллельных сценариев) можно поставить `LORR_ASYNC_STEP_PORTFOLIO=4..8` → реальный best-of-N БЕЗ перегруза (каждый сценарий тогда займёт N ядер — надо учесть `--parallel`). Это единственный способ дать diversity-флагам (RAND_REVISIT) работать на мелких картах. | Сред. (portfolio*parallel может переподписать ядра → шум по времени; на eval threads=30 уже широкий). | **НЕТ явного sweep'а** ширины портфеля. |
| `LORR_PEPIBTX_PORTFOLIO_MODE` | **2** | pepibtx_lns.cpp:42-48 | ТОЛЬКО SYNC-путь (run_portfolio). 0=parallel_solve-от-WWW+shared dp; 1=full_solve+shared dp; 2=full independent solve+own dp (best). | Уже на лучшем (2). 0/1 — для A/B-локализации, не для улучшения. На flagship STEP-путь НЕ влияет (там async_step_planner). | — | iter4 таблица для mode пустая, но 2 уже = NEW DEFAULT и архитектурно лучший (доказано). НЕ перспективен. |
| `LORR_STRAPLE_PEPIBTX_LNS_DECOMP` | off | pepibtx_lns_decomp.cpp:68-74 | Разбить роботов по conflict-graph (manhattan ≤ depth+margin), решать компоненты независимо. На плотных картах → 1 компонент → fallback на portfolio (pepibtx_lns.cpp:233). | На разреженных картах (rand low-density, simple) много компонентов → каждый решается быстрее → больше LNS-бюджета на компонент. Но flagship STEP-путь decomp НЕ читает (decomp только в PEPIBTX_LNS::solve SYNC-путь, pepibtx_lns.cpp:212). На STEP бесполезен. | Высокий (decomp использует `parallel_solve`-stripped, не полный solve → качество компонента ниже; и не на STEP-пути). | НЕТ; но малоприменим (не STEP). |
| `LORR_STRAPLE_PEPIBTX_LNS_DECOMP_MARGIN` | 2 | pepibtx_lns_decomp.cpp:77 | Порог conflict-graph = depth+margin. | Только при DECOMP=1. См. выше — не STEP. | — | НЕТ. Низкий приоритет. |

### C. Base-solve knobs (epibtx.cpp) — влияют на КАЖДЫЙ inner-инстанс (base build перед LNS)

| flag | default | consumed | verified effect | hypothesis | risk | swept? |
|---|---|---|---|---|---|---|
| `LORR_EPIBTX_MULTI_CONFLICT` (+`MULTI_MAX_DEPS`=4, `MULTI_MAX_ATTEMPTS`=32) | false | config.cpp:287-289; epibtx.cpp:1661+ (build_impl) | При вытеснении ≥2 агентов одной op — собрать ВСЕХ блокеров и реплонировать совместно (build_multi_conflict), bounded. Влияет на BASE greedy seed (build_impl), НЕ на LNS try_build. | Лучший base-seed → LNS стартует выше → выше финальный score за бюджет. Реализован, default-off, НИКОГДА не A/B'шен на flagship. Sweep `0,1` + deps `{4,8}`. Не gameable (физический conflict-resolution). | Сред. (рекурсивное ветвление дороже → может съесть бюджет на больших N; bounded attempts защищает). | **НЕТ** A/B (iter4 B5 «прогнать на rand-C» — не выполнено). |
| `LORR_EPIBTX_HIGH_PRI_PREPASS_TOPK=K` | 0 (off) | epibtx.cpp:2916-2939 | Перед main loop — build() для K агентов с НАИБОЛЬШИМ priority (дальше от цели). Даёт им шанс ACCEPT side-step до захвата chain-push'ем. | Может улучшить base-seed на заторных картах (tunnel). Влияет на base build → стартовый score инстанса. Sweep `0,8,16,32`. | Сред. (доп. build'ы = время; на open-картах вряд ли помогает). | НЕТ на flagship. |
| `LORR_EPIBTX_WAIT_RETRY` / `_PASSES`(10) / `_PUSH`(2) / `_STUCK_SORT` | **ВКЛ дефолтом** (cap=unlimited, passes=10, push=2) | epibtx.cpp:3046-3127 | POST-pass: для агентов с desires=0 (WAIT) повторный build() с fresh visited_counter, до convergence/score-stagnation. Уже ВШИТО в base solve. | Уже on. Рычаг — passes/push_mode тюнинг. Но это base-фаза, не LNS. Возможно `_PASSES` слишком велик (жрёт бюджет до LNS-loop) ИЛИ мал. Sweep passes `{4,10,20}`, push `{0,1,2}`. | Сред. (already-on; меняет распределение бюджета base↔LNS). | Частично (tunnel-винконфиг вшит), но НЕ в контексте PEPIBTX_LNS portfolio-бюджета. |
| `LORR_EPIBTX_TWO_PHASE` / `LORR_EPIBTX_NPHASE=N` (+`_REVERSE`) | 0 (off) | epibtx.cpp:2947-2980 | Прогрессивная глубина push: phase 0 (no push), phase 1 (depth1)… потом unlimited main loop. | Может дать лучший base-seed на заторах (near-goal агенты резервируются до глубоких цепочек). base-фаза. Sweep NPHASE `{0,1,2,3}`. | Сред. (доп. проходы = время до LNS). | НЕТ на flagship. |
| `LORR_EPIBTX_ITER_DEEPENING` | 0 (off) | epibtx.cpp:2991-3016 | base solve по возрастающей depth-окне (1..depth). | Аналогично TWO_PHASE — base-seed quality. | Сред. | НЕТ. |
| `LORR_EPIBTX_CHAIN_DEPTH_LIMIT=K` | -1 (unlimited) | epibtx.cpp:1826-1834 | Глобальный cap глубины push-chain в build_impl (base). | Ограничение глубины base-push (не LNS revisit). Малая польза. | Низкий. | НЕТ. |
| `LORR_EPIBTX_CHAIN_DEAD_END=N` | 0 (off) | epibtx.cpp:186-201 | mode propagation CHAIN_DEAD_END сигнала (tunnel-фикс). | Узкий tunnel-кейс. | Низкий. | НЕТ. |

### D. Ablation/diagnostic gates (epibtx_lns.cpp) — НЕ для улучшения

| flag | default | что делает | вывод |
|---|---|---|---|
| `LORR_LNS_BEST_INCUMBENT` | off | epibtx_lns.cpp:31-34,:255-295. Хранить лучший снапшот по cur_score за LNS-loop, restore в конце (rebuild used_pos под best_desires). | **Near-no-op по score.** consider() допускает дрейф вниз ≤1e-6 за ход → cur_score квази-монотонен; best ≈ last. Restore-цена (двухфазный rebuild путей) нетривиальна. Low value. |
| `LORR_LNS_NO_SHUFFLE` | off | не перемешивать order между LNS-проходами | ablation; shuffle = diversity, выключать вредно. |
| `LORR_LNS_STRICT_CONSIDER` | off | consider() без 1e-6 slack (строго `<=`) | ablation; убирает дрейф, эффект микроскопический. |
| `LORR_LNS_SKIP_LOOP` | off | пропустить весь LNS-loop (только base) | ablation (= EPIBTX без LNS). |
| `LORR_LNS_DOUBLE_BASE` | off | EPIBTX::solve() дважды перед LNS | ablation; double-base дороже, бюджет у LNS. |
| `LORR_LNS_PRIORITY_GATE` | off | try_build не вытесняет агентов с priority<=inheritance_priority | ablation/inheritance-related. |
| `LORR_PEPIBTX_LNS2_*` (THREADS=8, MIN_BUDGET_MS=5, VERIFY, STATS) | — | PEPIBTX_LNS2 путь | **НЕ на flagship** (flagship=PEPIBTX_LNS). Игнор. |

### E. Objective-shaping knobs (update_score / smart_dist) — ⚠ ОСТОРОЖНО, gameability

| flag | default | где | вывод |
|---|---|---|---|
| `LORR_EPIBTX_SCORE_GATE` / `_WAREHOUSE` | 0 (off) | epibtx.cpp:1616-1659 | **ЯВНО ПОМЕЧЕН GAMEABLE в коде** (epibtx.cpp:1614): «задирает one-step score, но рушит throughput (forbids sacrificial backward)». Память MEMORY.md: tunnels −99%. **НЕ ТРОГАТЬ** (нарушает «не геймить objective»). |
| `LORR_EPIBTX_OBJ_ARRIVE_BONUS` | 0.0 | epibtx.cpp:1243 | Бонус если op доводит до target за горизонт. Меняет САМУ форму score. Не gameable стоянием (WAIT→0). Это «ветка A» (objective-reshape), НЕ config-LNS lens. iter3-вывод: one-step score слабо коррелирует с throughput → рискованно. Вне scope «LNS config». |
| `LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA` (+`_RANDOM_ONLY`) | 0.0 | epibtx.cpp:682 | per-step forward HM-reduction. objective-reshape. Вне scope. |
| `LORR_EPIBTX_OBJ_FOLLOW_LAMBDA` (+`_SAMEDIR`) | 0.0 | epibtx.cpp:1188 | convoy bonus. objective-reshape. |
| `LORR_EPIBTX_OBJ_UNIFORM_POWER` / `_POWER_FLOOR` | off/0 | epibtx.cpp:2162-2164 | взвешивание robot_power. objective-reshape. |

(Objective-shaping = задача «A» из iter4 LNS_IMPROVEMENT_PLAN, не «config-LNS lens». Снимок-тест
HM-only форсит DIJKSTRA/STUCK/OP_INHERIT=0, но эти OBJ_*-knobs от того не зависят. Тем не менее
они меняют форму метрики, а не LNS-поиск — поэтому за рамками этого config-LENS отчёта и под
анти-gaming правилом не приоритизируются.)

---

## 3. Snapshot-test ограничение (важно для валидации)

Snapshot bench = HM-only (форсит DIJKSTRA_LAMBDA/STUCK_LAMBDA/OP_INHERIT=0). Значит:
- RAND_REVISIT / PRUNE_PROB / revisit / MULTI_CONFLICT / PREPASS / NPHASE — **НЕ зависят** от
  dijkstra/stuck/inherit → проявятся в снапшоте корректно. ✅
- Любые dijkstra/stuck/op_inherit-зависимые эффекты в снапшоте НЕ видны.
- На полном бенче (run_remote.sh rand-C ×3) flagship держит stuck=3, dijkstra=6, op_inherit=on —
  diversity-флаги стэкаются поверх.

---

## 4. Что НЕ трогать (hard constraints)

- NO warm-start/horizon-memory: op_inherit уже flagship — НЕ предлагать новых inheritance-механик.
- NO per-map planner dispatch: map-gate только через `*_RANDOM_ONLY`-паттерн.
- SCORE_GATE — gameable, запрещён.
- PEPIBTX_LNS2-флаги — не на flagship-пути.
- PORTFOLIO_MODE — уже на оптимуме (2), не SYNC-flagship.
- DECOMP — не на STEP-пути → бесполезен для сабмита.

---

## 5. Ранжирование (по EV для one-step objective в рамках бюджета)

1. **LORR_EPIBTX_LNS_RAND_REVISIT=lo:hi** — прямой inner-LNS diversity, default-off, НИКОГДА не
   свеплен, byte-identical, не gameable. Sweep `off,2:20`/`off,4:16`/`off,8:24`. Мерить на крупных
   (pn=16) ИЛИ мелких с `LORR_ASYNC_STEP_PORTFOLIO>1`.
2. **config.epibt.revisit (LORR_EPIBT_REVISIT)** — глобальный push-chain depth, дефолт 10 без
   sweep'а, дёшево (один общий), влияет и на base, и на LNS. Sweep `{6,10,14,20}`.
3. **LORR_EPIBTX_MULTI_CONFLICT=1** — улучшает base-seed (build_multi_conflict), реализован,
   default-off, не A/B'шен, не gameable. Sweep `0,1` (+deps `{4,8}`).
4. **LORR_EPIBTX_LNS_PRUNE_PROB=p** — больше LNS-итераций + diversity, default-off. Sweep
   `0,0.05,0.1,0.2`. Парный с RAND_REVISIT (оба per-instance).
5. **LORR_ASYNC_STEP_PORTFOLIO=N** (на мелких картах) — развязка портфель↔threads, единственный
   способ оживить best-of-N (и diversity-флаги) на `--threads 1` мелких картах. Sweep N `{4,8}` с
   учётом `--parallel`.
