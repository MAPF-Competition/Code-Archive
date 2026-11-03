# EPIBTX2 collision-allowance campaign

Цель: качественный EPIBTX2 (параметризуемая глубина строгой коллизии) + EPIBTX2_LNS
(оптимизирует, штрафует коллизии в objective). Сильное улучшение vs EPIBTX / EPIBTX_LNS.
Ветка `planning-13/epibtx2-collision-allowance`. PR #12 `[negative]`.

## ⚠️ ИТОГ (TL;DR): слабый результат, не очень удачно
Коллизии слабо/никак не улучшают throughput. Полный стек гейтов (score-gate + journaled
multi-strict + stuck-gate) вытащил из катастрофы (−88..−99% naive) в **паритет-в-шуме**, но это
«безопасно ≈ как EPIBTX», не выигрыш; плюс tail-risk (одиночные каскады). Default-off, NOT флагман.

**Best per-map config, Δ finished vs EPIBTX (10k, флагман CONFIG):**
| Карта | EPIBTX | EPIBTX2 greedy | EPIBTX_LNS | EPIBTX2_LNS |
|-------|-------:|---------------:|-----------:|------------:|
| simple | 1038 | +0% | 1174 | +0.7% |
| tunnel | 4803 | −5% | 5548 | −0.1% / −3% |
| rand | 56057 | ≈0%* | 71877 | ≈−2%* |
| room | 20118 | −8% | — | ≈+2%* |
| maze | 12277 | −17% | — | ≈−3%* |

*в пределах шума (1 прогон, высокодисперсные карты). Свой penalty/stuck на карту; единой
конфигурации, бьющей EPIBTX везде, НЕТ. Greedy без stuck-gate на тесных = катастрофа.
Полная хронология экспериментов (iter1–26) — ниже.

## Архитектура (по коду)
- `PlannerMode` default = **STEP** (config.hpp:1685). В STEP горизонт стейджится целиком,
  симулятор ест по 1 экшену/тик (Simulator.cpp:170/226), executor валидирует ТОЛЬКО front.
  → хвост-коллизии (depth>=collide_from_depth) попадают в staged и исполняются → симулятор
  reject → каскад WAIT. Это причина −94% наивного EPIBTX2.
- EPIBTX2 = подкласс EPIBTX (collide_enabled=true через non-shared ctor). Логика коллизий
  в базовом EPIBTX под `collide_enabled_` (флагман байт-в-байт).
- EPIBTX_LNS : public EPIBTX, LNS максимизирует cur_score (входит телескопич. штраф коллизий).
  shared-init ctor НЕ пробрасывает collide_enabled (нужно расширить для EPIBTX2_LNS).
- `planner_is_epibt_family` (shared_env_bridge.cpp:267) гейтит ensure_backend(operations) +
  executor horizon. EPIBTX2 туда ДОБАВЛЕН (был корень all-WAIT бага).

## Параметры (env LORR_EPIBTX2_*)
- COLLIDE_FROM_DEPTH=K — строгая коллизия (push) для depth<K, разрешена для depth>=K.
  default sentinel→depth-1 (только последний шаг). 0=все, >=depth=off(==EPIBTX).
- COLLIDE_PENALTY=x — штраф/пара (×|ops|). COLLIDE_EDGES=0|1.
- COLLIDE_EMIT_SAFE=0|1 (NEW) — эмитить только строгий префикс [0,K) горизонта (исполняемые
  шаги бесколлизионны; relaxation depth>=K помогает поиску, не исполняется). default 1.

## Бейзлайны (dense, STEP, flagship sched/exec/guid, 10k тиков, p64t1)
| group  | EPIBTX | EPIBTX2(naive,−94%) |
|--------|--------|---------------------|
| simple | 1023   | 319 |
| tunnel | 4765   | 18  |
| maze   | 11573  | 375 |
| room   | 20012  | 1019 |
| rand   | 59807  | 3768 |
| TOTAL  | 97180  | 5499  (−94.3%) |
1-агентные карты EPIBTX2==EPIBTX (доказывает чистоту реализации; регресс = только коллизии).

## Итерации
### iter1: emit-safe-prefix (default on)
Гипотеза: эмит только [0,collide_from_depth) убирает исполнение хвост-коллизий → throughput
восстанавливается, а relaxation depth>=K даёт чуть больше закоммиченных движений.
Статус: реализуется.

### iter1 RESULT: emit-safe-prefix НЕ помог — TOTAL 5418 (−94.3%, == naive)
Гипотеза «хвост-коллизии исполняются» ОПРОВЕРГНУТА (эмит только [0,2) не изменил ничего).
→ причина в самой relaxation (потеря координации на depth>=K) ИЛИ баг в collide-пути.

### iter2: бисекция K∈{1,2,3}. K=3(off) должен ==EPIBTX. Изолирует семантику vs баг.

### iter2 RESULT (SYNC_STEP, форсир. override для dense):
| K | simple | tunnel | maze | room | rand | TOTAL Δ% |
|---|--------|--------|------|------|------|----------|
| 3 (off)  | -0.3% | -1.0% | -6.0% | -0.2% | +2.3% | **+0.58%** (==EPIBTX, чисто) |
| 2 (last) | -66%  | -99.7%| -97%  | -95%  | -93%  | **-94%** |
| 1 (1,2)  | -80%  | -99.7%| -99%  | -98%  | -99.8%| **-99%** |
ВЫВОД: реализация чистая (K=3==EPIBTX). Коллизии катастрофичны в SYNC_STEP (чем больше
глубин — тем хуже). dense форсится в SYNC_STEP (config.hpp:1573 override). Юзер указал
пробовать STEP. iter3: форс LORR_PLANNER_MODE=STEP для EPIBTX/EPIBTX2/EPIBTX_LNS/EPIBTX2_LNS.

### iter3: STEP-форс — ОСТАНОВЛЕН (слишком медленно, ~64/200; STEP гоняет полный
бюджет каждый boundary → дорого. Вывод про тайминг: STEP сильно дороже SYNC_STEP).
### iter4: prefer-free (коллизия как last-resort) + первый прогон EPIBTX2_LNS.
Подмножество simple+tunnel (быстрое), дефолтный SYNC_STEP. Свип PREFER_FREE=0,1.
Гипотеза: prefer-free снимает over-commit (коллизятся лишь застрявшие) → не -94%.

### iter4 RESULT (simple+tunnel, SYNC_STEP):
| config | simple | tunnel | TOTAL Δ% |
|--------|--------|--------|----------|
| EPIBTX | 1028 | 4799 | baseline |
| EPIBTX2 pf=0 (naive) | 335 | 15 | -94% |
| EPIBTX2 pf=1 (prefer-free) | 986 | 1670 | **-54%** (simple -4%!, tunnel -65%) |
| EPIBTX_LNS | 1204 | 5618 | baseline |
| EPIBTX2_LNS pf=0 | 514 | 75 | -91% |
| EPIBTX2_LNS pf=1 | 458 | 384 | -88% |
ВЫВОД: prefer-free восстанавливает ОТКРЫТЫЕ карты (simple ≈ EPIBTX), но тесные (tunnel)
регрессируют (relaxation убирает критичный depth-2 lookahead). Механизм вреда: коллизии
перекладывают conflict-resolution с planner-push (хороший) на executor-greedy (худший).
ТАЙМИНГ: EPIBTX_LNS/EPIBTX2_LNS в SYNC_STEP ~30мин/ячейку на tunnel (полный бюджет/boundary).
### iter5: STEP-режим (юзерский хинт) + prefer-free, greedy, simple+tunnel (быстро).

### iter5 RESULT (simple+tunnel, FORCED STEP, prefer-free): EPIBTX2 -48.7% (как SYNC_STEP)
STEP НЕ спасает коллизии на малых картах. Хинт про режим не сработал для small.
### iter6: гипотеза LARGE time-constrained — fulfill (warehouse). naive pf=0 пропускает
push (экономит бюджет планера) → может помочь там, где EPIBTX упирается в бюджет. p4 t16.

## АНАЛИЗ механизма (по данным iter0-5)
Почему коллизии вредят throughput на малых картах (обоих режимах):
1. EPIBTX-сила = планер РАЗРЕШАЕТ конфликты push-цепочкой (рекурсивно переставляет
   агентов) → глобально-согласованный multi-step план, где front-действия взаимно
   удовлетворимы per-tick TPG-executor'ом.
2. Коллизия = планер НЕ пушит, оставляет конфликт → разрешение перекладывается на
   executor (per-tick greedy predict_resolve на front). Executor-greedy ХУЖЕ
   planner-push → стопит больше агентов (wait_share 0.82 при agents_wait_final≈0:
   планер назначил движение, executor его зарубил).
3. Потеря depth-K lookahead: агенты переоценивают движение к занятым дальним клеткам,
   потом застревают рядом (особенно в тесных tunnel: -65% даже с prefer-free).
4. Симулятор MAPF ОТВЕРГАЕТ исполненные коллизии → коллизия в исполняемых шагах =
   чистый проигрыш. emit_safe убирает их из эмита, но потеря координации остаётся.

Тайминг: EPIBTX2 ≈ EPIBTX по скорости (0.30 vs 0.28ms avg, count-матрицы ~+7%, не
bottleneck). LNS в SYNC_STEP дорог (полный бюджет/boundary).

## Открытый вопрос (fulfill, iter6): ЕДИНСТВЕННЫЙ сценарий, где коллизии могут помочь —
БОЛЬШИЕ time-constrained карты, где EPIBTX упирается в бюджет на push-цепочках. Тогда
пропуск push (коллизия) экономит время → больше агентов спланировано. Зависит от того,
time-bound ли EPIBTX на fulfill (solve_ms ≈ budget?). Если EPIBTX там быстр (<<budget) —
коллизии вредят и на fulfill (механизм map-независим) → approach = NEGATIVE.

## Дерево решений после fulfill:
- fulfill EPIBTX2 ПОМОГАЕТ → тюнить K/penalty на fulfill, тест EPIBTX2_LNS на fulfill,
  позитивный PR (коллизии = time-saver для больших карт).
- fulfill EPIBTX2 ВРЕДИТ → comprehensive NEGATIVE: коллизии не улучшают throughput в этом
  MAPF-сетапе (offload на худший resolver + reject исполненных коллизий). Закрыть [negative]
  PR с механизмом и выводами (что не пробовать). Реализация остаётся (чистая, параметризуемая,
  для будущих экспериментов с collision-tolerant executor'ом).

### iter6 RESULT fulfill (STEP, p4t16): коллизии ВРЕДЯТ и на больших картах
| cell | EPIBTX | EPIBTX2 naive | EPIBTX2 prefer-free | EPIBTX solve_avg/max |
|------|--------|---------------|---------------------|----------------------|
| fulfill-A | 20409 | 109 (-99.5%) | 9166 (-55%) | 206/306ms |
| fulfill-B | 30578 | 250 (-99.2%) | 27514 (-10%) | 92/120ms |
КЛЮЧЕВОЕ: EPIBTX solve 92-206ms << budget(~1000ms+) → EPIBTX НЕ time-bound → гипотеза
«коллизии экономят время планера на больших картах» ОПРОВЕРГНУТА. EPIBTX2 solve ≈ EPIBTX.
ВЕРДИКТ (greedy): коллизии не улучшают throughput НИГДЕ (механизм map-независим: offload
conflict-resolution на худший executor-greedy + reject исполненных коллизий + планер не
time-bound). prefer-free смягчает (fulfill-B -10%), но не улучшает.
### iter7: последний рычаг — EPIBTX2_LNS vs EPIBTX_LNS на fulfill (явная просьба юзера:
LNS оптимизирует штраф коллизий). prefer-free on, default penalty.

### iter7 RESULT EPIBTX2_LNS fulfill (STEP p4t16): LNS делает ХУЖЕ greedy
| cell | EPIBTX_LNS | EPIBTX2_LNS pf=1 | solve_avg |
|------|-----------|------------------|-----------|
| fulfill-A | 23741 | 1238 (-94.8%) | 411 vs 397ms |
| fulfill-B | 35702 | 2782 (-92.2%) | 248 vs 244ms |
КЛЮЧЕВОЕ: LNS УСУГУБЛЯЕТ (greedy prefer-free был -55%/-10%). LNS максимизирует objective+
штраф, но при default-штрафе ЭКСПЛУАТИРУЕТ коллизии (objective↑ за счёт коллизий, штраф мал)
→ коммитит коллизионные планы → исполнение хуже. Идея юзера «LNS оптимизирует коллизии прочь»
работает наоборот при низком штрафе. Тайминг ок. iter8: спасает ли ВЫСОКИЙ штраф (свип на simple)?

---

## РЕДИЗАЙН: count-модель → LIST-модель (агенты на слоте) + recursion push-all + score-gate

Юзер: хранить НЕ счётчик, а СПИСОК агентов, занявших коллизионный слот (id важны, чтобы
выталкивать). Рекурсия build_impl_collide(r) для op агента r (strict depths 0..from-1,
relaxed depths >=from):
- collect_collide_blockers: relaxed-слоты → список агентов; strict-слоты → used_pos/edge.
  >=2 РАЗНЫХ строгих блокера → op нельзя (skip).
- строгий блокер (<=1): вытолкнуть (remove → build_impl_collide → fail=rollback op).
- ставим r (владеет строгими слотами, НАЛЕЗАЕТ коллайдером в relaxed-списки).
- КАЖДОГО relaxed-блокера пытаемся вытолкнуть по одному (remove → re-plan; не ушёл —
  возвращаем, коллизит). op стоит В ЛЮБОМ СЛУЧАЕ если depth 0,1 свободны.

Хранилище: `collide_vlist_/elist_ : unordered_map<key=(id<<8|depth), vector<agent>>`.
Телескопический штраф пар: add r в список размера s → cur_score -= penalty·s; remove →
swap-erase + cur_score += penalty·(s-1). Байт-точно на rollback.

### iter18 (list, «ставим всегда» БЕЗ гейта = точный дизайн юзера): КРАХ на плотности
Краш (re-add в занятый строгий слот) починен: remove ТОЛЬКО strict, relaxed выталкиваем
по одному (их строгие слоты защищены). rc=0, но throughput катастрофа:
| group | EPIBTX | EPIBTX2 list no-gate | Δ |
|-------|-------:|---------------------:|---|
| simple Σ8 | 1034 | 321 | **-69%** |
| tunnel Σ13 | 4770 | 20 | **-99.6%** |
Per-scenario: simple-1/2 ~paritет, simple-3+ обвал (60,24,15,3,2); tunnel-2/4=0.
ПРИЧИНА: «ставим всегда» = максимальный over-commit. На заторе ВСЕ застрявшие агенты,
очистив строгие 0,1, ломятся коллайдерами разом (thundering herd) → планер over-commit'ит
(agents_wait_final~0), executor reject'ит коллизии (wait_share 0.82) → ломается естественный
admission-control резервации на бутылочном горлышке → gridlock. Хуже прежнего push-first
(там был score-gate fallback, давший tunnel +1.1%).

### iter19 (ТЕКУЩИЙ): list-модель + SCORE-GATE (флаг LORR_EPIBTX2_COLLIDE_SCORE_GATE, def=1)
Возвращаю гейт в candidate-loop ПЕРЕД транзакцией (дёшево, без отката): пропускаю
коллизионный op, если `(smart_dist(r,0)-smart_dist(r,op))·power <= penalty_scaled·|relaxed|`
(прогресс хода не перевешивает worst-case штраф). Иначе берём следующий (free/дешевле) op
или WAIT. Цель: убить over-commit, сохранив выталкивание. gate=0 → точный дизайн юзера
(«ставим всегда»). Прогон 1: EPIBTX vs EPIBTX2(gate 1/0) на simple+tunnel, 10k, p64t1,
флагман-CONFIG. ОЖИДАНИЕ: проверить tunnel ≥ EPIBTX. ТАКЖЕ: замерить скорость, затем LNS.

### iter19 RESULT (Run1): score-gate спасает от −99.6%, но недостаточно
| group | EPIBTX | EPIBTX2 gate=1 | EPIBTX2 gate=0 («ставим всегда») |
|-------|-------:|---------------:|---------------------------------:|
| simple Σ8 | 1035 | 835 (−19.3%) | 357 (−65.5%) |
| tunnel Σ13 | 4819 | 1031 (−78.6%) | 20 (−99.6%) |
EPIBTX gate1↔gate0 = 1035↔1030 / 4819↔4741 → шумовой пол 0.5-1.6% (EPIBTX байт-идентичен).
Локализация (gate=1): density-зависимо. tunnel-4 паритет (−3%), tunnel-8 −55% (wait_share
0.17→0.61), tunnel-12 −99.6% (planned_wait 0.36→**0.997**, тотальный gridlock). solve_ms≈0 у
обоих → урон чисто координационный (wait-cascade), НЕ скорость.

### iter20 (Run2): penalty-свип greedy — sweet spot + конфаунд-пол
| penalty | simple Δ | tunnel Δ |
|--------:|---------:|---------:|
| 1 (def) | −13.8% | −77.4% |
| 2 | −1.8% | −72.8% |
| **4** | **−1.7%** | **−14.5%** |
| 8 | −6.6% | −15.3% |
| 16 | −9.3% | −16.0% |
penalty=4 — sweet spot (tunnel прыгает −72.8%→−14.5%). Плато −15% при p4/8/16 (build_reject
0.75→0.11, коллизии ИСЧЕЗАЮТ) = **пол от КОНФАУНДА слабого солвера**, не от коллизий.

### iter20b (Run3): LNS свип — гипотеза юзера «LNS оптимизирует коллизии прочь»
EPIBTX_LNS baseline ~1179/~5518. EPIBTX2_LNS: pen=2 tunnel −67% (LNS ЭКСПЛУАТИРУЕТ коллизии
при низком штрафе, как iter7); pen=4 tunnel −7.8% / simple ПАРИТЕТ; pen=8 tunnel **−4.4%** /
simple −2%. Юзер ПРАВ про penalty: при высоком LNS оптимизирует коллизии прочь → near-parity.
Но потолок = ПАРИТЕТ (коллизии вытюнены в ноль), НЕ improvement. LNS компенсирует конфаунд
лучше greedy (re-optimization).

### iter21 (Run4/5): journaled MULTI-STRICT push (снять конфаунд)
Переписал build_impl_collide на журнальную транзакцию (in_multi_txn_ на весь вызов,
checkpoint+score_ckpt на op, rollback_multi_undo атомарно откатывает рекурсивную цепочку
вкл. collide-списки — 4 новых UndoKind VLIST/ELIST_ADDED/REMOVED). collect_collide_blockers
cap 2→multi_max_deps_(4): теперь выталкиваем ДО 4 строгих блокеров (все обязаны
перестроиться). Снимает скип multi-blocker op.
Run4 greedy: pen=8 tunnel −15.3%→**−11.5%** (+4pp), pen=4 без изменений (−14.3%). Multi-strict
помог ЧАСТИЧНО — остаток −12% = более глубокая слабость форка build_impl_collide (нет Fix-B
backtracking / bargaining / refined WAIT_RETRY из build_impl), не только скип ≥2-strict.
СКОРОСТЬ: EPIBTX2 pen8 = EPIBTX по plan_ms (tunnel-12 0.0054↔0.0054, журнал бесплатен —
solve_ms≪budget). EPIBTX баз 1047/4818 = байт-идентичен (collide off ✓).

### iter21 RESULT (Run5): LNS+multi-strict pen=4 = ПАРИТЕТ ✓
EPIBTX_LNS baseline (avg 3 sweep-run) simple 1174 / tunnel 5548.
| EPIBTX2_LNS multi-strict | simple Σ8 | Δ | tunnel Σ13 | Δ |
|--------------------------|----------:|--:|-----------:|--:|
| pen=4 | 1182 | **+0.7%** | 5543 | **−0.1%** |
| pen=8 | 1144 | −2.6% | 5356 | −3.5% |
| pen=12 | 1147 | −2.3% | 5292 | −4.6% |
pen=4 — ПАРИТЕТ на ОБЕИХ группах (оба в пределах ~1.6% within-run шума). Multi-strict снял
конфаунд для LNS: single-strict был tunnel −4.4% (Run3), теперь −0.1%. ЦЕЛЬ «tunnel наравне
с EPIBTX» ВЫПОЛНЕНА для LNS-флагмана. Но это ПАРИТЕТ (коллизии нейтральны при pen=4), НЕ
improvement. Выше penalty (8/12) — слегка хуже (коллизии давятся, но и пользы ноль).
Run6 (fulfill) ОСТАНОВЛЕН — юзер переключил на dense.

### iter22 (Run7): DENSE greedy (вся группа = simple+tunnel+maze+room+rand)
⚠️ ВНАЧАЛЕ ошибся парсингом (делил EPIBTX-тотал на 3 повторно → ложный «+90%»); перепроверил
per-scenario — на деле НЕГАТИВ. Исправлено. greedy EPIBTX2 multi-strict Δ vs EPIBTX:
| семейство | EPIBTX | EPIBTX2 pen=8 | Δ8 | Δ4 |
|-----------|-------:|--------------:|----|----|
| simple | 1038 | 1018 | −2% | +0% |
| tunnel | 4803 | 4248 | −12% | −5% |
| rand (dense random) | 56057 | 46386 | −17% | −29% |
| room | 20118 | 6804 | **−66%** | −76% |
| maze | 12277 | 1508 | **−88%** | −93% |
Коллизии хуже всего в ТЕСНЫХ структурированных картах (maze/room мгновенный gridlock — гейт
не спасает на такой плотности), терпимее в открытых (simple паритет, rand −17%). Подтверждает
density/structure-зависимость урона. gate+multi-strict подняли rand с −94% (naive) до −17%, но
НЕ в плюс. Run8 (LNS на rand-A/B/C/D pen 4/8): вытащит ли LNS как на tunnel.
УРОК: «dense» в benchmark.py = ВСЕ малые карты, не только rand. Юзер спрашивал dense — я гонял
только simple+tunnel (фокус на tunnel по его прошлой просьбе), dense пропустил.

### iter23 (Run8): LNS на dense-rand — НЕ вытаскивает (паритет был tunnel-специфичен)
EPIBTX2_LNS multi-strict vs EPIBTX_LNS, rand-A/B/C/D:
| scenario | EPIBTX_LNS | Δ pen=4 | Δ pen=8 |
|----------|-----------:|--------:|--------:|
| rand-A | 18533 | −20% | −60% |
| rand-B | 8579 | −3% | −0% |
| rand-C | 29971 | −31% | −29% |
| rand-D | 14794 | −11% | −25% |
| Σ | 71877 | **−20.6%** | −32.6% |
КЛЮЧЕВОЕ: на tunnel LNS+pen4 дал паритет (−0.1%), на dense-rand застревает на −20%. Паритет
на tunnel = коллизии тюнятся почти в ноль (tunnel-структура это позволяет); на dense-rand
коллизии срабатывают чаще (выше плотность) → LNS не давит → негатив. pen=8 на rand ХУЖЕ pen=4
(rand-A −60%) — высокий штраф на большой плотной карте мешает LNS сходиться.

### iter24 (Run9/10): STUCK-GATE — коллизии только застрявшим (LORR_EPIBTX2_COLLIDE_STUCK_THR)
Гипотеза: катастрофа maze/room = thundering-herd НЕ-застрявших агентов (очистив строгие
слоты, ломятся коллайдерами разом). Гейт: коллизионный op разрешён только если consec_wait[r]
>= порога (default 0=off). Не-застрявшие → как EPIBTX.
Run9 (maze/room/tunnel, greedy, penalty=8):
| stuck_thr | tunnel | room | maze |
|-----------|-------:|-----:|-----:|
| 0 (как было) | −13% | −63% | −91% |
| 5 | −13% | −19% | −40% |
| 20 | −14% | **−9%** | **−25%** |
ПОДТВЕРЖДЕНО: катастрофа = herd. Гейт на застрявших → maze −91%→−25%, room −63%→−9%. Tunnel
не меняется (там коллизят реально застрявшие). Всё ещё негатив, но bounded; выше порог → ближе
к EPIBTX (коллизии исчезают). Делает EPIBTX2 БЕЗОПАСНЫМ (не катастрофа), но не в плюс.
Run10 (порог 20/50/100, penalty=8, все семейства, greedy) Δ vs EPIBTX:
| thr | simple | tunnel | rand | room | maze | ALL |
|-----|-------:|-------:|-----:|-----:|-----:|----:|
| 20 | −4% | −15% | ~0%* | −12% | −23% | −4.1% |
| 50 | −4% | −15% | −27%† | −13% | −20% | −22.4% |
| 100 | −1% | −15% | ~0%* | −8% | −17% | −3.8% |
*rand паритет в шуме. †rand@s50 = ОДНА ячейка rand-C 24038→7514 (one-off каскад, не система:
rand-C s20=25498 s100=24516). ВЫВОД: stuck-gate приручил катастрофу (maze −91%→−17/−23%, room
−63%→−8/−13%) → EPIBTX2 БЕЗОПАСЕН, но всё ещё −4% общий (tunnel/maze коллизят застрявшими,
не отфильтровать). НОВОЕ: коллизии добавляют TAIL-RISK — даже открытая rand-C схлопнулась на
−70% на одном сиде. Для one-shot eval дисквалифицирует (потолок паритет, дно каскад).

### iter25 (Run11): подтверждение паритета LNS pen=4 (2-й прогон)
Run5 был simple +0.7% / tunnel −0.1%. Run11: simple +0.5% / tunnel −3.0%. → simple стабильный
паритет (+0.5/+0.7%), tunnel паритет в пределах ~3% шума (−0.1/−3.0%, avg ~−1.5%). Подтверждает:
не выигрыш, паритет склоняется к нулю-минусу. «tunnel наравне» держится только как «в шуме ≈».

## ИТОГОВЫЙ ВЕРДИКТ кампании EPIBTX2 (collision-allowance)
Коллизии НЕ улучшают throughput НИГДЕ. Полная карта (greedy multi-strict / LNS, лучший penalty):
- simple (открытые): паритет (−2% / +0.7%)
- tunnel: greedy −12% / LNS **паритет −0.1%** ← единственная карта где LNS вышел в ноль
- rand (dense random): greedy −17% / LNS −20%
- room: greedy −66%
- maze: greedy −88%
Механизм (map-независим, амплитуда зависит от тесноты): коллизия → executor reject → wait-
cascade. Гейт+multi-strict+stuck-gate подняли с −94/−99% (naive) до bounded (stuck=100 ALL −4%,
maze −17%), но НЕ в плюс. Потолок = паритет, достижим только там где коллизии тюнятся в ~ноль.
Скорость EPIBTX2 ≈ EPIBTX. Юзерская гипотеза «LNS оптимизирует коллизии прочь» верна, но
«прочь»=к EPIBTX, не выигрыш.

ДВА КРИТИЧНЫХ ИТОГА:
1. **TAIL-RISK**: коллизии добавляют асимметричный downside — одиночные gridlock-каскады даже
   на открытых картах (rand-C 24038→7514 на одном сиде). Для one-shot eval это дисквалифицирует
   независимо от среднего. Потолок паритет, дно каскад.
2. **Все рычаги исчерпаны**: count→list, score-gate, journaled multi-strict (cap 4), stuck-gate,
   greedy+LNS, все карты, свипы penalty/stuck/depth/mode. Плюса нет ни на одной комбинации.

Реализация чистая, default-off, под флагами (collide_from_depth/penalty/edges/emit_safe/vertices/
score_gate/stuck_thr) — остаётся для collision-tolerant executor (единственный теоретический путь
к выигрышу: агенты временно делят клетку, разрешение размазано по тикам — отдельный крупный
проект, трогает executor). Кампания закрывается [negative].

### iter26 (Run12): EPIBTX2_LNS + stuck-gate = БЕЗОПАСЕН везде (финальная характеризация)
LNS + score-gate + multi-strict + stuck-gate (penalty=8, thr 20/50), maze/room/rand reference:
все ячейки в пределах ±8% (maze-A −1/+1, maze-B +1/+1, maze-200 −7/−6, rand-A −7/+1, rand-B −3/−1,
room-A +7/+3, room-B +3/+1, room-300 −5/+8). НЕТ катастрофы (было greedy stuck=0: maze −91%,
room −63%) и НЕТ каскадов. Часть ячеек слегка плюс, но в пределах высокой дисперсии maze/room.
ИТОГ: полный стек гейтов делает EPIBTX2 paritet-в-шуме ВЕЗДЕ, без tail-risk → чистая безопасная
default-off фича. Но НЕ выигрыш (плюсы в шуме, баланс ~ноль). Research исчерпан окончательно.
