# E-track executor — RESEARCH HANDOFF (живой файл)

> **Это операционный мануал + лог для агента, улучшающего наш Execution-Track executor.**
> Цель: **побить #42 (4.351)** на E-track eval. Агент: прочитай ВЕСЬ файл → возьми верхний открытый
> TODO (или сгенери code-grounded идею) → гипотеза → имплемент под default-off флагом → **тест в РЕАЛЬНОМ
> E-track-фрейме** → сравни с #42 → допиши результат в «Лог экспериментов» + новые идеи в TODO.
> **Источник истины = eval-репрезентативные данные, НЕ локальный dev-фрейм** (мы на этом уже обожглись).

---

## 0. TL;DR / текущее состояние

- **Что сабмитить СЕЙЧАС: #42 (`86fe488`) = 4.351**, mp2. Это наш лучший E-track (1-е место в своё время).
- **Мы 4-е** из 4: мы 4.243(#53)/4.351(#42) vs конкуренты **5.017 / 5.009 / 4.706**. Отстаём от всех.
- **Главный незакрытый рычаг: warehouse/structured-flow** (fulfill −0.42 vs лидера). См. §4.
- **Лёгкие рычаги исчерпаны** (max_passes — регресс, priority-веса — оптимум). Нужен СТРУКТУРНЫЙ заход.

## 1. Что такое E-track и наш executor

**E-track = пишем ТОЛЬКО executor.** На eval сервер **перезаписывает unmodifiable** (`Evaluation_Environment.md`:
executor track = `src/MAPFPlanner.cpp` + `src/TaskScheduler.cpp` + `src/Entry.cpp`) → планер = **stock TFOG**,
scheduler = **stock**. Значим `executor.type` policy. Наш = **PRIORITY_TPG**.

⚠ **`guidance` (GG) — НЕ форсится eval'ом и НЕ упомянут в правилах трека** (GraphGuidance — наш модуль в
`solution/`, его нет в unmodifiable-списке). Это **наш компилируемый `config.hpp`-дефолт**, который уходит в
eval как есть (env-vars на eval НЕ выставляются — берётся `kDefaults`). В #42 он = **DISABLE** (коммит
`86fe488`, `config.hpp` `GraphGuidanceType::DISABLE`), значит #42 реально оценивался с GG=DISABLE. ENABLE
**легален** на E-track — это открытый рычаг, см. §6 GG-вопрос.

**E-track config — оси, которые надо выставить (= #42):**
| ось | E-track значение | как задать в run_remote | combined-флагман | на E-track |
|---|---|---|---|---|
| `planner.type` | **DEFAULT** | `--planners DEFAULT` | EPIBTX_LNS | выбирает stock TFOG (наш bridge не активируется) |
| `planner.mode` | **DEFAULT** ⚠ | `--env-sweep LORR_PLANNER_MODE=DEFAULT` | STEP | КРИТИЧНО: активирует executor-policy (см. ниже) |
| `scheduler.type` | **DEFAULT** | `--schedulers DEFAULT` | TOPK_HUNGARIAN_GREEDY | выбирает stock scheduler |
| `scheduler.mode` | DEFAULT | `--env-sweep LORR_SCHEDULER_MODE=DEFAULT` | BACKGROUND | **no-op** при `scheduler.type=DEFAULT` (весь BG-путь загейчен за `is_straple_scheduler`, `scheduler_dispatch.cpp:673`); ставим для явности |
| `guidance.type` | DISABLE (#42) / **рычаг** | `--guidances DISABLE\|ENABLE` | ENABLE | влияет ТОЛЬКО на executor через HM-distance (§6) |
| `executor.type` | PRIORITY_TPG | `--executors PRIORITY_TPG` | PRIORITY_TPG | наша policy (E-track сабмит-путь) |

⚠ **`planner.mode=DEFAULT` КРИТИЧНО:** при STEP/SYNC_STEP `Executor::next_command` уходит в step/micro-planner
и НЕ зовёт policy (`executor_dispatch.cpp:4294`) → PRIORITY_TPG активен ТОЛЬКО при `mode=DEFAULT`. (`planner.type`
и `planner.mode` — РАЗНЫЕ оси: `type=DEFAULT` выбирает stock-планер, `mode=DEFAULT` включает наш executor-dispatch.
Обе нужны.) В #42 компилируемый `planner.mode` тоже = DEFAULT (`86fe488`) → на eval executor-policy активна.

**Что executor МОЖЕТ (рычаги):** только КОГДА (GO/STOP per tick), вставку неявных WAIT (через STOP),
обрезку staged до валидного префикса, порядок разрешения contention. **НЕ может** менять КУДА едут агенты
(путь — планера). Энфорс: `validate_staged_actions_prefix` (`src/Simulator.cpp:48`).

**PRIORITY_TPG — механизм + code-anchors** (`solution/src/executor/executor_priority_tpg_policy.cpp`):
- `compute_priorities` (:226-291): `p = −dist_w·dist − staged_w·staged + age_w·blocked + (delay?−delay_w) + chain_bonus`.
  Дефолты dist=100/staged=1/age=10/delay=50, swap_check=false, use_hm_distance=true, chain_bonus=0, random_tie=false.
- `distance_to_goal` (:208-214) → `get_hm()` (shared HM; см. §6 GG/DHM-вопрос).
- `process_new_plan` (:764-1230): staging (append `window_size` действий :864) + window-MCP-trim (:1141).
- `next_command` (:1230-1450): priority-sort ОДИН раз (:1301) → committed_in_flight (:1318) → multi-pass
  fixpoint (:1349-1416, `max_passes`) → `predict_resolve` финализатор (:1445).
- `predict_resolve` (:623-718): зеркало ActionModel, STOP'ает would-be-downgrade'ы.
- Env-флаги (все default-off-able, `config.cpp:490-499`): `LORR_PRIORITY_TPG_{DIST,STAGED,AGE,DELAY}_WEIGHT`,
  `_MAX_PASSES`, `_SWAP_CHECK`, `_USE_HM`, `_CHAIN_BONUS`, `_RANDOM_TIE`.

## 2. Сабмиты (история)

| # | commit | что | E-track score | вердикт |
|---|---|---|---:|---|
| **#42** | `86fe488` | PRIORITY_TPG, frame→DEFAULT, GG→DISABLE, **mp2** | **4.351** | ✅ лучший, САБМИТИТЬ |
| #53 | `5b7cf58d`→`f500bb3a` | #42 + **max_passes=4** | 4.243 | ❌ РЕГРЕСС −0.11 (откачен) |

⚠ executor-код #42↔main различается ~268 строк → «main+mp2» ≠ #42, НЕ реконструировать, брать `86fe488`.

## 3. Что тестировали + результаты

| тест | dev-фрейм | E-track eval | вердикт |
|---|---|---|---|
| **max_passes 2→4** | +7.29% dense | **−0.11 (РЕГРЕСС)**, fulfill-B window=4 −6.6% | ❌ мёртв; dev≠E-track |
| **age_weight {0,10,40}** | age=10 оптимум (age0 −3.6%, age40 −1.1%) | — | priority-веса исчерпаны |
| PRIORITY_TPG vs starter DEFAULT-exec | dense +11.4%, fulfill-B TFOG +114% | (но dev-фрейм!) | базовый executor хорош, но dev-числа не E-track |
| EXEC-02/03 delay-STOP | — | — | ❌ ДЕБАНК: `Simulator.cpp:177-181` force-W'ит delayed ДО step → no-op |
| swap_check / chain_bonus / random_tie | негатив | — | ❌ research-negative |

Подробности: `results.md`, `loop_ideas/executor_etrack/iter1-4`, `execution_track_research.md` (§«Уже пробовали»).

## 4. Competitor-разбор (ГДЕ и ПОЧЕМУ проигрываем) — главный источник идей

Полный разбор: [`eval_competitor_analysis.md`](eval_competitor_analysis.md). Кратко (#53, паттерн тот же у #42):

**Гэп к лидеру C1 по картам (наш проигрыш):**
`fulfill-A −0.242 · fulfill-B −0.174 · maze-A −0.163 · orz −0.125 · bos −0.106` (Σ = −0.81).
**Выигрываем только: rand-A +0.115** (+ maze-B +0.031, iron +0.002).

**ПАТТЕРН (ключ): PRIORITY_TPG силён на open/random, СЛАБ на structured/flow/warehouse.**
- rand-A (open, 1500 агентов) — priority-координация раскидывает затор → наш единственный edge.
- fulfill/room/orz/bos (structured) — priority-reorder (near-goal-first) **ломает traffic-flow планера и
  клогает узкие проходы/aisle/двери**. Подтверждение: `[Invalid Actions]` на ВСЕХ fulfill (оптимистичный
  GO → downgrade в проходах). C1 берёт fulfill-A **13206 vs наши 7588** (+74%!).

**Биггест-приз: fulfill/warehouse (−0.42).** Закрыв его до C1 → с 4.35 до ~4.77 (обошли бы C3).

## 5. КАК ТЕСТИРОВАТЬ (читать перед любым прогоном)

### ⚠ ГЛАВНОЕ: тестировать в РЕАЛЬНОМ E-track-фрейме, НЕ в dev-фрейме
Мы обожглись: dev-фрейм (MSEPIBTX + TOPK scheduler + GG ENABLE + фикс. window) дал ЛОЖНЫЙ +7.29%, на
E-track — регресс. **E-track-фрейм = `planner.type=DEFAULT` (stock TFOG) + `planner.mode=DEFAULT` (активирует
наш executor) + `scheduler.type=DEFAULT` (stock) + `scheduler.mode=DEFAULT` + per-map window 4-11.** Все оси
и как их задать — таблица в §1. **Любую E-track-идею валидировать так** (шаблон; guidance — отдельная ось,
для большинства идей фиксируй `--guidances DISABLE` как в #42):
```
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B \
    --planners DEFAULT --schedulers DEFAULT --guidances DISABLE \
    --executors PRIORITY_TPG \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_MODE=DEFAULT \
    --env-sweep <ТВОЙ_ФЛАГ>=0,<val> \
    --steps 10000 --parallel 4 --threads 16 --build-jobs 64
```
- **Обязательно выставлять ВСЕ оси** (`--planners DEFAULT --schedulers DEFAULT` + `LORR_PLANNER_MODE=DEFAULT` +
  `LORR_SCHEDULER_MODE=DEFAULT`). `planner.mode=DEFAULT` — КРИТИЧНО (иначе executor-policy не вызовется, §1).
  `scheduler.mode=DEFAULT` — фактически no-op при stock scheduler, но ставим для явного соответствия E-track.
- **Карты для E-track-теста:** по умолчанию гоним **fulfill-A/B** (главный warehouse-рычаг, где теряем −0.42).
  Регресс-чек на open — добавить **rand-A** (не сломать наш edge). Можно расширить fulfill-C, room-A/B, bos,
  orz, maze-A. iron — navigation-limited, executor бессилен.
- **Планер DEFAULT/TFOG медленный (~15-22 мин/ячейка).** Батчить варианты через `--env-sweep` (один прогон),
  брать минимальный набор карт, парсить per-cell `logs/out/out_*.json` рано по ssh. См.
  [`../tooling/efficient_workflow.md`](../tooling/efficient_workflow.md).
- **Threading:** мелкие (rand/room/maze) `--parallel 64 --threads 1`; крупные (fulfill/iron) `--parallel 4
  --threads 16`. НЕ смешивать. `--build-jobs 64` явно.
- **Baseline для сравнения = #42 (mp2).** «off»-плечо флага (default-off) == #42 → гони только «on»-плечо.
- **Метрика = numTaskFinished** (источник: out_*.json + CSV). Шум: fulfill 1-run ~1-3%, maze/room ±7-14%,
  rand ~1-1.5%. Порог сигнала >2.5% single-run ИЛИ 2 прогона + разброс (НЕ 3-run median).
- **Источник истины = eval-репрезентативные данные.** При расхождении dev↔eval верить eval.

### Сборка/прогон — ТОЛЬКО через `run_remote.sh` (локальный cmake/make запрещён).

## 6. TODO (ранжировано по рычагу; агент: бери верхний, дополняй своими)

> Формат идеи: гипотеза (code-anchor) · флаг default-off · cheap-тест · ожидание.
> ⛔ НЕ предлагать: EXEC-02/03 delay-STOP (дебанк), swap_check/chain_bonus/random_tie (негатив),
> map-name dispatch (нелегально), window>1 universal (config-зависим), chain-push (−50%), MICRO full-MCP.

### TODO-0 ✅ ЗАКРЫТО (2026-06-30, НЕГАТИВ): GG (guidance) ENABLE vs DISABLE для executor
- **Результат:** GG=ENABLE стабильно УХУДШАЕТ PRIORITY_TPG — fulfill-A AVG **−2.70%**, fulfill-B AVG **−0.92%**
  (2 чистых p2-прогона, within-run Δ воспроизвелась; абсолюты шумят ±2.5-3.2%, но разница ENABLE−DISABLE
  устойчива). ENABLE ещё и дороже по RAM (OOM при p4). **GG executor'у НЕ нужен, DISABLE (#42) правилен —
  не включать GG на E-track.** Причина: GG-biased HM искажает priority-distance (порядок по «traffic-lane»,
  не по близости к цели). Разбор — [`results.md`](results.md) §2026-06-30; baseline-строка в `BENCHMARK_BASELINES.md`.
  Остаточный рычаг `use_hm_distance=0` (Manhattan) — см. TODO-2.
- **Механика (верифицировано по коду):** на E-track GG влияет ТОЛЬКО на executor, и ровно одним каналом —
  executor `PRIORITY_TPG::initialize_policy` сам строит GG/Graph/HM (`init_from_shared_env`,
  `executor_priority_tpg_policy.cpp:758`); `compute_priorities`→`distance_to_goal`→`get_hm().get()` (:214) при
  `use_hm_distance=true` (default) даёт **GG-biased расстояние** → priority-sort. GG=ENABLE → HM учитывает
  map-type GG-веса (трафик «по полосам», в обход узких мест); GG=DISABLE → чистый BFS (плоские расстояния).
  Stock TFOG planner и stock scheduler нашу GraphGuidance НЕ читают (grep по `default_planner/` пуст; bridge не
  активируется при `planner.type=DEFAULT`). Если `use_hm_distance=false` (Manhattan) — GG на executor не влияет
  вообще. **#42 шёл с GG=DISABLE** (компилируемый дефолт), ENABLE легален → открытый рычаг.
- **Гипотеза:** GG-biased HM-distance может помочь priority-sort на structured/warehouse (агенты-в-обход
  congestion получают «правильный» порядок), но может и навредить (TFOG-flow vs наш priority-reorder уже в
  трении — §4). Знак неизвестен → чистый A/B.
- **Cheap-тест:** `--env-sweep LORR_GUIDANCE=DISABLE,ENABLE` на fulfill-A/B (+ rand-A регресс-чек) в
  E-track-фрейме. baseline = DISABLE (#42). Сигнал: ENABLE вне шума на fulfill → GG нужен (сменить дефолт #42
  на ENABLE); в шуме/регресс → GG не нужен, оставить DISABLE.

### TODO-1 ⭐ Warehouse-flow: гейт агрессивности priority-reorder по observable congestion (НЕ map-name)
- **Гипотеза:** priority near-goal-first ломает TFOG-aisle-flow на fulfill/room (−0.42). На плотных
  структурированных зонах надо БЛИЖЕ к plan/staged-order (как starter-FIFO), на open — full priority.
- **Где:** `next_command` priority-sort (:1301) + fixpoint (:1349). Сигнал: локальная плотность агентов
  (occupancy в радиусе), или доля staged-front == FW, или congestion. Флаг `LORR_PRIORITY_TPG_FLOW_GATE`.
- **Cheap-тест:** fulfill-B/C + rand-A в E-track-фрейме; ищем fulfill↑ БЕЗ rand-A↓.
- **Риск:** не потерять rand-A edge. Тот же класс, что orz/bos исторический регресс — трудно, но это ПРИЗ.

### TODO-2 ⭐ Manhattan vs HM на E-track (use_hm_distance) — родственно TODO-0
- **Закрыто по коду (was «static или DHM?»):** `get_hm()` возвращает **статичный base-`HeuristicMatrix`**
  (`g_hm`, `heuristic_matrix.cpp:1785`), НЕ congestion-DHM. DHM (`get_dynamic_hm()`) — отдельный singleton,
  читает его ТОЛЬКО планер EPIBTX (`async_step_planner.cpp:444`), executor его не касается. DHM-лямбды
  (`dijkstra_lambda=6.0`, `stuck_lambda=3.0`) в priority-distance executor'а НЕ протекают. Единственный bias в
  этом HM — **GG-веса при `guidance.type=ENABLE`** (см. TODO-0). При DISABLE HM = чистый BFS.
- **Гипотеза:** `use_hm_distance=false` (Manhattan) убирает И HM-форму, И GG-bias из priority. Комментарий
  рядом с дефолтом (`config.hpp:2372`) утверждает, что на старом 3-run dev-sweep Manhattan был ≈ HM (−0.7%, в
  priority важна относительная упорядоченность, не абсолют) — но на fulfill+E-track не мерили.
- **Где:** флаг УЖЕ есть — `LORR_PRIORITY_TPG_USE_HM=0` (Manhattan) vs `=1` (HM). Связка с TODO-0: 3 точки —
  `(USE_HM=1, GG=DISABLE)` = #42 baseline, `(USE_HM=1, GG=ENABLE)` = GG-эффект, `(USE_HM=0)` = ни HM, ни GG.
- **Cheap-тест:** `--env-sweep LORR_PRIORITY_TPG_USE_HM=0,1` на fulfill-B/C + rand-A в E-track-фрейме.
  Если Manhattan > HM на fulfill → HM-bias подтверждён, ставить Manhattan (или гейтить). (Research: на
  СТАРОМ dev-фрейме Manhattan был −0.7%, но fulfill+E-track не мерили — мерить заново.)

### TODO-3 Снизить optimistic-GO на warehouse ([Invalid Actions] на всех fulfill)
- **Гипотеза:** на fulfill PRIORITY_TPG много «GO→downgrade-W» (агенты прут к целям, клогают aisle). НЕ
  минимизировать errors ради errors (−27% over-STOP урок!), а целить ПРИЧИНУ клога: возможно predict_resolve
  (:623) пропускает класс warehouse-конфликтов, или committed_in_flight (:1318) слишком оптимистичен.
- **Cheap-тест:** трейс fulfill-B (LORR_VERBOSE_TRACE) — где рождаются downgrade'ы; точечный фикс под флагом.

### TODO-4 room/orz/bos flow-слабость (тот же класс, −0.10..−0.14 each) — побочно к TODO-1.
### TODO-5 maze-A аномалия (мы 93 vs 125-134; но maze-B берём) — разобрать специфику maze-A.
### TODO-6 (если TODO-1..3 не дали) — новый idea-gen Workflow с УЗКИМИ промптами (прошлый high-ceiling
  упал — агенты застряли на слишком широких вопросах + конкуренция за ресурсы с бенчами; делать 1 вопрос/агент,
  без параллельных бенчей).

## 7. ПРОМПТ ДЛЯ АГЕНТА (можно дать как есть)

```
Ты улучшаешь Execution-Track executor (PRIORITY_TPG) в LORR26_Straple. Цель: ПОБИТЬ #42 (4.351) на
E-track eval. Код — источник истины (читай тела функций, не комментарии).

1. Прочитай ВЕСЬ solution/readme/executor/E-TRACK_HANDOFF.md (этот файл) + eval_competitor_analysis.md +
   execution_track_research.md (§«Уже пробовали» — НЕ повторять) + результаты в results.md/loop_ideas.
2. Возьми верхний открытый TODO (§6) ИЛИ сгенери свою code-grounded идею (с file:line). Запиши гипотезу
   в §6 (если новая) ДО эксперимента.
3. Имплементируй под env-флагом DEFAULT-OFF (byte-identical при off), стиль файла, через run_remote
   собери (компилируется?).
4. ⚠ ТЕСТИРУЙ В РЕАЛЬНОМ E-track-ФРЕЙМЕ (§5): --planners DEFAULT --schedulers DEFAULT --guidances DISABLE
   --executors PRIORITY_TPG, mode=DEFAULT, на fulfill-B/C + rand-A (warehouse-рычаг + регресс-чек). НЕ в
   dev-фрейме MSEPIBTX/TOPK/GG — он даёт ложный сигнал (мы так слили max_passes).
5. Сравни с #42-baseline (off-плечо). Реальный плюс вне шума на eval-репрезентативных картах → кандидат.
   Регресс/шум → откат, запиши негатив (тоже знание).
6. ДОПИШИ результат в §8 «Лог экспериментов» (дата, флаг, команда, числа по картам, вердикт + ПРИЧИНА по
   данным). Новые идеи → в §6 TODO. Не трогай #42-конфиг, пока нет РЕАЛЬНОГО E-track-выигрыша.
7. Луп: следующий TODO. Стоп — только по явному «стоп» или когда рычаги исчерпаны (тогда отчёт).

Жёсткие правила: сборка/прогон ТОЛЬКО через scripts/run_remote.sh; не map-name dispatch; не разрушительные
обходы; eval-данные > dev-прогон; не повторять already-failed.
```

## 8. Лог экспериментов (агент дописывает СЮДА)

| дата | идея/флаг | фрейм | карты | результат vs #42 | вердикт |
|---|---|---|---|---|---|
| 2026-06-30 | max_passes 2→4 | E-track eval (#53) | все 11 | −0.11 (fulfill-B −6.6%) | ❌ регресс, откачен |
| 2026-06-30 | age_weight {0,10,40} | dev (MSEPIBTX/TOPK/GG) | dense | age=10 оптимум | priority-веса исчерпаны |
| 2026-06-30 | **GG ENABLE vs DISABLE** (`--guidances`) | E-track-фрейм (p2, 2 чистых прогона) | fulfill-A/B | A AVG **−2.70%**, B AVG **−0.92%** (within-run Δ устойчива) | ❌ GG не нужен, DISABLE(#42) правилен; ENABLE дороже RAM (OOM при p4); см. results.md 2026-06-30 |
| _след. агент дописывает ниже_ | | | | | |
