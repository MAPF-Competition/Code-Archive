# EPIBTX operation-metric research (planning-39)

Ветка: `planning-39/epibtx-op-metric-neutral`. Начато 2026-07-09.

## Цель
Исследовать метрику **операций** в EPIBTX (как планер оценивает и выбирает op —
последовательность примитивных действий Forward/Rotate/Wait на горизонте depth).
Вопрос: не вредит ли то, что операция поощряется/штрафуется в зависимости от того,
из чего она состоит (повороты/движение vs просто WAIT), и вклад суммы весов рёбер.
Хотим, чтобы WAIT («WWW») был так же приемлем, как «CCF», если ехать некуда — пусть стоит.

## Оси эксперимента
- **Phase 0 — baseline.** Текущий EPIBTX как есть.
- **Phase 1 — no op-type reward.** Убрать вклад в метрику операции, зависящий от ТИПА
  действий (bonus за движение/повороты, штраф/бонус WAIT и т.п.). Под флагом, default-off.
- **Phase 2 — no edge-weight sum.** Дополнительно убрать из метрики операции сумму весов
  рёбер (graph-guidance / op_weight по действиям). Под флагом, default-off.
- Вывод: как лучше всего оценивать операции.

## Конфиг (решение юзера)
- **Shipped default (per-map overrides ON).** `--planners EPIBTX`, остальное — компилируемый
  флагман (scheduler TOPK_HUNGARIAN_GREEDY·BACKGROUND, executor PRIORITY_TPG, guidance GG
  ENABLE). Малые карты → override SYNC_STEP (simple/tunnel/rand +depth4), крупные → STEP d3.
- **Ticks = 10000** везде (стандарт проекта). Plan-budget = табличные дефолты (fulfill-A 5000,
  bos 1500, orz 3000). Delay — реальный pDelay. `PULL_JSON=1` (нужны out.json для визуализации).
- Реальный конфиг каждой ячейки читаю из `out.json["config"]`, не по памяти.

## Threading (по размеру карты)
- dense (малые) → `--parallel 64 --threads 1`
- fulfill-A / bos / orz (крупные) → `--parallel 2 --threads 16`

## Архивирование логов
После КАЖДОГО прогона `logs/` целиком (вкл. `out/*.json`) копируется в
`bench_results/2026-07-09_epibtx_op_metric/<phase>/`. `logs/` перезатирается следующим
прогоном — архив остаётся для визуализации.

## Baseline-ориентиры из .md (сверка; конфиги могут отличаться по threading)
- fulfill-A: EPIBTX d3 STEP ≈ **23249** (p4×t16, 2026-07-08, `planners/baselines_maps.md`).
- orz: EPIBTX STEP p2×t16 ≈ **6140**; EPIBTX SYNC_STEP p2×t16 ≈ 6303 (2026-07-04). Текущий
  orz-override = throttle (S-track only) → в COMBINED пойдёт **STEP** → сверять с 6140.
- bos: EPIBTX флагман p4×t16 ≈ **14554** (throttle-off baseline, `baselines_solvers.md`).
- dense Σ: ориентир из scheduler/heuristics baselines (заполню фактикой после прогона).

---

## 🔬 HANDOFF — для следующего агента (продолжить ресёрч objective/операций EPIBTX)

> ⚡ ОБНОВЛЕНО 2026-07-09 (вторая сессия): КОРЕНЬ ПЕРЕДИАГНОСТИРОВАН и ПОЧИНЕН. Прежний диагноз
> «diagonal axis-tie livelock» ОПРОВЕРГНУТ target-trace'ом. Истина: **AT-GOAL SPIN** — при цели
> под ногами early-hit даёт dist=0 всем стационарно-стартующим op, `−desired` берёт
> движение-тяжёлый спекулятивный разворот → холостая пара R↔C на каждом errand'е.
> **Фикс найден и 2-run-подтверждён: `hit_tail_mode=3`** (next-wp penalty-only, дефолт ветки):
> hit-op с retreat-хвостом (уводящим от `targets[1]`) получает +1 HM-юнит; драйв-к-следующему
> выигрывает ничьи через индекс БЕЗ score-инфляции. Dense 2-run: simple +10.9 / maze +3.8 /
> tunnel +1.1 / room +1.0 / rand +1.05 / **Σ +1.47%** — все семейства в плюсе в обоих прогонах.
> ⚠ mode2 (с reward −1) НЕ включать: score-инфляция валит разреженный maze до −12.7%.
> Незакрыто: (1) big-валидация fulfill-A/bos/orz (0,3) — запущена, смотри последнюю секцию журнала;
> (2) один SIGSEGV maze-600 в прогоне B (арм obj_profile mode1, heap-corruption класс,
> НЕ воспроизвёлся в 5 последующих dense-прогонах — следить); (3) после big: results.md +
> baselines + PR (planning-39). Журнал по датам ниже — там вся аргументация.

### Миссия
Улучшить **выбор операций и МЕТРИКУ** в EPIBTX (`get_smart_dist_IMPL`), чтобы агенты **ходили лучше**:
выше throughput, меньше холостых кручений (R↔C) и простоя. Эталонный микро-кейс — **simple-1**
(1 агент, 3×3, ноль congestion): смотри КАК ОДИН агент решает задачу — там любой артефакт скоринга виден
чисто, без координации/шума.

### Режим работы (ВАЖНО — отличается от обычного протокола проекта)
- Это **РЕСЁРЧ**: **МЕНЯЙ objective НАПРЯМУЮ, НЕ прячь за default-off флагами / if'ами** (юзер явно:
  «не нужно if'ать такие штуки, сейчас мы делаем ресёрч»). Цель — найти ПРАВИЛЬНУЮ формулу; аккуратно
  вшить (флаг/гейт) — потом. Существующие research-флаги (op_type_neutral, leading_rotate_penalty,
  momentum_bonus, terminal_facing_bonus, obj_profile_*) можно рвать/переписывать.
- **Смотри ПО КАЖДОМУ тесту, НЕ на Σ.** Где-то +, где-то −; разбирай КАЖДЫЙ класс (simple/tunnel/maze/
  room/rand) И per-cell. Σ маскирует map-split (напр. leading_rotate: structured + / rand −27%). Именно
  разложение по тестам → понимание, что докручивать. Инструмент: **`analyze.py <csv> [knob]`** (в этой
  папке) — per-cell + per-maptype с F/rot/W + **delay% + planned-wait% + dead%**.
- Прогон (всегда 10k тиков, dense = simple+tunnel+maze+room+rand):
  `./scripts/run_remote.sh --scenario dense --planners EPIBTX --steps 10000 --parallel 64 --threads 1 --build-jobs 64 [--env-sweep KNOB=a,b]`.
  Архивируй `logs/` (с out.json) в `bench_results/<этой папки>/NN_<focus>/` после КАЖДОГО прогона.
- Шум dense: Σ ~2.5% between-run; per-cell maze/room/simple шумят (maze ±7-14%), rand низкошумный
  (~0.5-1%, самый надёжный сигнал). Вывод — вне шума ЛИБО within-run A/B (env-sweep) + согласованность per-cell.

### Как устроен objective СЕЙЧАС (источник истины — код, не этот текст: перечитай функции)
- `solution/src/planner/epibtx/epibtx_score.cpp::get_smart_dist_IMPL`: `base = HM(endpoint, target)` —
  **facing-agnostic grid-HM (ИГНОРИТ направление агента**, `heuristic_matrix.hpp:264`; даже rotation-aware
  добавляет лишь геометрический L-поворот, не зависящий от текущей ориентации). Дальше congestion/tflow/
  compress-члены (все default-off, КРОМЕ `dist_compress` mode2 log1p на RANDOM — драйвер rand!), затем
  `dist = dist·ops_count − desired`.
- `−desired` = тай-брейк по ИНДЕКСУ операции; индекс задаёт сортировка пула в
  `solution/src/planner/epibt/operations.cpp::get_operation_weight` (FORWARD +10·earliness / WAIT −3 /
  ROTATE −2 → движение-тяжёлые op'ы = высокий индекс). op0=WWW (baseline в update_score).
- `update_score`: `diff = smart_dist(r,0) − smart_dist(r,desired)` → objective = **endpoint-прогресс +
  op-type-index тай-брейк**. base-магнитуда сокращается в diff (реально считается ПРОГРЕСС).

### КОРЕНЬ проблемы (подтверждён trace'ом — см. журнал 2026-07-09)
Facing-agnostic HM + receding-horizon ⇒ objective **НЕДООПРЕДЕЛЁН**: много op'ов → один endpoint → ничьи.
Для **диагональной** цели обе L-оси равны по HM ⇒ планер флип-флопит ось между тиками ⇒ **R↔C осцилляция
на месте (livelock)**. На simple-1 — ЧИСТЫЙ артефакт (trace: t10 план на юг к (2,0), t20 на восток к (0,2),
цель та же, forward НЕ исполнен). НЕ scheduler (`reassignment_rate=0`), НЕ multi-pass, НЕ delay (3.3%,
сидирован, идентичен). Простой/кручения = **PLANNER-CHOICE** (`planned_wait_share` 9%→56% при снятии тай-брейка).

### Что УЖЕ РЕФУТИРОВАНО (НЕ повторять)
| попытка | итог |
|---|---|
| op_type_neutral (убрать op-type reward) | **−41%** — тай-брейк движения НЕСУЩИЙ; без него планер планирует WAIT (dawdle) |
| solve_passes 1/2/4 | multi-pass НЕ причина (−3%, rot не меняется) |
| momentum / terminal_facing как BOUNDED (÷ops_count) тай-брейки | rot НЕ меняется — слабый smart_dist-тай-брейк НЕ доходит до выбора (op_inherit/construction доминируют) |
| profile discounted `Σγ^(k-1)Δ[k]`, γ<1 (front-load) | myopic, монотонно ХУЖЕ; uniform (γ=1=Σ Δ=d_start−d_end) лучший, но = существующий endpoint |
| leading_rotate_penalty | map-split (tunnel/maze/room +2..5%, rand −12..27%); юзер отверг map/cell-гейты |

### ПЕРСПЕКТИВНОЕ / ОТКРЫТОЕ (копать сюда)
1. **profile uniform дал +5% на structured + simple-1 rot 42→37% / finished 78→83**, НО спутано bypass'ом
   (mode обходил compression на rand → −27.5% И op_inherit). **Первое дело:** ИНТЕГРИРОВАТЬ profile
   (заменять `base`, НЕ bypass → пайплайн/compression применяется). Тогда uniform ДОЛЖЕН стать ≡ baseline
   (sanity) → значит exp-1 +5% = артефакт обхода. **Изолируй:** `LORR_EPIBTX_INHERIT_BONUS=0,4` — вдруг
   op_inherit (default 4) ВРЕДИТ structured (тогда это отдельный рычаг, а не objective).
2. **profile-as-TIE-BREAK, а не as-objective:** держи `base=d_end` (доказанно лучший), а Δ-профиль применяй
   ТОЛЬКО для разрешения endpoint-НИЧЬИХ — в пользу немедленного/монотонного прогресса — но в **ДОСТАТОЧНОЙ
   шкале** (НЕ ÷ops_count, иначе не дойдёт, см. рефут momentum). Целочисленные комбайнеры: first-step-bonus
   `base=d_end−β·[Δ1>0]`, penalize-backward `base=d_end+κ·back_dist` (β,κ ∈ {1,2}).
3. **Детерминированный axis-commit** для диагональных целей: чтобы планер выбирал ОДНУ ось стабильно (не
   флип-флоп), без вреда rand-reroute. terminal_facing (доминирующая ось) частично это делал; углубить.
4. terminal_facing ≈ 0.5 — gate-free мелкий broad + (rand 4/4 ячейки +1..3%); нужен 2-run confirm.

### Инструменты диагностики
- **Trace op-выбора:** `--env-sweep LORR_EPIBTX_TRACE=1 --env-sweep LORR_EPIBTX_TRACE_TICK_TO=200` на
  `--scenarios simple-1 --parallel 1 --steps 300` → лог `logs/runs/run_*.log`, строки
  `[epibtx t=N] === SOLVE END === final desires: r=0 op=RFF` = ВЫБРАННАЯ op по тикам (так найден livelock).
- **out.json метрики (добавлены этой сессией):** `metrics.motion.action_{forward,rotate,counter_rotate,wait,delay}_share`
  (delay ОТДЕЛЬНО от W!) + `metrics.motion.action_series` (per-tick кривые F/R/C/W/delay, viewer
  `scripts/metrics_viewer.html` рисует). Всегда разделяй `planner.planned_wait_share` (планер сам) vs
  `motion.action_delay_share` (симулятор).
- **Реконструкция позиций** из `actualPaths` (out.json): start + интегрирование действий, конвенция
  0=E/1=S/2=W/3=N, R=+1/C=+3 (см. журнал simple-1 разбор).
- **Baseline-якоря (dense, EPIBTX, 10k, p64t1):** Σ≈96000; simple≈1050, tunnel≈4800, maze≈12000,
  room≈20200, rand≈58000. simple-1 ≈ 80 finished, F38%/rot42%/W20%/delay3.3%.

### Состояние кода (стартовая точка; МОЖНО переписывать)
- `epibtx_score.cpp`: 4 research-флага (op_type_neutral, leading_rotate_penalty, momentum_bonus,
  terminal_facing_bonus) + `obj_profile` (сейчас discounted-bypass, mode default 0=off → флагман
  байт-идентичен). Ими же управляют config.hpp (поля + kDefaults), config.cpp (env + dump),
  motion_metrics.cpp (build_config_json + action-метрики). **Новый параметр → все 4 места, иначе CSV-колонка пустая.**
- **Незакончено:** exp-2 (интеграция profile + integer-комбайнеры) — было прервано на переписывании блока
  `get_smart_dist_IMPL:71-118`. Именно это — следующий шаг (см. «Перспективное» п.1-2).

---

## Журнал

### 2026-07-09 — Phase 0 baseline: ЗАПУЩЕН
Команды:
```
./scripts/run_remote.sh --scenario dense --planners EPIBTX --steps 10000 --parallel 64 --threads 1 --build-jobs 64
./scripts/run_remote.sh --scenarios fulfill-A bos orz --planners EPIBTX --steps 10000 --parallel 2 --threads 16 --build-jobs 64
```
Статус: **dense — ГОТОВ (rc=0, 50/50, RAM пик 6.3ГБ)**; big (fulfill-A/bos/orz) — запущен следом.

**Phase 0 baseline dense — Σ finished = 96731** (архив: `00_baseline_dense/`, 516M, с out.json).
Ground-truth конфиг из CSV: planner EPIBTX; mode SYNC_STEP (simple/tunnel/maze/room), STEP (rand);
depth 3; `op_weight_lambda=0`, `gait_tiebreak=0`, `obj_path_progress=0`, `idle_tail=0`,
`f_streak=0` — **type-reward knobs все OFF**; dist_compress mode2 (RANDOM-only gate); track COMBINED.

Per-cell finished (baseline): rand-C 24745, rand-A 14581, rand-D 12757, rand-B 6520; room-800 2765,
room-700 2438, room-600 2414, room-500 2108, room-400 1981, room-300 1850, room-250 1528, room-A
1494, room-150 1459, room-100 1439, room-B 834, room-1 10; maze-80 1772, maze-120 1313, maze-200
1311, maze-50 1182, maze-300 1171, maze-40 1067, maze-160 961, maze-B 877, maze-400 810, maze-500
598, maze-600 513, maze-A 399, maze-1 19; tunnel-10 534, tunnel-12 537, tunnel-8 532, tunnel-14 499,
tunnel-18 483, tunnel-16 462, tunnel-20 433, tunnel-4 370, tunnel-22 351, tunnel-24 254, tunnel-2
211, tunnel-26 121, tunnel-28 0; simple-4 180, simple-3 171, simple-5 157, simple-6 153, simple-2
131, simple-7 126, simple-1 80, simple-8 30.

### 2026-07-09 — КОД: где реально «поощрение по типу операции» (верифицировано по коду)
Оба явных knob'а (`gait_tiebreak`, `op_weight_lambda`) выключены дефолтом. Реальный type-reward — в
генераторе операций **`solution/src/planner/epibt/operations.cpp::get()`**:
- `get_operation_weight(op)` = Σ по шагам: `FORWARD +10·(len−d+1)`, `WAIT −3·(len−d)`,
  `ROTATE/CROTATE −2·(len−d)`. `stable_sort` по нему ↑ → движение-тяжёлые операции получают
  ВЫСОКИЙ индекс, wait/rotate — низкий.
- Блок `// add WWW`: all-wait форсится в **индекс 0**.
- `epibtx_score.cpp:776`: `dist = dist * ops_count − desired` → при равной HM-дистанции ВЫШЕ
  индекс = меньше dist = **предпочтительнее** ⇒ движение выигрывает ничьи у WAIT; WWW (0) проигрывает.
- `verify_operation` отбрасывает операции, кончающиеся поворотом, RC/CR (undo), RRR, WC — доп. type-фильтр.
- `op_weight_lambda`-добавка (Σ `get_graph().get_weight` по рёбрам op, epibtx_score.cpp:445) = **0** → неактивна.
- HM по умолчанию **grid-режим, ИГНОРИТ повороты** (heuristic_matrix.hpp:264) → чистый разворот
  на месте НЕ меняет base ⇒ разворот-vs-WWW решается именно type-тай-брейком выше.

**Вывод по дизайну:**
- **Phase 1 (no op-type reward)** = нейтрализовать `get_operation_weight` (type-agnostic ordering),
  чтобы движение не предпочиталось WAIT при равной дистанции. Флаг default-off, reversible.
- **Phase 2 (no edge-weight sum)** = `op_weight_lambda`-term уже 0 (буквальное «убрать» = no-op) →
  трактовка уточняется с юзером (полное удаление `get_operation_weight` / невзвешенная HM / подтвердить no-op).

### 2026-07-09 — Phase 0 baseline BIG: ГОТОВ (rc=0, RAM пик 96ГБ, bos не упал)
Архив: `00_baseline_big/` (442M, с out.json). Ground-truth конфиг: STEP d3, `op_weight_lambda=0`
(вкл. fulfill-A warehouse!), `gait_tiebreak=0`, `anf=1` (throttle S-track → в COMBINED НЕ применяется),
track COMBINED.

| карта | finished | thr | rotate_share | wait_share | motion_ratio | .md-ориентир | вердикт |
|---|---:|---:|---:|---:|---:|---|---|
| fulfill-A | **23129** | 2.313 | 0.248 | 0.160 | 0.579 | EPIBTX d3 STEP 23249 (p4×t16) | −0.5% = **в шуме** ✓ |
| bos | **15229** | 1.523 | 0.133 | 0.246 | 0.595 | EPIBTX 14554 (p4×t16, throttle-off) | +4.6% (threading+код), близко |
| orz | **8068** | 0.807 | 0.137 | 0.094 | 0.759 | EPIBTX STEP p2×t16 6140 (2026-07-04) | +31% — .md-строка старая (f_edge51/lazy-opmap) → новый baseline |

**Итог сверки:** fulfill-A точно совпал с .md; orz/bos — код ушёл вперёд с 2026-07-04, записываю
новые baseline-строки. Все rc=0.

### 2026-07-09 — Phase 2 target `op_weight_lambda`: ПОДТВЕРЖДЁН no-op на всех картах
Ground-truth: `config.planner.epibt.op_weight_lambda = 0` на ВСЕХ ячейках (dense + fulfill-A/bos/orz).
Блок в `epibtx_score.cpp:446` (`if (op_weight_lambda > 0.0)`) не исполняется → «убрать сумму весов
рёбер графа» = байт-в-байт baseline. Phase 2 = подтверждение no-op (без полного отдельного бенча),
если только юзер не захочет мерить его ВКЛЮЧЕНИЕ.

### 2026-07-09 — Phase 1 (op_type_neutral): РЕАЛИЗОВАНО + ЗАПУЩЕНО (dense A/B)
Порядок по юзеру: сначала эксп «убрать get_operation_weight» (это Phase 1), потом op_weight_lambda.
**Изменение (флаг `LORR_EPIBTX_OP_TYPE_NEUTRAL`, default false → байт-в-байт):**
- `operations.cpp::get()`: при флаге `get_operation_weight` возвращает 0 → `stable_sort` = no-op →
  пул в порядке генерации; убирает ранжирование операций по типу содержимого. `// add WWW` (op0=WWW)
  сохранён — он baseline в `update_score` (`diff = smart_dist(r,0) − smart_dist(r,desired)`).
- config.hpp (поле + kDefaults), config.cpp (env-parse + dump_config), motion_metrics.cpp
  (build_config_json → колонка `config.planner.epibtx.op_type_neutral`).
- Файлы: solution/src/planner/epibt/operations.cpp, solution/src/utils/config.{hpp,cpp},
  src/motion_metrics.cpp.

Команда (within-run A/B, гасит between-run шум):
```
./scripts/run_remote.sh --scenario dense --planners EPIBTX --steps 10000 --parallel 64 --threads 1 \
    --build-jobs 64 --env-sweep LORR_EPIBTX_OP_TYPE_NEUTRAL=0,1
```
### 2026-07-09 — Phase 1 РЕЗУЛЬТАТ (dense A/B, within-run): −40.79% ❌ КРУПНЫЙ РЕГРЕСС
Архив: `01_optype_neutral_dense/` (832M, out.json флаг 0 и 1). Компиляция ✓, крашей нет
(shift-closure устоял). within-run flag0 Σ=96556 ≈ отдельный baseline 96731 (−0.18%) → A/B чистый.

| метрика | flag0 (baseline) | flag1 (op_type_neutral) | Δ |
|---|---:|---:|---:|
| Σ finished (50 ячеек) | **96556** | 57172 | **−40.79%** |
| mean rotate_share | 0.289 | 0.101 | −65% (кручений втрое меньше) |
| mean wait_share | 0.315 | **0.785** | +149% (агенты СТОЯТ) |

Разброс по группам (flag1 vs flag0): maze/tunnel **−82..−99%** (wait→0.93-0.99, полный gridlock),
room **−54..−73%**, rand **−16..−22%**, simple **−14..−50%**. Хуже всего — тесные структурные карты.

**ВЕРДИКТ: «поощрение по типу операции» (движение≻WAIT при равной HM-дистанции) — LOAD-BEARING,
не артефакт.** Механика: `get_operation_weight`-сорт + `−desired` тай-брейк толкают агента ДВИГАТЬСЯ
на op-ничьих. Уберёшь → «если нужно стоять пусть стоит» вырождается в «стоит ВСЕГДА» → флот застревает.
Поведенческая цель (↓кручения) достигнута — rotate_share 0.29→0.10 — но кручения оказались
ПРОДУКТИВНЫМИ (префиксы планов движения в receding-horizon), а не мусором. Их замена на WAIT рушит throughput.

Статус: **big A/B (fulfill-A/bos/orz) запущен** — подтвердить знак на warehouse/city/game + out.json.

### 2026-07-09 — Phase 2 переопределён: измеряем ЭФФЕКТ op_weight_lambda (по выбору юзера)
`op_weight_lambda` уже =0 на всех 106 ячейках (верифицировано) → «убрать» = no-op. Юзер выбрал
вместо этого **измерить эффект включения**: помогает ли / вредит ли Σ весов рёбер операции в метрике.
- Член: `epibtx_score.cpp:446` `dist += λ·Σ_d get_weight(prev, op[d])` (agg=SUM), где вес =
  GraphGuidance-вес ребра (graph.cpp:52, `gg.get`, масштаб ~0.5). Добавляется ДО `dist·ops_count`.
- Env: `LORR_MSEPIBTX_OP_WEIGHT_LAMBDA` (config.cpp:285; несмотря на имя MSEPIBTX — применяется к
  planner.epibt, читается EPIBTX). Референс-значения в истории: 0.3, 1.0.
- **Sweep `0,1,4`** (0=baseline, 1=референс-вкл, 4=тяжёлый для теста «вдруг вредит»). agg=SUM (default).
- ⚠ Док-расхождение: `planner_modes.md:195` пишет «kDefaults op_weight_lambda=1» — код и ground-truth =0
  (док устарел, сообщено).
- Команды (после big A/B, серийно):
  - dense: `--scenario dense --planners EPIBTX --steps 10000 --parallel 64 --threads 1 --build-jobs 64 --env-sweep LORR_MSEPIBTX_OP_WEIGHT_LAMBDA=0,1,4`
  - big: аналогично `--scenarios fulfill-A bos orz ... --parallel 2 --threads 16 ...` (λ-набор по итогу dense)

Статус: Phase 1 big A/B считается; Phase 2 dense-sweep — следом.

### 2026-07-09 — Phase 1 big A/B РЕЗУЛЬТАТ (fulfill-A/bos/orz): регресс мягче, но всюду минус
Архив: `01_optype_neutral_big/` (882M, out.json флаг0/1). rc=0/0 (без крашей), RAM пик 148ГБ.

| тест | baseline | neutral | Δ% | rotate_share | wait_share |
|---|--:|--:|--:|--:|--:|
| fulfill-A | 23355 | 19450 | **−16.7** | 0.244→0.209 | 0.160→0.282 |
| bos | 15132 | 14037 | **−7.2** | 0.135→0.123 | 0.246→0.301 |
| orz | 8189 | 7232 | **−11.7** | 0.135→0.130 | 0.090→0.178 |

within-run flag0 ≈ отдельный baseline (23355≈23129, 15132≈15229, 8189≈8068 — шум). Знак −
подтверждён на всех 7 классах карт: тесные −60..−92%, открытые/крупные −7..−17%.

### 2026-07-09 — КОРЕНЬ «кручений» ВЕРИФИЦИРОВАН по траектории (запрос юзера) + фикс
Юзер: на simple-1 (ноль congestion) baseline≠neutral не должно бы; подозрение — агент выбирает
WAIT/поворот когда цель перед ним и тупо застревает. **Проверка по actualPaths (архив
01_optype_neutral_dense/out/out_simple-1_..neutral=0.json), agent0:**
```
(W 10, R 10, C 10, F 10, R 10, C 10, F 10, R 10, W 14, F 6) ...
```
= **R,C,R,C** — rotate затем counter-rotate (нетто-ноль поворот) = осцилляция «туда-сюда».
- `verify_operation` (operations.cpp) отбрасывает R-C ВНУТРИ одной op, но **между тиками** нет:
  receding-horizon перепланирует каждый boundary, лучший «план движения» меняет направление
  (реактивный thrash при delay/смене цели) → tick1 крутит R, tick2 крутит C обратно.
- Aggregate подтверждает: simple-1 baseline F38%/**rot42%**/wait20% (spins!), neutral F38%/rot31%/
  **wait30%** (стойло) — оба тратят ~пол-действий не на forward. neutral режет повороты, но
  заменяет их на WAIT (не на forward) → −37%.
- Почему blanket-подход не тривиален: op, реально едущая ([R,F,F]), имеет НИЖЕ HM, чем WWW →
  выигрывает независимо от штрафа; осцилляция кросс-тиковая (каждый тик план «поехать» валиден).

**Фикс (реализован, default-off): `leading_rotate_penalty`** (флаг `LORR_EPIBTX_LEADING_ROTATE_PENALTY`).
Штраф в HM-шкале операциям, чей ПЕРВЫЙ ход — поворот (op[0] ∈ {ROTATE, COUNTER_ROTATE}).
- Реально едущая op (ниже endpoint-HM) всё равно выигрывает → НЕ стойло (в отличие от op_type_neutral).
- При равной endpoint-дистанции (спекулятивный поворот vs WAIT/forward-first) агент предпочтёт
  НЕ крутиться в этот тик → гасит speculative-повороты и кросс-тиковую R↔C осцилляцию.
- Малый λ (< HM-выигрыша forward) сохраняет ПРОДУКТИВНЫЕ повороты (нужные, чтобы повернуть к цели),
  режет только «холостые». Матчит «не поощрять повороты, если надо стоять — пусть стоит».
- Файлы: epibtx_score.cpp (после op_weight-блока), config.{hpp,cpp}, motion_metrics.cpp.
- **Тест: dense only** (запрос юзера «туда копаем»), sweep `LORR_EPIBTX_LEADING_ROTATE_PENALTY=0,0.5,1,2`.
- Метрики успеха: ↓rotate_share И ↑(или ≥) finished (в отличие от neutral, где finished рухнул).

Прим.: Phase 2 (op_weight sweep) прерван на 72/150 при пивоте — не критично (op_weight=0 no-op подтверждён).

### 2026-07-09 — leading_rotate_penalty sweep (dense): MAP-SPLIT, гейт откачен по просьбе юзера
Архив: `03_leading_rotate_penalty_dense/`. Σ dense: λ0=95510, λ0.5=95643 (+0.14), λ1=89754 (**−6.0**),
λ2=80191 (**−16.0**). Режет повороты (mean rot 0.384→0.355), но throughput падает. **Map-split:**

| тип | λ1 Δ% | λ2 Δ% | вывод |
|---|--:|--:|---|
| tunnel | **+4.7** | +1.9 | штраф помогает (структура) |
| maze | **+3.3** | +3.0 | помогает |
| room | +2.0 | 0.0 | мягко помогает |
| simple | −1.1 | +0.8 | шум |
| rand | **−11.7** | −27.3 | ВРЕДИТ (открытая, повороты=re-routing) |

Гипотетич. RANDOM-off гейт → Σ +1.04%. **Гейт реализован и ОТКАЧЕН по просьбе юзера** («не надо гейт,
копать дальше»). `leading_rotate_penalty` (без гейта) оставлен default-off как исследовательский рычаг.

### 2026-07-09 — КОРЕНЬ НАЙДЕН: facing-agnostic HM → безразличие к финальному направлению
Юзер: «simple-1 по скору должен быть одинаков». Копнул в simple-1:
- **simple-1 = 1 агент (teamSize 1) на 3×3 пустой карте**, agentCounter 10. Ноль congestion.
- actualPaths agent0: R:221, C:213 (**434 поворота**) vs F:395, W:202. Действия
  `W,R,C,F,R,C,F,R,W,F,F,W,F...` = **R,C** осцилляция (rotate→counter-rotate, нетто-ноль).
- Реконструкция vs task0=(0,0),(0,1),(0,2) [прямая на восток, агент уже лицом E]: агент вставляет
  R,C перед каждым F — 100% холостые повороты. `planned==actual` (не delay-артефакт).
- **Корень (по коду):** HM в ОБЕИХ модах facing-agnostic. grid (default): `max(manhattan, block_dist)`,
  игнорит повороты. rotation-aware: `+L-поворот` но по ГЕОМЕТРИИ (dr,dc клеток), **НЕ зависит от
  текущей ориентации агента** (heuristic_matrix.hpp:264-266,322). ⇒ objective op = endpoint-CELL
  дистанция, безразличен к тому, каким направлением агент ЗАКОНЧИТ ход. Финальное направление —
  свободная переменная, выбирается произвольным тай-брейком (`−desired`) → между тиками флип-флопит
  (R потом C) → «кручения туда-сюда».
- Почему blanket leading_rotate_penalty не корневой фикс: он давит СЛЕДСТВИЕ (повороты), а не причину
  (facing-indifference); на rand режет нужное re-routing.

**Фикс-направление (корневой):** дать objective предпочтение ЗАКАНЧИВАТЬ ход направлением К ЦЕЛИ
(terminal-facing alignment, bounded тай-брейк, не перебивает HM) → направление сходится к goal-ward →
повороты становятся ЦЕЛЕНАПРАВЛЕННЫМИ (не осциллируют) → forward следующим тиком. Это «не крутиться
туда-сюда» через устранение причины, а не штраф следствия. Trace op-выбора на simple-1 запущен для
подтверждения точного механизма флип-флопа.

### 2026-07-09 — TRACE ПОДТВЕРДИЛ: diagonal axis-tie livelock (planner, НЕ scheduler)
Trace op-выбора simple-1 (`LORR_EPIBTX_TRACE=1`, лог `logs/runs/run_simple-1_..trace=1.log`), 1 агент,
клетки cell=row·3+col+1:
- **t10 final op=RFF** poses [1,4,7] = (0,0)→(1,0)→(2,0) — план ехать ЮГ к (2,0), исполняет R (E→S).
- **t20 final op=CFF** poses [1,2,3] = (0,0)→(0,1)→(0,2) — план ехать ВОСТОК к (0,2), исполняет C (S→E).
- Между t10 и t20 forward НЕ исполнен → агент только повернулся R, потом C = **осцилляция на месте**.

**Диагноз:** цель диагональна (оба L-пути к углу равны по facing-agnostic HM: HM((2,0),goal)=HM((0,2),goal)=2).
Планер безразличен к порядку осей → флип-флопит ось между тиками → поворот туда, поворот обратно, 0 прогресса.
- **Scheduler исключён:** `scheduler.reassignment_rate=0`, цель стабильна (не goal-churn).
- **Multi-pass усиливает:** t20 pass1=FFW (idx15, юг — ВЕРНО, продолжает текущее направление) →
  pass2 флипает на CFF (idx11, восток). `−desired` тай-брейк ДОЛЖЕН был предпочесть FFW>CFF по индексу,
  но solve_passes-пересид перебивает → выбирается разворот назад.
- Почему map-split (leading_rotate_penalty): на структурных (tunnel/1-широкие) ось ВЫНУЖДЕНА (1D, нет
  диагональной свободы) → меньше tie → штраф ловит остаточные холостые повороты (+). На открытых rand
  диагональная свобода = реальный выбор осей = re-routing → штраф вредит (−).

**Фикс-направление (корневой, целит причину):** MOMENTUM / commitment к текущему продуктивному
направлению — при равной endpoint-HM предпочесть op, которая ЕДЕТ ВПЕРЁД в ТЕКУЩЕМ направлении
(если оно снижает HM), а не разворачивается на равно-HM другую ось. Ломает axis-tie детерминированно →
агент проходит одну ось до конца, потом поворот → чистый L-путь, без «туда-сюда». Отличие от
blunt leading_rotate_penalty: НЕ штрафует нужные повороты (когда текущее направление непродуктивно —
разворот разрешён), только разрешает tie в пользу «ехать прямо». Кандидат также — стабилизировать
multi-pass (не флипать решение между пассами) / solve_passes=1 диагностика.

### 2026-07-09 — Фикс: имплемент momentum + проба multi-pass (выбор юзера «оба»)
- **Momentum tie-break реализован** (`LORR_EPIBTX_MOMENTUM_BONUS`, default 0 → байт-в-байт): при
  равной endpoint-HM бонус op с op[0]=FORWARD, если первый шаг реально снижает HM к цели. Масштаб
  ×ops_count = доля HM-клетки (bounded tie-break, <1 не перебивает HM). Условие «forward снижает HM»
  → на непродуктивном направлении бонуса нет (reroute-повороты свободны, не давим нужные повороты).
  Файлы: epibtx_score.cpp (после dist·ops_count), config.{hpp,cpp}, motion_metrics.cpp.
- ⚠ Замечено при имплементе: `static_cast<int64_t>(0.5)=0` → в HM-целочисленной шкале дробные
  значения обрезаются. Прошлый leading_rotate_penalty λ=0.5 был фактически no-op (подтверждается
  sweep: λ0.5≈baseline); λ=1 = ЦЕЛАЯ HM-клетка (сильный штраф), не gentle. Momentum поэтому в
  ops_count-шкале (дробные работают).
- **Multi-pass проба** (ноль кода): `--env-sweep LORR_EPIBTX_SOLVE_PASSES=1,2,4` на dense — флипает
  ли решение из-за пассов, и цена по throughput. (solve_passes=1 флорится до 2 op_inherit'ом.)
- Команды (серийно):
  - проба: `--scenario dense --planners EPIBTX --steps 10000 --parallel 64 --threads 1 --build-jobs 64 --env-sweep LORR_EPIBTX_SOLVE_PASSES=1,2,4`
  - momentum: `... --env-sweep LORR_EPIBTX_MOMENTUM_BONUS=0,0.3,0.6`
- Метрики: ↓rotate_share И finished ≥ baseline (особенно ↑ на структурных, нейтрал на rand).

### 2026-07-09 — solve_passes проба: НЕГАТИВ (multi-pass НЕ причина осцилляции)
Архив: `04_solve_passes_probe/`. Dense Σ: passes=1 93219 (**−3.1%**), passes=2 94022 (−2.3%),
passes=4 96237 (baseline). rotate_share НЕ меняется (38.5-38.6% при любом числе пассов).
simple-1: rot 42-43% при passes 1/2/4 (не падает). **Вывод: multi-pass не причина** — даже 1 пасс
(флорится до 2) даёт ту же осцилляцию, и меньше пассов только режет throughput. Флип pass1→pass2 в
trace был вторичным; реальная осцилляция кросс-тиковая, присутствует в одном пассе. Гипотеза
«стабилизировать multi-pass» ВЫЧЕРКНУТА. Единственный кандидат-фикс — momentum tie-break.

Momentum sweep (`LORR_EPIBTX_MOMENTUM_BONUS=0,0.5,1.0`) запущен.

### 2026-07-09 — momentum sweep: НЕЭФФЕКТИВЕН (в шуме, механизм не задет)
Архив: `05_momentum_sweep/`. Dense Σ: mom0=96096, mom0.5=94807 (−1.3), mom1=96720 (+0.6) — **всё в
шуме** (<2.5% floor). Per-maptype (mom1): simple −2.3, tunnel +0.6, maze +7.0, room +0.7, rand −0.6;
крупные качели — только в шумных maze/small-count (maze-120 +51%, maze-50 −12.5%, tunnel-26 −26% =
дисперсия). Стабильные rand −0.4..−1.4 (шум). **rot/wait/F ИДЕНТИЧНЫ (0.37/0.38/0.24) при 0/0.5/1.0**;
simple-1 rot 43%→42% (не изменилось). ⇒ momentum-бонус почти не флипает выбор op.
**Почему не сработал:** momentum помогает, только когда агент УЖЕ смотрит в продуктивную сторону;
в разгар осцилляции агент смотрит НЕ туда → forward непродуктивен → бонуса нет → продолжает крутиться
(chicken-and-egg). Нужен terminal-facing (награда за ЗАВЕРШЕНИЕ хода лицом К ЦЕЛИ), а не forward-when-
already-facing-right. momentum оставлен default-off.

### ⚖️ ПРОМЕЖУТОЧНЫЙ ВЕРДИКТ кампании (что перепробовано на корень «кручений»)
Корень **понят и подтверждён trace'ом**: diagonal axis-tie livelock (facing-agnostic HM → безразличие
к оси при диагональной цели → кросс-тиковый R↔C флип). НЕ scheduler (reassign=0), НЕ multi-pass.
Перепробованные фиксы — все не дали чистого выигрыша на dense:
| # | фикс | результат |
|---|---|---|
| 1 | op_type_neutral (убрать op-type reward) | **−41%** (reward load-bearing) ❌ |
| 2 | op_weight_lambda (Σ весов рёбер) | =0, no-op |
| 3 | leading_rotate_penalty (штраф leading-rotate) | map-split: struct +2..5% / rand −12..27%, Σ −6% ❌ (гейт +1% откачен) |
| 4 | solve_passes 1/2/4 (multi-pass) | −3%, rot не падает ❌ |
| 5 | momentum (forward-в-текущем-напр.) | шум, механизм не задет ❌ |
Знание: на открытых rand «повороты» = продуктивный re-routing (любой blunt-штраф вредит); осцилляция
чистый артефакт только на разреженных (simple-1 = 1 агент). Незакрытый кандидат — **terminal-facing
alignment** (награда за финальное направление к цели → направление сходится, а не осциллирует).

### 2026-07-09 — Terminal-facing alignment (6-я попытка, выбор юзера): реализовано + тест
`LORR_EPIBTX_TERMINAL_FACING_BONUS` (default 0 → байт-в-байт). Бонус op, завершающей ход лицом К ЦЕЛИ
по ДОМИНИРУЮЩЕЙ оси (|dr|≥|dc| → вертикаль; ничья → вертикаль детерминированно). Проверка «лицом к
цели» РОБАСТНА через `move_forward()` конечной позиции (без хардкода направлений); row/col из
cell-индексов через cols. Ломает axis-tie ОДНОЗНАЧНО → агент коммитится на одну ось ((0,0)→юг→(2,0)→
восток→(2,2), чистый L). **Отличие от momentum (почему может сработать где тот нет):** награждает и
ПОВОРОТ, завершающий ход лицом к цели → тянет доворачиваться К цели даже когда агент смотрит не туда
(ломает chicken-and-egg). Bounded ×ops_count; при bonus=1.0 гарантированно выигрывает ничьи (>−desired).
Файлы: epibtx_score.cpp (после momentum), config.{hpp,cpp}, motion_metrics.cpp. Sweep `0,0.5,1.0` на dense.
Критерий: ↓rotate_share (особенно simple-1 43%→низ) при finished ≥ baseline.

### 2026-07-09 — Terminal-facing sweep: НЕ фиксит корень (агрегат в шуме)
Архив: `06_terminal_facing_sweep/`. Dense Σ: bonus0=95215, bonus0.5=97275 (+2.2), bonus1=96137 (+1.0).
Per-maptype (bonus0.5): simple +2.4, tunnel +2.9, maze +7.8, room −0.2, rand +1.8; (bonus1): rand
**−0.7** (непоследовательно с +1.8). **mean rot/wait не сдвинулись** (0.39→0.38/0.24). **simple-1
(корень): rot 42% НЕ изменился, finished 83→78 (чуть вниз).** Вердикт: агрегат +2.2%@0.5 = ШУМ
(maze-driven ±7-14%, bonus0-arm занижен 95215 vs ~96300, floor 2.5%, непоследовательность 0.5↔1.0);
поведенческая цель (↓кручения) НЕ достигнута.
**Почему score-tie-breaks (momentum, terminal-facing) не задели simple-1:** rot идентичен во всех →
для одинокого агента op-выбор НЕ реагирует на smart_dist-тайбрейк (op_inherit/construction
доминируют). ЕДИНСТВЕННЫЙ рычаг, реально двигавший simple-1 rot (43→36 @λ2) — leading_rotate_penalty
(штраф op[0]∈{R,C}, прямой на первое действие), но он map-split (rand −).

### 🏁 ФИНАЛЬНЫЙ ВЕРДИКТ КАМПАНИИ planning-39
Корень **понят и подтверждён trace'ом**: diagonal axis-tie livelock (facing-agnostic HM → безразличие
к оси при диагональной цели → кросс-тиковый R↔C флип; НЕ scheduler, НЕ multi-pass). **6 фиксов, ни
один не даёт чистого выигрыша + снижения кручений на dense:**
| # | фикс | dense Σ | rot | вердикт |
|---|---|---|---|---|
| 1 | op_type_neutral | −41% | ↓↓ | reward несущий ❌ |
| 2 | op_weight_lambda | =0 | — | no-op |
| 3 | leading_rotate_penalty | −6% (гейт +1%) | ↓ | map-split struct+/rand− ❌ |
| 4 | solve_passes 1/2/4 | −3% | = | multi-pass не причина ❌ |
| 5 | momentum | шум | = | не задел выбор ❌ |
| 6 | terminal_facing | шум (+2.2 floor) | = | не фиксит rot ❌ |
**Знания (что вычёркиваем):** (а) op-type reward (движение≻WAIT при ничьей) — несущая конструкция,
не трогать; (б) на открытых rand «повороты» = продуктивный re-routing, любой blunt-штраф вредит;
(в) чистый артефакт-осцилляция только на разреженных (simple-1=1 агент, вклад в Σ ничтожен), а там
op-выбор не реагирует на smart_dist-тайбрейк; (г) multi-pass и scheduler исключены как причина.
Все 4 флага (op_type_neutral, leading_rotate_penalty, momentum, terminal_facing_bonus) — default-off,
байт-в-байт flagship; оставлены как исследовательские knobs. Итог: «непонятные кручения» на картах,
где throughput, в основном ПРОДУКТИВНЫ; чисто-артефактную часть дешёвого рычага без регресса нет.

### 2026-07-09 — ПЕРЕСМОТР (запрос юзера «где выигрываем и почему, без гейтов»): terminal_facing = кандидат-выигрыш
Пересмотр всех результатов по данным ⇒ terminal_facing БЫЛ СПИСАН ЗРЯ. Сводка Δ% по map-type:
| фикс | simple | tunnel | maze | room | rand |
|---|--:|--:|--:|--:|--:|
| leading_rotate λ1 | −1.1 | +4.7 | +3.3 | +2.0 | **−11.7** |
| **terminal_facing 0.5** | +2.4 | +2.9 | +7.8 | −0.2 | **+1.8** |

**Ключ:** оба выигрывают на tunnel/maze, но leading (blunt-штраф поворотов) убивает rand-reroute (−11.7%);
terminal_facing (directional goal-commit) rand НЕ трогает. **terminal_facing@0.5 = БЕЗ гейта broad-плюс.**
- **rand per-cell @0.5 (low-noise, within-run): rand-A +1.8, rand-B +1.9, rand-C +1.1, rand-D +3.4 — 4/4 плюс**,
  выше per-cell шума (~0.5-1%) ⇒ НЕ шум. tunnel +2-3% (medium-trust). maze +7.8 раздут шумом.
- Механизм: ломает axis-tie livelock — агент коммитится доворачиваться К ЦЕЛИ (не флип-флопит ось).
  rotate_share НЕ падает (повороты те же по числу), но становятся ПРОДУКТИВНЫМИ (к цели) вместо холостых
  R↔C → меньше потраченных тиков → ↑throughput. Работает БЕЗ гейта: на открытых «смотреть на цель» не
  вредит (агент и так туда едет), на структурных — коммит оси. Пик у 0.5 (1.0: rand −0.7 = перебор).
- Оговорка: агрегат +2.2%@0.5 близко к floor 2.5% (maze раздут) ⇒ нужен **2-run confirm вокруг 0.3-0.5**.
- ⚠ Ревизия вердикта «6/6 негатив»: terminal_facing — НЕ негатив, а **кандидат gate-free broad-выигрыш**,
  требует подтверждения 2-run. leading_rotate map-split остаётся отдельным знанием (structured-only).

### 2026-07-09 — «Чего он ждёт?» РАЗДЕЛИЛ wait на delay vs planner-choice (запрос юзера)
Вопрос: на пустой 3×3 (1 агент) ждать нечего — это delay или планер сам? Разложил метрику `w` на
**delay%** (`executor.active.agents_in_delay_avg`) и **planned-wait%** (`planner.active.planned_wait_share`):

| arm | F% | rot% | W% | delay% | **planned-wait%** | dead% | finished |
|---|--:|--:|--:|--:|--:|--:|--:|
| baseline | 38 | 42 | 20 | 3.3 | **9.2** | 55 | 83 |
| op_type_neutral | 38 | 31 | 30 | 3.3 | **55.7** | 70 | 52 |

**Delay = 3.3%, ИДЕНТИЧЕН в обоих arm'ах** (110 интервалов, 334/10000 тиков; pDelay сидирован из JSON →
один seed) ⇒ delay физически не объясняет разницу и в абсолюте мизерный. **Smoking gun —
`planned_wait_share`: 9.2% → 55.7% (×6).** Планер САМ планирует WAIT в neutral в 6 раз чаще.
**Ответ: агент ждёт БЕЗ ПРИЧИНЫ (не delay).** Тай-брейк `dist=dist·ops_count−desired` при ничьей берёт
БОЛЬШИЙ индекс; в neutral пул в порядке генерации (enum FORWARD=0…**WAIT=3**), WAIT-first операции
лексикографически старшие → высший индекс → выигрывают ВСЕ ничьи (а ничьих море: facing-agnostic HM +
диагональные цели) → планер раз за разом планирует «сначала подожду». В baseline сортировка переворачивает
(forward-heavy = высокий индекс) → planned_wait всего 9%. Это же (planner-choice, не delay) — почему
baseline тоже «тупит» (spins 42% rot — оно тоже planner-choice, не delay).

**МЕТОДИКА (добавлено в стандартный разбор ячеек, скрипт `analyze.py` в этой папке):** всегда разделять
`w`-action на **delay%** (`executor.active.agents_in_delay_avg`, форсит симулятор, сидирован) vs
**planned-wait%** (`planner.active.planned_wait_share`, планер сам решил) + **dead%**
(`motion.dead_tick_fraction`). Иначе «wait» в метрике маскирует, планер тупит или симулятор задержал.

### 2026-07-10 — РЕДИЗАЙН objective: profile Δ-массив + комбайнер (запрос юзера). Эксп-1: discounted
Идея юзера: вместо `dist=d_end·ops−desired` строить массив Δ[k]=HM(до шага k)−HM(после) и сводить
комбайнером. Реализовал `obj_profile_mode` (флаг): mode1 = discounted `Σ γ^(k-1)·Δ[k]` (γ=1 uniform,
γ<1 front-load). Bypass остального пайплайна. Архив: `07_profile_sweep/`.
Sweep mode{0,1}×γ{0.4,0.7,1.0} dense (mode0=3 реплики):

| cfg | Σ | Δ% | simple | tunnel | maze | room | rand |
|---|--:|--:|--:|--:|--:|--:|--:|
| m0 старый | 96038 | — | — | — | — | — | — |
| m1 γ1.0 | 80342 | −16.3 | +5.0 | +5.5 | +0.6 | −0.8 | **−27.5** |
| m1 γ0.7 | 78354 | −18.4 | +0.7 | −17.9 | −0.2 | −8.8 | −26.0 |
| m1 γ0.4 | 76691 | −20.2 | −0.7 | −27.0 | −4.5 | −11.7 | −26.2 |

**Выводы:** (1) **Front-load (γ<1) РЕФУТИРОВАН** — монотонно хуже (myopic: переоценивает шаг 1,
штрафует необходимый rotate-first к боковой цели, теряет горизонт). Гипотеза «ранний прогресс важнее»
неверна. (2) **γ=1.0 (uniform=Σ Δ=d_start−d_end) лучший**, ≈ старый endpoint-objective. (3) **rand
−27.5% на всех γ = КОНФАУНД bypass'а `dist_compress`** (log1p, главный драйвер rand), не objective.
(4) На non-rand γ=1.0 +5% (simple/tunnel); **simple-1 rot 42→37%, finished 78→83** (спиннинг ↓!) —
спутано с обойдёнными op_inherit/tiebreak-шкалой. Discounted не бьёт uniform.
Эксп-2: интегрировать compression (честный rand) + другие комбайнеры (uniform+first-bonus,
penalize-backward asymmetric).

<!-- Далее exp-2: profile с compression + новые комбайнеры; выяснить лучшую формулу. Открытое: terminal_facing 2-run. -->

### 2026-07-09 — exp-2 КОД: profile интегрирован в base (НЕ bypass) + прогон A (inherit isolation)
**Код (переписан блок `get_smart_dist_IMPL`):** discounted-bypass exp-1 УДАЛЁН (рефутирован);
вместо него Δ-профиль модифицирует `base` сразу после его инициализации → ВЕСЬ пайплайн
(dist_compress на rand, inherit_bonus, тай-брейки) применяется дальше как обычно.
- **Sanity ≡ baseline ПО ПОСТРОЕНИЮ** (прогон не нужен): uniform-свёртка ΣΔ[k] телескопируется
  в d_start−d_end = ровно старый endpoint-base (целочисленная алгебра, HM-lookups точные).
  Отсюда следствие: exp-1 «+5% structured на uniform» = чистый артефакт bypass'а
  (обход inherit_bonus=4 и/или compression), что и проверяет прогон A.
- **Новые комбайнеры (ЦЕЛАЯ HM-шкала — единственная, доказанно доходящая до выбора:
  leading_rotate λ=1 двигал rot, bounded ÷ops_count нет):**
  - mode 1 **first-step-bonus**: `base −= β·[Δ1>0]` — op с немедленным РЕАЛЬНЫМ прогрессом
    (op[0]=F и HM↓) выигрывает endpoint-ничьи. Это momentum-условие, но в целой шкале.
    На диагонали: агент едет ТЕКУЩЕЙ продуктивной осью до конца → L-коммит; смотрит не туда →
    бонуса нет → поворот свободен (не давим reroute, в отличие от leading_rotate).
    На rand правка ДО log1p-компрессии → для далёких агентов раздавливается → re-routing цел.
  - mode 2 **penalize-backward**: `base += κ·Σ max(0,−Δ[k])` — детуры ОТ цели дороже.
    Риск: налог на sacrificial-ходы (уступание) — смотреть tunnel/maze per-cell.
  - mode 3 = оба. β,κ — uint (дробные в int64-шкале обрезались бы в 0, урок λ=0.5).
- Env: `LORR_EPIBTX_OBJ_PROFILE_MODE=0..3`, `..._BETA`, `..._KAPPA` (defaults 0/1/1 →
  флагман байт-в-байт). obj_profile_gamma удалён отовсюду (4 места обновлены).

**Прогон A (запущен, within-run A/B):** изоляция exp-1-аномалии «+5% structured» —
вдруг это op_inherit (default 4) вредит structured, а не objective:
```
./scripts/run_remote.sh --scenario dense --planners EPIBTX --steps 10000 --parallel 64 --threads 1 \
    --build-jobs 64 --env-sweep LORR_EPIBTX_INHERIT_BONUS=0,4
```
(дерево на момент rsync: mode=0 default → оба арма на старом objective; новый код в дело
пойдёт со следующего прогона B). Прогон B (после A): `LORR_EPIBTX_OBJ_PROFILE_MODE=0,1,2,3`.

### 2026-07-09 — Прогон A РЕЗУЛЬТАТ: op_inherit MAP-SPLIT (rand +5.8% / tunnel −5.4%); аномалия exp-1 ЗАКРЫТА
Архив: `08_inherit_isolation/` (1.0G, out.json обоих арм). within-run A/B inherit_bonus {0, 4}:

| тип | ib=0 | ib=4 | Δ% (4 vs 0) | суть |
|---|--:|--:|--:|---|
| simple | 1003 | 1012 | +0.9 | шум |
| tunnel | 5073 | 4800 | **−5.4** | инерция ВРЕДИТ (монотонно на плотных t16..26, до −23% t24) |
| maze | 11864 | 12045 | +1.5 | биполярный шум (maze-50 −50% / maze-200 +54%) |
| room | 20072 | 20408 | +1.7 | мягкий плюс |
| rand | 55481 | 58718 | **+5.8** | 4/4 ячейки +4.6..+6.8 — ВНЕ шума (rand ~0.5-1%) |
| **Σ** | 93493 | 96983 | **+3.7** | default ib=4 оправдан глобально |

**Выводы:**
1. **Аномалия exp-1 закрыта:** «profile-uniform +5% на structured» = артефакт bypass'а
   op_inherit — inherit=0 даёт tunnel +5.7% (зеркало −5.4%), что и видел exp-1 на tunnel
   (+5.5). simple +5 из exp-1 = шум (здесь только −0.9). Собственной ценности uniform-профиль
   не имеет (≡ baseline по построению).
2. **Новое знание про op_inherit:** его ценность СКОНЦЕНТРИРОВАНА на rand (+5.8% — стабилизация
   re-routing на открытой карте, rot 40→37 падает — инерция гасит осцилляцию); на tunnel он
   НАЛОГ (−5.4% — паровозик из-за инерции в бутылочных горлышках?). Рычаг только с map-gate
   (юзер отверг) — фиксируем как знание для интерпретации: любые objective-правки, играющие
   с инерцией, смотреть per-map.
3. rot на rand: ib=4 режет rotate_share (40→37/38) БЕЗ падения finished — инерция и есть
   действующий анти-осцилляционный механизм на открытых картах.

### 2026-07-09 — Прогон B (profile-комбайнеры β=κ=1): ВЫБОР OP НЕ СДВИНУЛСЯ + краш maze-600@mode1
Архив: `09_profile_combiners/` (2.1G). Арм-структура: mode {0,1,2,3}, β=κ=1. ⚠ maze-600 mode=1 —
**SIGSEGV** в `Simulator::move` → `cumulative_errors.splice` (std::list `_M_hook`), t∈(8000,10000),
0 planner-errors до краша, RAM в норме → heap-corruption класс (unmodifiable Simulator.cpp);
одиночный, mode0/2/3 на той же ячейке дожили; root-cause только если mode1 станет кандидатом.

Fair-сравнение (maze-600 исключён из ВСЕХ арм), Δ% vs mode0:
| тип | m1 (β) | m2 (κ) | m3 (оба) |
|---|--:|--:|--:|
| simple | −0.5 | −1.3 | −0.1 |
| tunnel | −1.9 | +2.6 | +2.0 |
| maze (шум ±7-14) | +4.9 | −1.2 | +5.7 |
| room | −0.5 | −1.0 | +0.6 |
| rand (шум ~0.5-1) | +0.2 | +0.8 | +0.8 |
| **Σ fair** | +0.5 | +0.2 | **+1.4** |

**Главное наблюдение: rot/plW/F per-cell НЕ изменились ни на одной ячейке ни в одном mode
(simple-1 rot 42-43 везде)** — β=1 в ЦЕЛОЙ HM-шкале почти не флипает фактический выбор op.
Конфиг активен (dump: `obj_profile{mode=1 beta=1}`), блок исполняется. Σ-дельты (maze/tunnel)
— в пределах шума своих семейств; m3 +1.4% — слабый кандидат, требует confirm.

**Механическая находка (по коду, epibtx_solve.cpp:546-577 `solve_multipass`):** пасс-цикл
ломается при `cur_score <= prev_score`, но состояние уже МУТИРОВАНО последним пассом →
**планер оставляет решение ПОСЛЕДНЕГО пасса, даже если оно хуже/равно предыдущему** (отката
нет; score-gate в consider откачен ранее как душитель sacrificial-ходов). Каждый пасс = свип
`build(r)` поверх текущих desires. Это кандидат-объяснение, почему НИ ОДИН smart_dist-тайбрейк
(momentum/terminal_facing/β) не доходит до финального выбора: выбор перебивается пасс-динамикой.
Требует trace-подтверждения: почему pass2 выбрал CFF (худший smart_dist), а не FFW.

**Trace-прогон запущен** (simple-1, 300 тиков, 4 арма mode{0,1}×inherit{0,4}):
```
./scripts/run_remote.sh --scenarios simple-1 --planners EPIBTX --steps 300 --parallel 4 --threads 1 \
    --build-jobs 64 --env-sweep LORR_EPIBTX_TRACE=1 --env-sweep LORR_EPIBTX_TRACE_TICK_TO=200 \
    --env-sweep LORR_EPIBTX_OBJ_PROFILE_MODE=0,1 --env-sweep LORR_EPIBTX_INHERIT_BONUS=0,4
```

### 2026-07-09 — 🎯 ПЕРЕДИАГНОЗ КОРНЯ (target-trace ground truth): AT-GOAL SPIN via early-hit tie
Trace-логи (арх. `10_trace_target/`, в build-trace добавлены `target=`/`node_pos=`) + tasks/events
из out.json + simple_1-домен (`example_problems/simple.domain`: 3×3, 1 агент @loc0, tasks по 3
errand'а: task0=(0,0),(0,1),(0,2); task1=(1,0),(2,0),(0,0); reveal 2).

**Ход событий (mode0, ib=4):** t0/t10/t20 `target=1` = **СОБСТВЕННАЯ КЛЕТКА агента** (errand0
(0,0) под ногами), t30 target=2 ((0,1)), t50 target=3 ((0,2)) — чистая прогрессия errand'ов,
**НИКАКОГО goal-churn** (`reassignment_rate=0` был прав; моя промежуточная гипотеза
«шедулер флипает задачи» — ОПРОВЕРГНУТА target-принтом, как и «diagonal axis-tie» прошлой
сессии — цель НЕ диагональный угол, а своя клетка).

**Механизм холостых R↔C (сходится по весам op до единицы индекса):**
1. target == своя клетка ⇒ early-hit (`pos(path[d])==target`) даёт **dist=0 ЛЮБОЙ op с
   неподвижным первым шагом** (path[0] остаётся на target). F-first ops (уехать с цели) → non-hit
   → dist ≥ 4 → отпадают.
2. Тай-брейк `−desired` среди dist=0: выигрывает МАКС ИНДЕКС = самая движение-тяжёлая
   стационарно-стартующая op. При facing E валиден RFF-юг (idx10; CFF-восток из E = F на север
   в стену → invalid), при facing S валиден CFF-восток (RFF из S = F на запад в стену → invalid).
3. ⇒ t10 план RFF → исполнен R (E→S); t20 план CFF → исполнен C (S→E). **Направление
   спекулятивного разворота диктуется валидностью хвоста op (стенами) и флипает при каждой
   смене ориентации → холостая пара R↔C на КАЖДОМ errand'е.**
4. Магнитуда: ~80 задач × 3 errand'а × ~2 поворота ≈ 434 = **ровно весь rotate simple-1**
   (R:221+C:213). Объясняет и почему все 6 прошлых фиксов не двигали rot: они правили
   ordering en-route op'ов, а спин живёт в hit-ветке (dist=0-ничьи).

**Почему β/κ-комбайнеры не флипают выбор:** они правят base ДО early-hit, а решения на
simple-1 принимаются В hit-ветке (override); en-route head и так продуктивный.

**ФИКС (реализован НАПРЯМУЮ, дефолт ветки = ON): `hit_spin_penalty`** — hit-op получает
+1 HM-юнит, если ПОСЛЕ прибытия (at-goal ⇒ с шага 0) содержит ROTATE/CROTATE. Спины
проигрывают WAIT-хвостам (агент стоит, сохраняя facing); drive-through F-хвосты (продуктивное
прохождение errand'а насквозь, критично для warehouse-цепочек) НЕ штрафуются; non-hit
ordering не задет (hit ≤ 3 < 4 ≤ min non-hit raw). Env A/B: `LORR_EPIBTX_HIT_SPIN_PENALTY=0,1`.
Прогон C (dense, within-run A/B) запущен. Ожидание: simple-1 rot 42%→~20-25%, finished ≥,
плюс на errand-плотных семействах; rand — нейтрал (агенты в основном en-route).

### 2026-07-09 — Прогон C: hit_spin_penalty ✅ ПЕРВЫЙ ЧИСТЫЙ ВЫИГРЫШ (simple +9.3%, Σ +0.8%)
Архив: `11_hit_spin_ab/`. within-run A/B `LORR_EPIBTX_HIT_SPIN_PENALTY=0,1`:

| тип | pen=0 | pen=1 | Δ% | поведение |
|---|--:|--:|--:|---|
| simple | 1013 | 1107 | **+9.3** | simple-1: 78→86, rot 42→35, plW 8→26 (ждёт вместо кручения), dd не вырос; simple-3/4/5 +13/+12/+20% |
| tunnel | 4776 | 4798 | +0.5 | ⚠ tunnel-26: 121→49 (**−60%**, dd 19→55): парковка на цели ДЖАМИТ узкий коридор |
| maze | 11379 | 11821 | +3.9 | шумный, но плюс (maze-40 +65% / maze-50 −20% дисперсия) |
| room | 20160 | 20461 | +1.5 | |
| rand | 58234 | 58129 | −0.2 | нейтрал (агенты в основном en-route) ✓ prediction |
| **Σ** | 95562 | 96316 | **+0.79** | |

Механизм подтверждён поведенчески: rot ↓ на затронутых семействах, planned-wait ↑ (парковка),
throughput ↑. Слабое место: чистая парковка в узких коридорах (tunnel-26) стопорит поток.

### 2026-07-09 — Итерация 2: hit_tail_mode=2 NEXT-WP-AWARE (реализовано, дефолт ветки)
`robots[r].targets` (полная последовательность оставшихся waypoint'ов, bridge_state_convert.cpp:209)
уже доступна планеру → hit-ветка становится multi-waypoint-aware:
- **mode 2:** post-arrival хвост оценивается ПРОГРЕССОМ к `targets[1]`: ±1 HM-юнит по знаку
  `HM(hit-node→next) − HM(endpoint→next)`. Head-op при цели под ногами становится «W (закрыть
  errand стоя), потом F,F к следующему» (hit d0 + прогресс → dist −1); спин-от-следующего
  проигрывает; drive-through в ПРАВИЛЬНУЮ сторону поощряется, в неправильную — штрафуется.
  Ожидание: сохраняет поток в коридорах (лечит tunnel-26), добавляет продуктивный pre-move
  к следующему errand'у (экономия ~10 тиков на errand).
- Безопасность завершения: location агента меняется в КОНЦЕ primitive → errand закрывается
  до фактического ухода с клетки (уехать до completion нельзя).
- Без next-wp (последний errand задачи) — fallback mode 1 (спин-штраф).
- Знак-only (±1) сохраняет hit < non-hit (hit ∈ [−1, depth] < depth+1 ≤ non-hit raw).
- Конфиг: `hit_spin_penalty` (bool) ПЕРЕИМЕНОВАН в `hit_tail_mode` (uint 0/1/2, дефолт ветки 2).
  Env `LORR_EPIBTX_HIT_TAIL_MODE`. Прогон D (three-way 0,1,2 — заодно 2-run confirm mode1) запущен:
```
./scripts/run_remote.sh --scenario dense --planners EPIBTX --steps 10000 --parallel 64 --threads 1 \
    --build-jobs 64 --env-sweep LORR_EPIBTX_HIT_TAIL_MODE=0,1,2
```

### 2026-07-09 — Прогон D (three-way 0/1/2): mode2 сильнее на simple/tunnel/rand, maze-вопрос
Архив: `12_hit_tail_3way/`. Δ% vs mode0 (within-run):

| тип | m1 spin-pen | m2 next-wp | заметка |
|---|--:|--:|---|
| simple | +3.1 | **+10.7** | simple-4 +20%, simple-1 rot 42→37 |
| tunnel | +2.7 | **+3.6** | tunnel-26: m1 93 / m2 104 / m0 121 — m2 смягчает джам парковки |
| maze | +0.9 | **−4.5** | maze-40 −26/maze-160 −23/maze-300 −25, НО maze-120 +4/maze-600 +16; baseline maze-40 межпрогонно 703↔1178 (±68%!) — семейство хаотично |
| room | +1.4 | +0.2 | |
| rand | +0.8 | **+1.5** | m2: 4/4 ячейки +1.2..+2.2 — ВНЕ per-cell шума (низкошумное семейство!) |
| **Σ** | **+1.05** | +0.72 | |

**mode1 теперь 2-run-consistent** (run C +0.79 / run D +1.05, направления по семействам совпадают).
mode2: главный сигнал — **rand +1.5% (4/4, самое надёжное семейство)** + simple/tunnel макс, но
maze −4.5% требует confirm (паттерн «multi-step commitment вредит узким maze» уже известен по
obj_path_progress). Прогон E (dense confirm 0 vs 2) запущен; затем big-валидация (fulfill-A =
warehouse errand-цепочки = целевой кейс mode2; bos/orz) `--parallel 2 --threads 16`.

### 2026-07-09 — Прогон E (confirm 0 vs 2): все семейства подтверждены, maze-регресс РЕАЛЬНЫЙ
Архив: `13_hit_tail_confirm/`. mode2 Δ% vs mode0, run D → run E (2-run):
simple +10.7 → **+10.3** ✓; tunnel +3.6 → **+2.1** ✓; room +0.2 → **+1.9** ✓;
rand +1.5 → **+1.3** ✓ (оба прогона 4/4 ячейки — solid); maze −4.5 → **−12.7** ❌ подтверждён.

**Maze-регресс сфокусирован в РАЗРЕЖЕННЫХ ячейках:** maze-40 (40 аг.) 1140→736 −35% plW 12→26;
maze-50 1225→629 −49% plW 16→38; maze-120/300/600 −20..26%. При 40-50 агентах на большом maze
это НЕ плотностный трафик. **Гипотеза (score-инфляция reward'а):** −1 даёт выбранной op
dist=−1 < WWW=0 ⇒ diff в update_score раздувается на ~N ⇒ at-goal агенты (высокий robot_power
у near-goal) перевешивают ПРОЕЗЖАЮЩИХ в push-конфликтах 1-wide коридоров ⇒ цепочки ждут
(plW ×2). Плюс −1 переупорядочивает d-уровни (d1-approach == d0-park).

**Дискриминатор реализован: mode 3 = NEXT-WP PENALTY-ONLY** — как 2, но БЕЗ reward'а: только
+1 за retreat-хвост. Драйв-к-следующему всё равно выигрывает ничьи через −desired (индекс),
но WWW остаётся уровнем 0 (нет score-инфляции) и d-уровни не пересекаются. Если mode3 чинит
maze, сохранив simple/rand — формула найдена; если нет — вред в самом insta-exit, выбираем
mode1 (безопасный broad-plus). Прогон F: `LORR_EPIBTX_HIT_TAIL_MODE=0,1,3` (mode1 — 3-я точка).

### 2026-07-09 — Прогон F: ✅ ГИПОТЕЗА ПОДТВЕРЖДЕНА, mode3 = ФОРМУЛА (Σ +1.95%)
Архив: `14_penalty_only/`. 150/150 без крашей. Δ% vs mode0 (within-run):

| тип | m1 (3-й прогон) | **m3 penalty-only** |
|---|--:|--:|
| simple | +8.2 | **+11.2** |
| tunnel | +0.4 | +1.0 |
| maze | +8.5 | **+4.3** — регресс mode2 (−4.5/−12.7) ИСЧЕЗ |
| room | +0.6 | +0.8 |
| rand | +0.5 | **+1.8** (rand-C +2.9%; 3-й подряд прогон с rand-плюсом у next-wp) |
| **Σ** | +1.51 | **+1.95** |

Вред mode2 был именно в **reward-половине** (−1): score-инфляция (dist=−1 < WWW=0 ⇒ diff+N ⇒
at-goal агенты перевешивают проезжающих) + смешение d-уровней. Убрали reward — maze-40
вылечился полностью (1164→1184; в mode2 был −35%), maze-120 +69%; maze-50 остаётся хаотичным
аттрактором (baseline сам скачет 629↔1261 между прогонами — вне влияния фикса).
mode1 3-run: +0.79/+1.05/+1.51 (avg +1.1) — стабильный, но mode3 доминирует его в 5/5 семейств
в пределах прогона F. **kDefaults ветки → hit_tail_mode=3.** Прогон G (dense confirm 0,3)
запущен; следом big-валидация fulfill-A/bos/orz (0,3; p2×t16).

### 2026-07-09 — Прогон G: mode3 CONFIRM ✅ (2-run: все 5 семейств в плюсе в обоих прогонах)
Архив: `15_mode3_confirm/`. Δ% vs mode0, прогоны F → G:

| тип | F | G | 2-run avg |
|---|--:|--:|--:|
| simple | +11.2 | +10.6 | **+10.9** (rock solid) |
| tunnel | +1.0 | +1.2 | +1.1 |
| maze | +4.3 | +3.3 | **+3.8** (регрессии нет) |
| room | +0.8 | +1.1 | +1.0 |
| rand | +1.8 | +0.3 | +1.05 (разброс, но знак + оба раза) |
| **Σ** | **+1.95** | **+1.00** | **+1.47** (шумит: 1.0↔2.0, но оба вне direction-сомнений) |

**hit_tail_mode=3 = НАЙДЕННАЯ ФОРМУЛА** (gate-free, 10/10 семейство-прогонов в плюсе).
Big-валидация запущена:
```
./scripts/run_remote.sh --scenarios fulfill-A bos orz --planners EPIBTX --steps 10000 \
    --parallel 2 --threads 16 --build-jobs 64 --env-sweep LORR_EPIBTX_HIT_TAIL_MODE=0,3
```

---

## ♾️ INFINITY-КАМПАНИЯ (директива юзера 2026-07-10, ночь): значительное улучшение EPIBTX+EPIBTX_LNS на dense
- **Только dense** (`--scenario dense --planners ... --steps 10000 --parallel 64 --threads 1 --build-jobs 64`).
- **simple-1 максимизировать** — прокси «агент идёт напролом без препятствий, ноль лишней херни».
  Остальные dense-семейства тоже важны (не ронять).
- Пространство: операции/пул операций, метрики, наследование (стабильность плана), LNS-операторы
  (Thompson/roulette, random-walk по соседям/рекурсии — статьи). Non-stop, всё в RESEARCH.md,
  все out.json в архивы.
- **Prior из стенд-кампании статей** (loop_ideas/epibtx_lns_improve/2026-07-08): dense LNS на
  MT@50 НАСЫЩЕН (noop_share 0.93-0.995); path-walk окрестности РЕФУТИРОВАНЫ (stuck-op мёртв);
  set_cap не рычаг; selection-идеи (Thompson/бандит) стенд-невидимы, а quality-рычаги исторически
  НЕ переносятся в lifelong-throughput (efficiency — переносятся). ⇒ на dense главные рычаги —
  OBJECTIVE-сторона и пул op'ов, LNS-selection — низкий prior.

### 2026-07-10 — Итерация 2: mode4 = AT-GOAL TARGET PROMOTION (реализовано, ждёт big-прогона)
**Остаточный резерв simple-1 после mode3: plW 21%** — агент с целью под ногами теряет ~1 boundary
(~10 тиков) на КАЖДОМ errand'е: hit-ветка держит его на месте, пока TaskManager не переключит
target (~30 тиков/задачу × ~90 задач ≈ 27% симуляции!). **mode4**: при `start==target` и
известном `targets[1]` скорим op'ы сразу К СЛЕДУЮЩЕМУ waypoint'у (обычный en-route objective) —
агент выезжает немедленно; errand завершается гарантированно (location агента меняется только в
КОНЦЕ primitive → на errand'е он «стоит» весь первый action). next_after_target сдвигается на
targets[2] для hit-tail. Последний errand — без промоушена (парковка до новой задачи).
**Iter-0 прогон (после big):** `--planners EPIBTX EPIBTX_LNS --env-sweep LORR_EPIBTX_HIT_TAIL_MODE=0,3,4`
— одним прогоном: LNS-baseline на dense + перенос mode3 на LNS (IMPL общий, PEPIBTX_LNS2:EPIBTX_LNS:EPIBTX)
+ тест mode4 на обоих.

### 2026-07-10 — Big-валидация mode3 (H): НЕЙТРАЛ на больших картах
Архив: `16_big_validation/` (EPIBTX, 10k, p2×t16, within-run 0↔3, 1 прогон):
fulfill-A 23237→23409 (**+0.7%**), bos 15219→15267 (+0.3%), orz 8097→8046 (−0.6%) — всё в
1-run шуме больших карт (1-3%). Ожидаемо: на больших картах errand'ы далеко, at-goal boundary —
малая доля тиков. **Вердикт: dense-положительный (+1.47% 2-run) / big-нейтральный, регрессий
нет** — валиден как глобальный дефолт. Iter-0 (dense, EPIBTX+EPIBTX_LNS × mode 0/3/4) запущен.

### 2026-07-10 — Iter-0 (EPIBTX + EPIBTX_LNS × mode 0/3/4): перенос на LNS ✅, mode4 = LNS-рычаг
Архив: `17_iter0_lns_modes/` (300/300, крашей нет). Δ% vs mode0 per-planner (within-run):

| | EPIBTX | EPIBTX_LNS |
|---|---|---|
| baseline Σ | 95953 | 113733 (LNS +18.5% над EPIBTX на dense!) |
| mode3 | Σ **+2.30%** (simple +9.1 tunnel +3.3 maze +5.9 room 0.0 rand +2.1), s1=90 | Σ +1.04% (simple +3.6 tunnel +1.0 maze +1.0 room +2.5 rand +0.7), s1=90 |
| mode4 | Σ +0.79%: simple +10.3 (**s1=94**) tunnel +4.3 room +1.2 rand +2.0, **maze −7.6** ❌ | Σ **+1.60%**: simple +8.9 (**s1=93**) tunnel +1.0 maze **+2.3** room +1.8 rand +1.3 — все в плюсе ✅ |

**Выводы:**
1. mode3 на EPIBTX — 3-й confirm (+1.95/+1.00/+2.30, avg +1.75%).
2. **Перенос на EPIBTX_LNS подтверждён** (mode3 +1.04): IMPL общий.
3. **mode4 (промоушен) — planner-зависимый:** у ЖАДНОГО EPIBTX ломает maze (−7.6%,
   insta-exit в узкие коридоры без repair — паттерн mode2), у **EPIBTX_LNS repair чинит
   съезды → все семейства в плюсе, Σ +1.60% > mode3 +1.04%**. simple-1: 78→93 (+19%).
4. Флагман сабмита = PEPIBTX_LNS (inner EPIBTX_LNS) ⇒ решает LNS-результат.
**Iter-1 (запущен): EPIBTX_LNS (confirm) + PEPIBTX_LNS (флагман!) × mode 0/3/4.**

### 2026-07-10 — Iter-1 (LNS confirm + флагман) + ⚠ КРАШ-КЛАСТЕР в research-армах
Архив: `18_iter1_flagship/`. **4 SIGSEGV из 300 ячеек — ВСЕ в mode3/4-армах LNS-планеров**
(PEPIBTX×rand-A×m3, PEPIBTX×room-150×m3, EPIBTX_LNS×room-250×m3, EPIBTX_LNS×room-250×m4; 0 у
mode0). Сигнатуры: `_List_node_base::_M_hook` из `Simulator::record_planned_movements` и
`cumulative_errors.splice` — **heap-corruption**, всплывает в последней пятой симуляции.
Вместе с maze-600@obj_profile=1 (прогон B) = 5 крашей, все в research-армах, 0 у baseline на
1000+ ячеек. Мой код в smart_dist — только reads ⇒ писатель OOB где-то в существующем коде,
а research-армы меняют ПОВЕДЕНИЕ-триггер (~1-2%/LNS-ячейку). numEntryTimeouts=0 во всех 296
выживших (dead-tick гипотеза не подтверждена по выжившим). **ASAN-repro запущен**
(room-150/250+rand-A × оба LNS × mode 0/3/4 = 18 ячеек, `--sanitize-address`).

**Честные результаты iter-1 (без 3 краш-сценариев из ВСЕХ арм, 47 ячеек):**
| | EPIBTX_LNS (2-й прогон) | PEPIBTX_LNS (флагман, 1-й) |
|---|---|---|
| mode3 | +0.63% (simple +7.7) | −0.45% (шум) |
| mode4 | **+0.92%**, s1=92 (simple +9.0 rand +1.7 maze −2.8) | **+0.64%**, s1=93 (simple +9.7 room +4.1 maze −2.2 tunnel −1.3) |

mode4 2-run на EPIBTX_LNS: +1.60/+0.92 (avg +1.26) — стабильный плюс; у флагмана +0.64 (нужен
2-й прогон). simple-1 на флагмане 80→93 (**+16%**). **mode4 = кандидат-дефолт для LNS-семейства**,
блокер — краш-кластер (ASAN определит писателя).

### 2026-07-10 — ASAN-вердикт: краш-класс БАЗЛАЙНОВЫЙ (не мой), ветка чиста
Архив: `19_asan_repro/` (18 ячеек ASAN: room-150/250+rand-A × EPIBTX_LNS/PEPIBTX_LNS × 0/3/4).
**Краш воспроизвёлся ровно один раз — в MODE 0 (baseline!)** room-150×EPIBTX_LNS, та же сигнатура
(`record_planned_movements` → `_M_hook`), **ASAN-репорта НЕТ** → доступ внутри валидной памяти =
vector `operator[]` за size но внутри capacity (ASAN слеп к такому).
**Механика (по коду src/Simulator.cpp + inc/Simulator.h):** `set_chunk` аллоцирует чанки ровно
под simulation_time записей; `move()` при overrun'е `executor->next_command` > move_time_limit
крутит dead-tick цикл с ЗАПИСЯМИ (record NA/W + timestep+1) — если один блок ≥(10000−t)·limit
случается в ПОСЛЕДНИЕ тики, записи выходят за чанки → SIGSEGV (все краши после t=8000 ✓).
Кандидат-блокер: ~950ms в scheduler.dispatch.solve_ms_max на rand-ячейках ВСЕХ арм (возможно,
это замер фонового воркера в общий метрик-слот — требует инструментализации). **Выводы:**
(1) research-флаги невиновны — краши в mode0 тоже, просто тайминг-чувствительная рулетка
(~1-2%/LNS-ячейку; ASAN ×3 замедление подняло вероятность); (2) все прошлые результаты валидны
(краш-ячейки исключались); (3) корень = отдельный тред (spawn_task чип: инструментализация
next_command + self-cap); (4) это eval-риск базлайна, НЕ регрессия ветки.
ASAN-бонус: rand-A под ASAN mode4 лучший в обоих планерах (+1.4/+1.8% vs mode0).
**Флагман-confirm запущен:** dense × EPIBTX_LNS+PEPIBTX_LNS × mode 0,4.

### 2026-07-10 — ✅ ФЛАГМАН-CONFIRM mode4: PEPIBTX_LNS +1.17%, все семейства в плюсе, 0 крашей
Архив: `20_flagship_confirm/` (200/200 чисто). Δ% vs mode0 (within-run):

| | EPIBTX_LNS (3-й прогон) | **PEPIBTX_LNS (флагман, 2-й)** |
|---|---|---|
| simple | +10.0 | **+10.9** (s1: 80→93) |
| tunnel | +2.0 | +0.3 |
| maze | +5.2 | +2.1 |
| room | +0.3 | +0.5 |
| rand | +1.2 | +1.1 |
| **Σ** | **+1.68** | **+1.17** |

**Сводка mode4 multi-run:** EPIBTX_LNS +1.60/+0.92/+1.68 (avg **+1.40%**); PEPIBTX_LNS
+0.64/+1.17 (avg **+0.9%**); все 5 семейств ≥0 в ОБОИХ флагман-прогонах; simple-1 стабильно
+13-16% (80→93). **hit_tail_mode=4 = подтверждённый дефолт ветки.** Big-валидация mode4 на
флагмане (fulfill-A/bos/orz × 0,4; p2×t16) запущена — последний кусок PR-пакета.

### 2026-07-10 — Big mode4 на флагмане: НЕЙТРАЛ (регрессий нет) → PR-пакет ПОЛОН
Архив: `21_big_mode4/` (PEPIBTX_LNS, p2×t16, within-run 0↔4): fulfill-A 26252→26349 (+0.4%),
bos 16026→16009 (−0.1%), orz 8455→8475 (+0.2%) — всё в 1-run шуме. **mode4 глобально безопасен.**
Итог кандидата: dense флагман +0.9% avg / s1 +16% / big нейтрал / все семейства ≥0.

**Следующая итерация (запущена): early_hit_bonus свип** `LORR_EPIBTX_EARLY_HIT_BONUS=0,1,2`
(zero-code, существующий knob, EPIBT18 шипал 2.0) × PEPIBTX_LNS+EPIBTX_LNS поверх mode4-дефолта.
Затем: inherit_bonus 2/4/8 (стабильность плана).

### 2026-07-10 — early_hit_bonus: РЕФУТИРОВАН для флагмана
Архив: `22_early_hit_sweep/`. Поверх mode4-дефолта, Δ% vs bonus=0 (fair, без 2 краш-сценариев):
| | EPIBTX_LNS | PEPIBTX_LNS (флагман) |
|---|---|---|
| bonus=1 | +1.75% (целиком maze +13.3 — хаос-семейство; simple/rand ~0) | **−2.06%** (maze −12.7) |
| bonus=2 | +1.11% (maze +6.8) | −1.76% |
Противоположные знаки maze между планерами = бимодальный шум maze-аттракторов, не сигнал.
На флагмане минус, simple-1 не двигается (90→90/88: промоушен уже покрывает at-goal).
**EPIBT18-прайор (ship 2.0) НЕ перенёсся — ось закрыта.**
⚠ Крашей базлайн-класса 6/300 (maze-400×4, rand-D×2) — рулетка бьёт чаще; исключены из анализа.
**inherit_bonus свип (2/4/8, стабильность плана) запущен.**

### 2026-07-10 — inherit_bonus: ПЛАТО (дефолт 4 оптимален-ish)
Архив: `23_inherit_sweep/` (1 краш room-700×PEPIBTX — базлайн-класс). Δ% vs ib=4:
EPIBTX_LNS: ib2 +0.45 / ib8 +0.39 (шум-рябь). Флагман: ib2 −0.55 / **ib8 +0.58** (simple +2.1,
rand +0.6 — направление «инерция↑=плюс» согласуется с churn-damping, но в пределах шума ~1%).
s1 не двигается (90). Ось закрыта как плоская; ib=8 — кандидат на будущий confirm при случае.

### 2026-07-10 — Итерация: PATH-WALK DESTROY для EPIBTX_LNS (код, идея юзера из MAPF-LNS2)
**Мотив:** LNS-цикл после конвергенции (~2 свипа на малых картах) жжёт тысячи ПУСТЫХ
single-agent свипов (accept_rate 0.0-0.17, simple 75k sweeps @ accept 0) — бюджет для
multi-agent escape-оператора бесплатный. cluster-destroy (spatial box) ранее в шуме.
**Реализация (`try_pathwalk_destroy`, epibtx_lns.cpp):** seed = WAIT-stuck агент (desires==0
после try_build); random walk HM-СПУСКОМ от его клетки к его цели (LORR_LNS_PATHWALK_LEN=8
шагов, случайный выбор среди снижающих HM соседей); агенты, физически сидящие на маршруте
(pos_to_robot_ снапшот), собираются в набор (cap LORR_LNS_PATHWALK_K=6); joint destroy →
greedy repair SEED-FIRST («Робин Гуд»: отнять клетки у блокеров в пользу застрявшего);
принятие только при не-ухудшении cur_score, иначе полный откат. Cap попыток на свип =
robots/8+1 (как cluster). Env `LORR_LNS_PATHWALK_DESTROY` (default-off → байт-в-байт).
**A/B запущен:** dense × PEPIBTX_LNS+EPIBTX_LNS × PATHWALK=0,1. Прайор смешанный (стенд:
stuck-op мёртв на dense; но лайфлонг ≠ стенд, и бюджет-окно бесплатное). Ключевые метрики:
tunnel/maze plW (стоячие затворы), finished per-family.

### 2026-07-10 — Path-walk destroy: НЕЙТРАЛ в шуме (стенд-прайор подтверждён на lifelong)
Архив: `24_pathwalk_ab/` (0 крашей; 1-й запуск упал на компиляции — не был заинклюжен
heuristic_matrix.hpp, фикс e6e114a4). Δ% vs pw=0: EPIBTX_LNS −0.28% (maze −8.2 хаос / room
+3.6 / simple +2.4 — качели), флагман +0.29% (tunnel −2.2 / maze +1.9). s1: 90→90 оба.
**Вердикт: path-blocker соседства не двигают dense lifelong** — как и предсказывал стенд
(stuck-op мёртв). Идея из статей (MAPF-LNS2 random-walk destroy) честно протестирована,
нож `LORR_LNS_PATHWALK_DESTROY` остаётся default-off (код в дереве — пригодится на
warehouse/bottleneck-картах, где конвои реальны).
**Следующее: threshold-accepting anneal** `LORR_EPIBTX_LNS_ANNEAL_TOL_CFG=0,0.5,2` (существующий
config-нож C1, RANDOM-гейт по умолчанию off → действует на всех картах; escape из локального
оптимума в сконвергировавших свипах). Запущен.

### 2026-07-10 — anneal_tol: tol=0.5 = КАНДИДАТ №2 (флагман +1.27%, согласован между планерами)
Архив: `25_anneal_sweep/` (2 краша базлайн-класса rand-D/room-500×EPIBTX_LNS, исключены).
Δ% vs tol=0 (поверх mode4-дефолта):
| | EPIBTX_LNS | PEPIBTX_LNS (флагман) |
|---|---|---|
| tol=0.5 | +0.86% (maze +4.6 tunnel +1.5) | **+1.27%** (maze +3.8 room +3.0 simple +1.8 rand +0.4) |
| tol=2 | +1.04% | −0.38% (перебор) |
Механизм: после строгой конвергенции LNS-свипы получают threshold-accepting (принимать
ухудшение ≤ tol) + best-incumbent restore — escape из локального оптимума на впустую жгомом
бюджете. Пик у 0.5. s1 не двигается (90 — at-goal уже решён mode4). **Confirm (0 vs 0.5)
запущен** — если подтвердится, стек mode4+anneal ≈ +2% на флагмане.

### 2026-07-10 — anneal confirm: направленный small-win (2-run avg +0.6-0.8%, шумит)
Архив: `26_anneal_confirm/` (0 крашей). Run-2: EPIBTX_LNS +0.44% (был +0.86), флагман +0.34%
(был +1.27). Направление 4/4 планер-прогонов положительное, но магнитуда качается и семейный
состав не воспроизводится (maze/room качели) — в отличие от rock-solid mode4-simple.
**Вердикт: small-win, tol=0.5 → дефолт ветки** (коммит d5351aca). **Финальный 2×2 стек-прогон
запущен:** `HIT_TAIL_MODE={0,4} × ANNEAL_TOL={0,0.5}` × оба LNS-планера (400 ячеек) — изоляция
вкладов + итоговая цифра сессии vs чистый flagship-baseline.

### 2026-07-10 — Финальный 2×2: mode4 solo доминирует, anneal ОТКАЧЕН из дефолта
Архив: `27_final_stack_2x2/` (4 краша базлайн-класса, все room-700 — рулетка кучкуется).
Δ% vs baseline (mode0+tol0), исключён room-700:

| | EPIBTX_LNS | PEPIBTX_LNS (флагман) |
|---|---|---|
| mode4 solo | +1.02% (s1=93) | **+1.69%** (s1=93) |
| anneal solo | +0.09% | +0.37% |
| стек | +0.39% (maze −5.2) | +0.82% (maze −3.9) |

**Выводы:** (1) **mode4 flagship 3-run: +0.64/+1.17/+1.69 = avg +1.17%** — стабильный керн;
s1=93 во всех. (2) anneal solo 3-run avg +0.66% (1.27/0.34/0.37 — шумит), в стеке с mode4
аддитивности НЕТ (stack < mode4-solo на обоих планерах, maze-хаос) → **дефолт откачен к 0**
(недоказанное не шипим). (3) ib=8 confirm запущен (последний открытый хвост).

### 2026-07-10 — ib=8 confirm: РЕФУТИРОВАН (знак флипнулся)
Архив: `28_ib8_confirm/` (0 крашей). Флагман ib=8 vs ib=4: run-1 +0.58% → run-2 **−0.60%**
(avg ≈ 0, знак нестабилен); EPIBTX_LNS +0.45 (шум). **ib=4 остаётся дефолтом, ось закрыта.**

### 2026-07-10 — Микроскоп simple-2/tunnel-2 (2 агента): residual = ЛЕГИТИМНАЯ координация
Trace (mode4-дефолт, target-принт): t10-30 на simple-2 — **head-on target swap**: errand r0
(cell1) ПОД r1, errand r1 (cell2... фактич. traject) под r0 — взаимная блокировка, разрешается
side-step'ом за 1-2 boundary (≈оптимум для swap на 3×3). Плюс completion-latency (агент обязан
СТОЯТЬ на errand'е до тика завершения — это блокирует чужой errand, неустранимо планером).
**Вывод: на микро-картах planner-choice уровень ВЫЧИЩЕН** (после mode4 артефактов не видно);
остаточный plW = координация + TaskManager-latency. Идле-агенты паркуются target=своя клетка
(bridge idle_agent_target) — «идле-сквоттинг чужого errand'а» как рычаг ограничен (идле
возникает только при голоде задач; push-chains и так выселяют).
**Запущен свип `LORR_LNS_RAND_OP_ORDER=0,0.1,0.3`** (случайный старт перебора op в try_build —
последний невскрытый LNS-диверсификатор из семейства random-walk идей).

### 2026-07-10 — rand_op_order: РЕФУТИРОВАН (несогласован между планерами)
Архив: `29_rand_op_order/`. EPIBTX_LNS p=0.1 +1.0% (maze-хаос +5.5) / p=0.3 −0.28; флагман
p=0.1 −0.26 / p=0.3 +0.46 — немонотонно и противоположно между планерами = шум. Ось закрыта.

### 2026-07-10 — 🔧 КРАШ-КЛАСС: КОРЕНЬ НАЙДЕН И ПОЧИНЕН (2 hot-path писателя)
Пивот на самый ценный остаток — SIGSEGV-класс. Дожатая механика: `simulator_time_limit=100ms`;
переполнение чанков = k лишних записей при `k ≥ 10000−t` → в последних тиках достаточно
ОДНОГО 100ms-хиккапа `next_command`. Кластеры (room-700×4 / maze-400×4 в одном прогоне) =
**диск-шторм**: одинаковые по длительности соседние ячейки финишируют одновременно и пишут
свои 40MB out.json → у ещё бегущих write() блокируется.
**Писатель №1: predict-NDJSON** (`predict_quality_sink.cpp`) — fprintf+**fflush КАЖДЫЙ
boundary**. Фикс: setvbuf 64KB, без per-round fflush, явный `flush_sink()` из saveResults
(локальная правка CompetitionSystem.cpp — на eval пропадает вместе с sink'ом = механика
bench-only). Верификация v1: краши **4/200 → 1/200**; выживший — та же сигнатура сразу после
`[STEP_LNS] tick=9995` лог-строки ⇒
**Писатель №2: unbuffered stderr** — `std::cerr` unitbuf → write() на КАЖДУЮ LOG-строку.
Фикс (log.hpp): stderr не-терминал → setvbuf 64KB + unsetf(unitbuf); warn/error флашатся
сразу; хвост добирает fflush(stderr) в saveResults. Терминал не тронут.
Верификация v2 (та же композиция mode 0/4 × оба LNS) запущена. Бонус v1-прогона: mode4
4-я точка флагмана +0.72% (4-run avg **+1.06%**), s1=93.

### 2026-07-10 — ✅ КРАШ-ФИКС ВЕРИФИЦИРОВАН: 0/200 (цепочка 4/200 → 1/200 → 0/200)
Архивы: `30_crashfix_v1/`, `31_crashfix_v2/`. v2 (оба фикса: predict-NDJSON буфер + stderr
буфер): **НОЛЬ крашей из 200 ячеек** на краш-композиции. Контрольный прогон №3 запущен
(цель 0/400 суммарно). spawn_task-чип дизмиснут (починено здесь).
Бонус: mode4 5-я точка — флагман +0.38% (**5-run: 0.64/1.17/1.69/0.72/0.38 = avg +0.92%**),
EPIBTX_LNS +1.82% (6-run avg +1.30%); **s1=93 во ВСЕХ прогонах** (baseline 78-82).

### 2026-07-10 — 🔍 ПОСТ-РЕВЬЮ независимым агентом (код+доки vs raw CSV): фиксы
Агент сверил все Σ-цифры с сырыми CSV (сошлись), построчно подтвердил 3 ключевых code-claim'а
(hit<non-hit инвариант — с оговорками ниже; «location в конце primitive» по ActionModel.cpp;
механику dead-tick переполнения по Simulator.cpp/set_chunk), thread-safety и байт-идентичность
mode0. Найдено и ИСПРАВЛЕНО:
1. **CRITICAL: kDefaults hit_tail_mode был 3u** — коммит 43fa322c поменял только комментарий.
   Все mode4-результаты валидны (шли env-армами), но «дефолт ветки=4» не был собран.
   Исправлено → 4u.
2. **Anneal-эксперимент мерил шум**: kDefaults `lns_anneal_tol_random_only=true` (не менялся)
   ⇒ tol действовал ТОЛЬКО на rand (там +0.14/+0.41% = шум); «maze/room/simple дельты» свипов
   25/26 — межармовый разброс байт-идентичных конфигов. Откат tol→0 правилен, но нож глобально
   НЕ ТЕСТИРОВАН (для ретеста сначала LORR_EPIBTX_LNS_ANNEAL_TOL_RANDOM_ONLY=0). Комментарий
   в config.hpp исправлен.
3. Оговорки к инварианту hit<non-hit: (а) `obj_profile_beta ≥ 2` (env-нож, default-off) может
   инвертировать ordering (non-hit raw < hit dist) — при свипах β держать =1; (б) на iron
   (ALT-HM, нижняя оценка) возможен tie hit+1 == non-hit (решает тай-брейк, инверсии нет).
4. `LORR_EPIBTX_HIT_TAIL_MODE>4` не валидируется (молча ≡ 4); op_type_neutral=1 на depth≠3
   рискует FAILED_ASSERT в get_operation_next (dedup-репрезентанты) — оба default-off ножа.
5. stderr-setvbuf после первого вывода — полагание на glibc-поведение (стандарт требует до
   первой операции); eval не затронут (LORR_LOG_LEVEL=0 → emit не компилируется).
6. Доки: PR_DRAFT противоречие «дефолт 3 vs 4» и stale 2-run цифры → исправлено; results.md
   «avg ≈ +1.36%» → точно +1.30%; blanket `.gitignore bench_results/` прятал RESEARCH.md/
   PR_DRAFT/CSV из git → ключевые артефакты force-added.

## 🏁 ИТОГИ INFINITY-НОЧИ (2026-07-09 → 07-10)
**Шипуемое:** `hit_tail_mode=4` (at-goal promotion + next-wp penalty-only) — дефолт ветки.
- **Флагман PEPIBTX_LNS dense: avg +0.92% (5 прогонов: +0.64/+1.17/+1.69/+0.72/+0.38)**, все +.
- **simple-1 («напролом», приоритет юзера): 78-80 → 93-94 (+16-19%)** на всех LNS-планерах,
  rock-solid во всех прогонах; residual = scheduler-latency границы задач (~10%) + delay 4.4%.
- EPIBTX_LNS: avg +1.31% (4 прогона). EPIBTX standalone: mode3 +2.30% (mode4 у жадного ломает maze).
- Big-карты: нейтрал (fulfill +0.4 / bos −0.1 / orz +0.2) — глобально безопасен.
**Корень (передиагностирован дважды):** at-goal spin — цель под ногами ⇒ early-hit даёт dist=0
всем стационарным op, `−desired` берёт движение-тяжёлый разворот; направление флипает от
валидности хвоста ⇒ R↔C пара на каждом errand'е (~весь rot simple-1). प्रежние диагнозы
(axis-tie, scheduler-churn) опровергнуты target-trace'ом.
**Рефутировано за ночь:** obj_profile β/κ (не флипают выбор), early_hit_bonus (флагман −2%),
inherit 2/8 (плато; ib=8 хвост на confirm), path-walk destroy (нейтрал, стенд-прайор
подтверждён), anneal-стек (не аддитивен), mode2-reward (score-инфляция, maze −12.7).
**Вскрыто попутно:** БАЗЛАЙНОВЫЙ краш-класс (~1-2%/LNS-ячейку, SIGSEGV в unmodifiable
Simulator: overrun next_command в последних тиках → чанк-переполнение; ASAN-репро упал в
mode0 → не наша регрессия; spawn_task чип заведён; главный подозреваемый требует
инструментализации). op_inherit map-split (rand +5.8/tunnel −5.4). LNS lifelong-профиль
(accept 0.0-0.17, simple 75k пустых свипов).
**Очередь идей после iter-0:** (a) trailing-rotate ops в пул (pre-turn к следующей цели;
verify_operation сейчас режет op'ы, кончающиеся поворотом) — парковка лицом к будущей цели;
(b) early_hit_bonus свип 0/1/2 (существующий knob, EPIBT18 шипал 2.0 — zero-code);
(c) inherit_bonus свип 2/4/6/8 (стабильность плана, zero-code); (d) simple-1 re-trace после
mode4 → следующий источник waste эмпирически.









### 2026-07-10 — Тест dense EPIBTX (запрос юзера): mode4 +2.14%, maze-регресс жадного НЕ воспроизвёлся
Архив: `32_dense_epibtx_test/` (150 ячеек, 0 крашей — суммарно 0/350 после краш-фикса;
компилируемый kDefaults=4u подтверждён сборкой+прогоном). within-run 0/3/4:
mode0 Σ=95669 (s1=81) → mode3 **+2.07%** (s1=88) → mode4 **+2.14%** (s1=92; simple +13.9,
tunnel +2.8, maze **+7.1**, room −0.5, rand +1.8). Iter-0-наблюдение «mode4 ломает maze у
жадного EPIBTX (−7.6)» НЕ воспроизвелось — это был maze-аттракторный шум. EPIBTX-точки:
mode3 +2.30/+2.07 (avg +2.2), mode4 +0.79/+2.14 (avg ~+1.5) — на жадном сопоставимы,
mode4 стабильно лучше по simple-1.
