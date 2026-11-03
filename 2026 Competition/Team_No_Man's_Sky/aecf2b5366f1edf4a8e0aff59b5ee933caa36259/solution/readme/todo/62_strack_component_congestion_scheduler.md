# 62. S-track scheduler: congestion-aware назначение (граф компонент + LNS) + конфиг-дрейф фиксы + source_weight regime-split

> **Статус:** research-задача, полностью code-verified 2026-07-19. Источник истины —
> код (`solution/src/scheduler/`, `solution/src/environment/component_field.*`,
> `config.hpp`), не этот файл. Родственные S-track задачи (не дублировать, читать
> вместе): [49](49_strack_scheduler_research.md) (throttle исчерпан, orz),
> [61](61_strack_smart_throttle.md) (умный throttle + малый блок),
> [26](26_strack_gap_sjf.md) (SJF/gap-история). LNS-цель — [12](12_lns_objective_metric.md),
> [29](29_lns_plateau_package.md), [32](32_objective_package.md).

## 0. Рамка S-track (важно для КАЖДОГО вывода ниже)

На Scheduling-track сервер форсит **stock планер (TFOG-PIBT, anytime) + stock executor +
guidance DISABLE** (`apply_track_profile(SCHEDULER)`: `planner.type/mode=DEFAULT`,
`guidance=DISABLE`, `executor=DEFAULT`; наш scheduler остаётся). Проверено — риска
«зашипить не тот планер» нет.

Следствия:
- **Единственный рычаг = наш `TaskScheduler` и его конфиг.** Планер поменять нельзя.
- Планер берёт `goal_locations.front()` **фиксированной целью** и только congestion-*routes*
  (перевыбрать цель не может). Наш lane-GG (orz combined-прорыв **20899**) на S-track
  **выключен** (guidance DISABLE) → плохое/сгруппированное назначение = заторы, которые
  stock-планер не разрулит.
- **Текущий S-track сабмит = #70** (`910902ef`): 93897 tasks, per-map fleet-throttle +
  spatial-spread orz(zone=48) + global `rebuild_dp` cap 300ms. **Throttle-ось ИСЧЕРПАНА**
  (задачи 49/61: пик uniform F=0.8, гибрид-потолок ≈5.59; orz троттлится максимум до
  5884@F=0.4 при конкуренте 9915). Gap vs конкурент (102068) сидит в **orz + closed-картах
  (room/maze)**, НЕ в warehouse.

Диагноз throughput orz: тем же stock-планером конкурент делает **9915**, мы — **5916**.
Это **чистый scheduler-провал коридоров** → нужен congestion-aware механизм назначения, а
не ещё один throttle. Эта задача — про такой механизм (граф компонент) + починку того,
почему он пока не работает (жадность), + два дешёвых конфиг-фикса рядом.

---

## Часть A — дешёвые конфиг-фиксы (сделать ПЕРВЫМИ, near-free, high-confidence)

### A1. 🚨 fulfill-C потерял S-track throttle → регресс на следующем S-track сабмите

**Факт (code+git).** #70 шипил fulfill-C с `active_nearest_fraction=0.5` (пик S-track-свипа:
8979@0.5, +74% над F=1.0). 2026-07-17 (`61fff8d4`) `test_config_override(TestType::FULFILL_C)`
(`config.hpp:3175-3210`) переписали под **Combined**-рычаг `.planner_mode = LEAD_STEP(X=3)` и
**throttle СНЯЛИ** (коммент в коде прямо: «SYNC_STEP + throttle 0.5 → LEAD_STEP(X=3), throttle
СНЯТ»). Но `planner_mode` на S-track — **no-op** (stock планер) → на текущем `main` S-track
fulfill-C поедет **F=1.0 (без throttle)**.

**Почему это баг:** Combined-улучшение (fulfill-C LEAD_STEP, реальный combined-выигрыш +91%)
затёрло S-track-настройку. Твои текущие числа (fulfill-C 9234, +0.037 = ВЫИГРЫШ) — это #70 с
throttle. Пересоберёшь S-track с `main` → fulfill-C провалится к baseline (свип: F=1.0 ≈ ×0.2
от throttled).

**Фикс:** S-track-профиль fulfill-C throttle должен жить независимо от Combined planner_mode.
Варианты: (а) вернуть `active_nearest_fraction=0.5` в FULFILL_C override, не трогая
planner_mode (оба поля в одном `TestConfigOverride` — не конфликтуют, planner_mode no-op на
S-track, throttle no-op на Combined т.к. `active_nearest_fraction` гейтится `track==SCHEDULER`
в bridge); (б) вынести S-track throttle в `strack_scheduler_override` (там уже per-map mode/
reassign). Проверить: `active_nearest_fraction` в `TestConfigOverride` реально применяется на
S-track (`apply_test_config_overrides`, `shared_env_bridge.cpp:167-423`), гейт `track==SCHEDULER`.

### A2. reassign-OFF S-track профиль НЕ подключён (мёртвый флаг)

**Факт (code).** `strack_scheduler_override` (`config.hpp:~3285`, per-map: fulfill/iron →
`{mode=DEFAULT, reassign=0}`, прочие → BG+reassign) гейтится `scheduler.strack_profile`
(`config.cpp:672`), который в `kDefaults` = **false**, `apply_track_profile` его НЕ ставит, и
ни один сабмит/скрипт его не выставлял (git -S verified). → На КАЖДОМ реальном S-track сабмите
(вкл. #70) **все карты шли BACKGROUND+reassign** (коммит `910902ef` подтверждает «TOPK
BACKGROUND+reassign»). Ранжированная идея #1 «reassign-off для fulfill» (`strack_improvement_ideas.md`)
— **не разведена в бой.**

**Что сделать:** A/B `LORR_SCHEDULER_STRACK_PROFILE={0,1}` на fulfill-A/B/C (+ orz, bos, rand-A)
под `--planners DEFAULT --executors DEFAULT --guidances DISABLE`, пин `LORR_PLANNER_MODE=DEFAULT`.
⚠ Ожидание неоднозначно: `strack_gap_2026-07-02` отмечает, что под reassign-OFF на fulfill-A/C
`n`=newly-free мал → в steady-state там **Hungarian**, не greedy; выигрыш reassign-off не
доказан на stock-планере (замерялся под EPIBTX). Сначала измерить, потом решать. Родня
`04_strack_history.md PART D` (sync reassign-on = HARD FAIL −63% rand / −80% fulfill-A → reassign
viable только под BG+cap).

### A3. stale-комменты source_weight (дока/коммент лгут, код прав)

- `config.hpp:~4099-4104` (greedy-блок): коммент «Оставляем **sw=2** как баланс», факт
  `.source_weight = 1`. Устарел после правки «sw=1 везде» 2026-06-28.
- `schedulers.md:89`: MULTI_GREEDY описан «`source_weight=5`», факт **1** (`config.hpp:~4121`).

Поправить коммент/доку (не код). Мелочь, но при ресёрче sw введёт в заблуждение.

---

## Часть B — source_weight: тестировали ли ≠5? (прямой вопрос пользователя)

**Флагман TOPK_HUNGARIAN_GREEDY: `source_weight=5`** (`config.hpp:~4151`, env
`LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT`). Формула `dist = sw·hm(robot→wp0) + task_metric`
(`topk_hungarian_greedy_scheduler.cpp:~115`). sw — «главный реально динамический параметр»,
**немонотонный** (большой sw гонит всех к ближайшему pickup → zone congestion на open-картах).

История свипов (code-verified):

| Направление | Значения | Итог | Источник |
|---|---|---|---|
| **Вверх** | {5, **9**, 13, 17} на dense+fulfill-A | номинальный пик sw=9 (~+1% dense), **в пределах шума** (дельты 0.05–1.56%, driver-карта флипает) → не адоптировано | кампания 2026-06-19, `baselines.md:114`, `git 19fabe21` |
| **Вниз** | только крайность **sw=1** | **подтверждённый eval-регресс** −0.114 score, 0 LH (rand-A −20%, iron/fulfill/bos просели) | сабмиты #26/#51/**#69** |
| ранние GREEDY | 1,2,5 | немонотонно по типу карты: bos/rand→5, fulfill→1, orz/room/maze→~2 («sw меняет режим, не интерполирует») | #2/#3/#5, `improve.md:90` |

**Пробелы (НИКОГДА не мерялись):**
1. **TOPK sw ∈ {2,3,4}** — вообще не свипались (вверх шли {5,9,13,17}, вниз только 1).
2. **Per-map / per-regime split.** Был per-map override (fulfill-A/B→sw1, fulfill-C→sw2) — его
   **удалили** в #69; сейчас равномерно sw=5. **N-gated split** (sw=1 только на больших
   heap-картах N≥threshold=2000, где Hungarian всё равно не работает; sw=5 на малых
   Hungarian-картах) — **НЕ реализован**, только гипотеза (`strack_improvement_ideas.md:106`).
   #69 провалился именно потому, что global sw=1 убил rand-A (N=1500, **Hungarian-режим**) —
   N-gated его бы не тронул.

**Что сделать:** свип TOPK sw ∈ {1,2,3,4,5} **per-map через `strack_scheduler_override`** (НЕ
глобально) на heap-картах где sw реально работает: **fulfill-B (N=5000), orz (4000), bos
(2000)** — они всегда в `solve_greedy_heap` (n≥threshold), где sw=5 переутяжеляет «кто ближе к
pickup». Малые (rand-A/room/maze, Hungarian) не трогать (там sw=5 оптимум). Реализация:
добавить `topk_source_weight` обратно в `StrackSchedulerOverride` (был, `set_topk_source_weight`
+ `shared_env_bridge.cpp:~418` живы), default-сентинел 0 = «не трогать» = байт-в-байт.

---

## Часть C — ГЛАВНОЕ: congestion-aware назначение через граф компонент (+ нужен ли LNS)

> Идея пользователя (2026-07-19): у нас есть граф компонент; если агент r возьмёт задачу t,
> он пройдёт по графу определённый путь → +1 на рёбрах пути; по формуле видим, сколько
> агентов пройдёт по каждому ребру (зная его ширину) → штрафуем перегруз. **Учитывать ВСЕХ
> агентов, включая занятых/едущих.** Гипотеза: жадный TOPK так грамотно не распределит →
> возможно нужен LNS-шедулер.

### C1. Что УЖЕ реализовано — verified по коду ✅ (`COMPONENT_TOPK_HUNGARIAN`)

Код: [`component_topk_scheduler.cpp`](../../src/scheduler/hungarian/component_topk_scheduler.cpp),
[`component_field.hpp`](../../src/environment/component_field.hpp). Наследник флагмана TOPK.

- **Граф компонент** (`ComponentField`): узел = ручная компонента (число клеток), **ребро =
  смежность, `capacity` = ширина контакта** (число пар 4-соседних клеток из разных компонент)
  = прокси пропускной способности (`component_field.hpp:37-39,94`). ⚠ **Рисуется вручную**
  per-map в GG-редакторе → `<map>_component.txt` (есть для maze/room/orz; на новых картах поля
  нет → фича off). all-pairs `next_hop` + weighted-пути (Дейкстра по «графу дверей», wall-aware,
  `ensure_weighted_paths`, `:101-113`) — на maze ≈ дерево, на room с обходами взвешенные.
- **Проекция маршрута +1** (`refresh_component_state` → `add_route_load`, `:161-180`): для
  агента идём `next_hop`-путём компонента→компонента, `comp_edge_load_[edge]++` на каждом ребре.
- **Формула штрафа** (`pair_penalty`, `:182-212`): `Σ_edge (component_lambda·same_load +
  headon_lambda·opposite_load) / capacity(edge)` — **нагрузка на ширину ребра**, направленно
  (попутный vs встречный поток штрафуются раздельно; head-on отдельным λ). Плюс temporal-бакеты
  (`time_hops`: агенты в разное время не полностью коллидят).
- **✅✅ Учёт ВСЕХ занятых/едущих агентов — ЕСТЬ.** `update()` (`:43-50`) снимает
  `committed_task_[r] = robots[r].task_id` для **всех** роботов; `refresh_component_state`
  (`:92-112`) проецирует маршрут каждого робота **с committed-задачей** (позиция → все
  waypoints), т.е. занятые/mid-flight агенты **входят** в load-поле. Ровно как ты хочешь.
- **Штраф в стоимость** (`get_dist`, `:52-70`): `base + comp_pair_penalty_[from][to] +
  task_route_penalty_[t]` — кандидат (r,t) дороже, если его путь идёт через перегруженные рёбра.
- `component_lambda=0` (default) или пустое поле → байт-в-байт TOPK.

**Итог C1: механика, которую ты описываешь, реализована почти целиком** (граф, +1 по пути,
load/ширина, head-on, wall-aware пути, temporal-бакеты, И все занятые агенты). Одно
уточнение-приближение: занятой агент проецируется от ТЕКУЩЕЙ позиции через ВЕСЬ target-chain
(вкл. уже пройденный pickup) → лёгкий over-count ранних сегментов (`:99-100`, осознанно).

### C2. Чего НЕ хватает — почему TOPK жадный «не распределит» (твоя догадка ВЕРНА) ❌

**Корень (code-verified):** `comp_edge_load_` + `comp_pair_penalty_`(K×K) + `task_route_penalty_`
строятся **ОДИН раз** в `refresh_component_state` (после базового `update`, до `rebuild_dp`),
дальше **read-only** (`:74-75` коммент прямо: «таблицы read-only на время параллельного
rebuild_dp»). Во время solve:
- **greedy heap** (`solve_greedy_heap`, большие карты N≥2000: orz/fulfill/bos/iron) назначает
  из **замороженного** поля и **никогда не re-price'ит** — на skip лишь re-push'ит следующий
  index ТОГО ЖЕ робота, cost не меняется. Маршруты только что назначенных **free**-роботов
  **НЕ добавляются** обратно в load.
- даже **Hungarian** (малые карты N<2000: maze/room/rand-A) минимизирует Σ(base + **frozen**
  penalty) — one-shot против замороженного поля, тоже не видит self-load своего же назначения.

**Следствие = ровно твоя интуиция:** load-поле отражает только **занятый** флот; при
назначении **free**-роботов в одном solve, если у 100 роботов дешёвая задача идёт через один
слабозагруженный коридор — жадность отправит туда всех 100, **никто не видит затор, который
они коллективно создают этим раундом**. Congestion-objective — **глобальная, несепарабельная**
функция назначения (сдвиг одного робота меняет load → меняет штраф ДРУГИХ), а жадность/one-shot
Hungarian её структурно **не оптимизируют**. Нужен итеративный оптимизатор полного назначения.

### C3. Фикс 1 (дешевле) — within-solve incremental reprice жадности

Сделать жадность self-aware: после каждого `add(r,t)` штамповать маршрут (r→t) в
`comp_edge_load_` и **лениво re-price'ить кучу** (lazy-deletion PQ: push обновлённый cost,
при pop проверять актуальность). Тогда 101-й робот видит load, созданный первыми 100.
- Heatmap-free (self-induced внутри solve) → S-track-blocker DHM (`strack_improvement_ideas.md`
  #3) не применяется.
- Риск бюджета при N=10000 (O(path_len) на pop + re-push) → caps на длину пути/число зон +
  large/GAME-gate. Начать с самого дешёвого (только endpoint-cell load, без полного пути).
- Флаг `LORR_SCHEDULER_COMPONENT_WITHIN_SOLVE` (default 0 = байт-в-байт). Верифицировать W=0 ==
  baseline.
- Это ранжированная идея #6 (`strack_improvement_ideas.md:203`), но с реальным HM-gradient/
  component-путём (НЕ straight-line, из-за которого удалён старый `CongestionGreedyScheduler`).

### C4. Фикс 2 (принципиальный) — LNS-шедулер с component-congestion objective (твоя LNS-идея)

**Почему LNS.** LNS оценивает **полное** назначение (все free-роботы расставлены) и
итеративно улучшает → **видит коллективный load и может перебалансировать** (снять робота с
перегруженного коридора на менее загруженный). Это единственный класс, который оптимизирует
несепарабельную congestion-цель. Твоя догадка «понадобится LNS» — обоснована.

**Что есть / чего нет.** Шедулеры `LNS`/`LNS2` уже реализованы
([`schedulers.md`](../scheduler/schedulers.md), warm-start + initial-fill + replace/swap loop,
objective_kind ∈ {SUM, SUM_SQ, P95_SUM, SOFT_MAKESPAN...}), НО **component-congestion objective
среди них НЕТ.** Это и есть работа.

**Дизайн (buildable):**
1. Держать **live** `comp_edge_load_`, отражающий ТЕКУЩЕЕ полное назначение (занятые + все
   назначенные free) — инкрементально: назначил r→t2 вместо t1 → снять маршрут(r,t1),
   добавить маршрут(r,t2).
2. Objective = `Σ base_cost(r) + λ·Σ_edge f(load_e / capacity_e)`, где **f выпуклая**
   (напр. `(load/cap)²` или waterfill) → концентрация дороже размазанного → спред выгоден.
3. LNS-move (reassign r: t1→t2 / swap): инкрементально обновить load, посчитать Δobjective
   (own base-Δ + Δ штрафа по затронутым рёбрам). Accept при Δ<0, anytime.
4. Init — из TOPK+component (C1) как warm-start → LNS доводит спред.
5. Флаг `objective_kind = COMPONENT_CONGESTION` (+ `component_lambda`), default off = байт-в-байт.

⚠ Бюджет: incremental load-update по затронутым рёбрам (не полный пересчёт) обязателен, иначе
O(edges) на move не влезет на orz/fulfill. Малые карты (maze/room, N<threshold) — LNS дёшев,
там начать (и там же component рисован).

**Открытый под-вопрос:** LNS-как-шедулер на S-track **уже проваливался** (#15/#16, plain LNS
без congestion-цели). Отличие тут — **новая цель** (congestion-спред), а не сам LNS. Но риск
переноса реален → сначала малые карты, честный A/B vs TOPK+component (C1) и vs within-solve (C3).

### C5. ⚠ Почему component-шедулер сейчас ВЫКЛЮЧЕН (и что это меняет)

`component_lambda=0` на всех картах (`config.cpp` default). Component был шипнут (#80,
maze/room λ10) → **eval net-негатив**, откачен (#81, scheduling-23; 3-точечная валидация:
maze-A 198→164→200, maze-B 242→197→226 — dev +5.68% НЕ перенеслась на eval N=50). На **orz** —
нейтрал/негатив (2026-07-17: коридоры безальтернативны, component ≈ throttle, ANF 0.4 остаётся
потолком; свод в `readme/scheduler/results.md`).

**Что это меняет для задачи:** component в текущей **жадной/one-shot** форме на eval не
окупился. Гипотеза этой задачи — **greedy-blindness (C2) и есть причина**, и фикс (C3
within-solve reprice / C4 LNS-objective) может оживить. НО: не факт, что оживит — держать
default-off, гнать честный A/B, и если после C3/C4 всё равно нейтрал на eval → component как
класс закрыть (записать в «dead-ends»). НЕ шипить на основании dev-плюса (правило проекта: малые
карты — eval-лотерея ±10-20%, dev≠eval).

### C6. Тест-протокол Части C (S-track фрейм)

- **Фрейм:** `--planners DEFAULT --executors DEFAULT --guidances DISABLE`, пин
  `LORR_PLANNER_MODE=DEFAULT`. Scheduler `COMPONENT_TOPK_HUNGARIAN` (или TOPK+within-solve /
  LNS-component). Поле компонент рисовано → maze/room/orz (проверить наличие
  `guidance_graphs/<map>_component.txt`, иначе нарисовать `scripts/visualize_gg.py` слой
  "components").
- **Threading по размеру карты** (см. `solution/CLAUDE.md` / `run_remote.md`): maze/room →
  `--parallel 16 --threads 1`; orz → `--parallel 1 --threads 30` серийно. НЕ смешивать размеры.
- **A/B:** component OFF (`component_lambda=0`) vs ON (свип λ) vs ON+within-solve (C3) vs
  LNS-component (C4). **Малые карты — 2 прогона** (шум ±10-20%), явно сообщать разброс.
- **Threshold/acceptance (объявить ДО первого теста):** «работает» = Σ по картам где рисован
  граф выше TOPK-baseline **вне шума** (малые 2-run, разброс сообщать). Systematic-плюс dev,
  который не переносится на eval → НЕ шип (правило C5).
- **Локализуй покомпонентно:** сравнивать per-map (maze-A / maze-B / room-A / room-B / orz
  отдельно), не только Σ. Самый большой сдвиг — точка для копания.

---

## Часть D — orz (главный приз −0.191, тяжёлый) — детали в задаче 49/38

Глобальный throttle исчерпан (5884@F=0.4 << конкурент 9915). Незакрытые рычаги (задача 49):
- **точечный `throttle_stuck_zone`** (в конфиге, default-off): динамический throttle ТОЛЬКО в
  застрявших зонах-коридорах, не глобально. Свип `_zone`×`_ticks`×`_min`(×`_park_owners`) на orz.
- Component на orz = throttle-эквивалент (коридоры безальтернативны, обхода нет) → C3/C4 вряд ли
  сдвинут orz (проверить, но приоритет низкий на orz; component целит maze/room с обходами).
- Congestion-сигнал из `snapshot->curr_states` (НЕ execution-heatmap — он мёртв на S-track,
  stock executor его не кормит, `strack_improvement_ideas.md` #3 blocker).

⚠ Честно: в orz вложено больше всего (scheduling-24/25/26 — почти всё negative), отдача
убывающая. Component/LNS (Часть C) целит **closed-карты (maze/room, коллективно −0.33 под
текущей нормировкой, score-плотность ×100)**, где есть обходы и congestion-спред реально помогает
— это лучший ROI, чем orz.

---

## Приоритет исполнения

1. **A1 + A3** (fulfill-C throttle-фикс + stale-комменты) — near-free, верни #70-throttle
   fulfill-C, поправь коммент. Собери актуальный S-track baseline с `main`.
2. **B** (source_weight per-map свип {1,2,3,4} на fulfill-B/orz/bos через
   `strack_scheduler_override`) — дёшево, дыра {2,3,4} + N-gated никогда не мерян.
3. **A2** (reassign-off A/B) — дёшево, флаг мёртв, измерить.
4. **C** (component-congestion, ГЛАВНОЕ): C1 подтверждён → **C3 within-solve reprice** (дешевле)
   → если сигнал есть → **C4 LNS-component-objective** (принципиальный). Малые карты (maze/room)
   первыми — там граф рисован и LNS дёшев.
5. **D** (orz `throttle_stuck_zone`) — параллельно/после, низкий ROI (задача 49).

**Общий threshold задачи:** цель — S-track total > #70 (93897 tasks / 5.103 текущая нормировка)
и сокращение gap до конкурента (102068 / 5.489). Любой лежащий рычаг — дельта вне шума vs #70
(малые 2-run; orz/warehouse 1-3% 1-run). Всё под флагом default-off/reversible. Каждый шаг →
запись в `readme/scheduler/results.md` + строка в `readme/scheduler/baselines.md` (правило
проекта). Ветка `scheduling-27+` (свободный номер: `git branch -a | grep scheduling-`).

## Ключевые code-якоря

- Component: [`component_topk_scheduler.cpp`](../../src/scheduler/hungarian/component_topk_scheduler.cpp)
  (`update:43`, `get_dist:52`, `refresh_component_state:76`, `add_route_load:161`, `pair_penalty:182`),
  [`component_field.hpp`](../../src/environment/component_field.hpp) (capacity=ширина `:39/94`,
  `next_hop:101`, weighted `:105`).
- Base TOPK / greedy heap (frozen, no reprice): `topk_hungarian_greedy_scheduler.cpp`.
- LNS objectives: [`schedulers.md`](../scheduler/schedulers.md) (`LNS`/`LNS2`, `objective_kind`).
- Config-дрейф: `config.hpp:3175-3210` (FULFILL_C override), `strack_scheduler_override:~3285` +
  `config.cpp:672` (`strack_profile`), `config.hpp:~4099/4104` (sw stale-коммент),
  `bridge/shared_env_bridge.cpp:167-423` (`apply_test_config_overrides`).
- source_weight: `config.hpp:~4151` (topk sw=5), `set_topk_source_weight` (`config.cpp:~922`).
