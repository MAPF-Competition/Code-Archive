# 51. fulfill-A / fulfill-C: разобрать «особенный» eval-тест + delay-robustness

> Заведено 2026-07-12, расширено 2026-07-12 (запрос юзера: разобрать fulfill-A vs
> fulfill-C, понять что за «особенный» eval-тест fulfill-C, расписать как собрать
> matching-стенд). Приоритет P1. Главный eval-разрыв: наши ~9968 vs конкурент
> **22235** (был 19272, 2026-07-12 +15.4%), score 0.448.
> Первичный разбор экспериментов — [loop_ideas/fulfill_c_delay/2026-07-12_investigation.md](../../../loop_ideas/fulfill_c_delay/2026-07-12_investigation.md).
> Сырьё: `bench_results/20260712_fulfillC_delay_ladder/`.

> **🎯 РАЗГАДАНО 2026-07-13 (кампания H-taskdist, planning-46):** eval fulfill-C =
> **Distance-based task distribution** (H-taskdist из §3 подтверждена, H-delay для ЗНАКА
> окончательно опровергнута). Faithful-стенд = клоны **fulfill-C-D1H/D2H** (distance-based
> задачи по бакет-механике официального генератора, сегменты 93/37 клеток vs 215 random +
> delay 40% mag6-18): знак SYNC>STEP воспроизведён (ratio 1.14/1.20 при random-контроле
> 1.06; eval 1.17). Матмодель: наша eval-эффективность A=21.8%≈C=21.5%, конкурент C=49.4%
> = «мы на почти-без-delay» → короткие distance-задачи конвертирует SYNC (факт каждые 10
> тиков), а STEP слепнет окном. **Per-map override FULFILL_C = EPIBTX+SYNC_STEP вкоммичен**
> (config.hpp test_config_override). Негативы кампании: BACKGROUND fresh-wait НОЛЬ (лаг
> назначений редок — 0.3% бюджета), PREDICT_DELAY_PREFIX=-3 дефолт оправдан (+3.5% над -1),
> DHM на дистанс-задачах всего +3.8% (SYNC+DHM отложен). Полный разбор:
> [loop_ideas/fulfill_c_delay/2026-07-13_taskdist_stand.md](../../../solution/loop_ideas/fulfill_c_delay/2026-07-13_taskdist_stand.md),
> results.md планера (2026-07-13), baselines_modes_depth.md. Открыто: §6 delay-robustness
> сверх SYNC (конкурент 22235 всё ещё 2× выше) — теперь качать НА D-СТЕНДЕ.

---

## 0. TL;DR — что происходит на fulfill-C

**fulfill-C — НЕ planning-bound, а delay-bound.** На fulfill-A наш стек (planner+executor+
guidance) даёт **+82–91%** над «сток-планер + только наш scheduler» (S-track); на eval
fulfill-C — всего **+8–16%**. То есть на fulfill-C наш планер почти не работает — ровно
как в S-track-сабмите. Причина: под **гораздо более жёстким eval-delay** огромная доля
агентов заморожена (forced Wait) → преимущество планера испаряется. Конкурент вдвое
delay-робастнее (0.77 vs 0.40 tasks/тик). **Наш локальный `fulfill-C.json` — не тот тест:
его delay слишком мягкий** (даёт 2× eval-скора). Задача: (1) собрать faithful-eval-C стенд
калибровкой delay до ~9968@25k флагманом; (2) на нём качать delay-robustness.

> **🟢 ОБНОВЛЕНИЕ 2026-07-12 (сабмит #72, eval-flip): SYNC_STEP РАБОТАЕТ на fulfill-C на eval —
> «SYNC мёртв» ОПРОВЕРГНУТО.** Чистый A/B EPIBTX (менялся только mode): fulfill-C STEP 9678 →
> **SYNC 11368 (+17.5%)**. Локальное расследование говорило «STEP ≥ SYNC» — но на мягком local
> delay; на eval-жёстком delay SYNC delay-робастнее (ресинк ближе к per-tick vs слепой 10-тик
> горизонт). Подтверждает исторический паттерн #31 STEP 6248 → #32 SYNC 11820 (+89%). ⚠ SYNC
> КАТАСТРОФИЧЕН на iron (−98%)/fulfill-A/B (−46/−60%) → **строго per-map рычаг для fulfill-C.**
> **🎯 Прямой сабмит-кандидат:** флагман + `test_config_override` FULFILL_C = {planner_type=EPIBTX,
> planner_mode=SYNC_STEP} → fulfill-C 9968→~11368 (+14%), +0.06 total (#52-стиль override).
> Разбор — [submission/72-flip-sync-step.md](../problem/submission/72-flip-sync-step.md).

---

## 1. fulfill-A vs fulfill-C — точная дельта (по коду)

Обе карты — байт-идентичны, кроме **3 параметров** (map/agents/tasks/delayConfig одинаковы):

| ось | fulfill-A | fulfill-C | где задаётся |
|---|---|---|---|
| `agentCounter` (Max counter, тиков/действие) | 5 | **10** | JSON `example_problems/warehouse.domain/fulfill-*.json` |
| `sim_ticks` (Simulation length) | 30000 | **25000** | `scripts/benchmark.py` TEST_SYSTEM_PARAMS (A:713, C:672) |
| `plan_budget_ms` (Min comm time) | 5000 | **3000** | `scripts/benchmark.py` TEST_SYSTEM_PARAMS (A:714, C:673) |
| map / teamSize / tasks / delayConfig | одинаковы (warehouse_long_corridor_large, 10000, 2-3 errands, pDelay 0.003/2-8) | | JSON + `.agents`/`.tasks` |

**Ни одна из этих 3 осей НЕ объясняет eval-разрыв:**
- `agentCounter 5→10` — **поглощается** длиной сима: локальный EPIBTX3 @25k на base-C =
  **21273 ≈ fulfill-A**. Наивная «физика» (2500 vs 6000 cell-moves → 0.417×) ОПРОВЕРГНУТА.
- `plan_budget 5000→3000` — **нерелевантен** STEP-солву: async-воркер живёт в executor'е,
  темп `action_time`=100ms, а не planner-thread comm-budget; успевает за 82–122ms ≪ 980ms cap.
- `sim_ticks 30000→25000` — меньше на C, но 21273@25k всё равно ≈ A → не он.

Контраст стека (Agent-верификация по `recompute_submission_scores.py` SUBMISSIONS):

| карта | combined (флагман) | S-track (сток-планер + наш scheduler) | планер даёт |
|---|---|---|---|
| fulfill-A | ~23415 (#68=23260) | ~12254–12810 (#70=12810) | **+82–91% (≈1.9×)** |
| fulfill-C | ~9875 (#68=9968) | ~8640–9234 (#70=9234) | **+8–16% (≈1.1×)** |

→ относительный вклад планера на A в ~**6× больше**, чем на C. На C планер ≈ бесполезен.

---

## 2. Полная карта параметров eval-теста (диапазоны юзера → наши файлы)

| eval-параметр (диапазон) | где живёт у нас | ключ / флаг | наш fulfill-C |
|---|---|---|---|
| Team size (50–10000) | JSON + `.agents` | `teamSize` + `agentFile` | 10000 |
| Max counter (3–10) | JSON | `agentCounter` | **10** |
| Delay magnitude (1–200) | JSON | `delayConfig.minDelay`/`maxDelay` | 2/8 (**guess**) |
| Delay duration dist (Uniform/Gaussian) | JSON | `delayConfig.durationModel` | gaussian (**guess**) |
| Delay probability (0.0005–0.02) | JSON | `delayConfig.pDelay` | 0.003 (**guess**) |
| Delay event dist (Bernoulli/Poisson) | JSON | `delayConfig.eventModel` | poisson (**guess**) |
| Simulation length (3000–60000) | **CLI** (не в JSON!) | `--steps N` (табл. `sim_ticks`) | 25000 |
| Min comm time (250–5000 ms) | **CLI** (не в JSON!) | `--plan-budget-ms M` (табл. `plan_budget_ms`) | 3000 |
| Errands per task (2–5) | `.tasks` файл | генератор `waypoints` | **[2,3]** (~50/50) — **НЕ проверяли** |
| Task distribution (Random/Distance) | `.tasks` файл | генератор | **Random only** (distance-based НЕ реализован) |

**Известно точно:** карта, teamSize, agentCounter=10, sim=25000, budget=3000.
**Скрыто (guess):** ВСЕ 6 delay-параметров + errands + task-dist. `seed` тоже неизвестен.

⚠ **GOTCHA (`benchmark.py:3597,3604`): `--steps` default=10000 ВСЕГДА перекрывает табличный
`sim_ticks`.** Любой fulfill-C-прогон БЕЗ `--steps 25000` идёт на 10000 тиков (не 25000) →
неверные числа. `--plan-budget-ms` наоборот: default=None → берётся табличное 3000.

---

## 3. Гипотезы: что делает eval fulfill-C «особенным» (ранжировано)

**H-delay (ЛИДЕР, косвенно подтверждена).** Eval-delay в ~2× жёстче нашего guess.
- Монотонность: eval #68 = 9968@25k, но локальный флагман = 12292@10k. Один конфиг не может
  дать на 25k меньше, чем на 10k → eval-конфиг ДРУГОЙ, и жёстче.
- Лестница delay-клонов @25k: base 1.5%→21273, C-1 6%→18658, C-2 18%→16049, C-3 34%→14328 —
  **все выше eval-9968** → eval-delay жёстче 34% agents-in-delay (нигде локально не смоделировано).
- Модель доли: `agents_in_delay ≈ pDelay × avg_dur` (avg=(min+max)/2). Чтобы уронить флагман
  до 9968, нужно ~40–50%: напр. pDelay 0.01–0.02 × magnitude 20–60.
- **Почему асимметрия (мы 2×, конкурент ≈0):** delay морозит агентов → planner-advantage
  испаряется у нас, но delay-РОБАСТНЫЙ решатель (рероут вокруг заморозок; карта роутабельна)
  почти не страдает. Конкурент 0.77/тик vs наш 0.40/тик.

**H-errands (НОВАЯ, не проверялась).** Eval-C может иметь больше errands/task (до 5) — наш
локальный `.tasks` = [2,3]. Больше errands = длиннее каждая «задача» = меньше finished.
⚠ Контраргумент: конкурент C (22235) ≈ его A → C не намного тяжелее A ДЛЯ ХОРОШЕГО решателя;
больше errands ударило бы и по нему → **вероятно errands на C = как на A (2-3)**. Но проверить
дёшево (сгенерить [2,3,4,5]-клон, замерить эффект).

**H-taskdist (НОВАЯ, не проверялась, + code-gap).** Eval-C может быть Distance-based (таски
дальше от агентов → длиннее travel). У нас генератор ТОЛЬКО Random; distance-based **не
реализован** (нужен новый генератор). Тот же контраргумент, что errands (конкурент бы просел).

**H-distributions (НОВАЯ, дёшево).** Eval может использовать Bernoulli (не Poisson) и/или
Uniform (не Gaussian) для delay. При той же pDelay/magnitude меняет хвост/кучность заморозок.

**Итоговая рабочая гипотеза eval fulfill-C:** = fulfill-A конфиг + `agentCounter 5→10` +
**сильно более жёсткий delay** (~40–50% agents-in-delay); errands/task-dist — скорее как у A
(иначе конкурент бы просел), но проверить. delay — главный и, вероятно, единственный
недостающий кусок.

**⚠ Всё это ИНФЕРЕНС** (монотонность + 2×-ratio + асимметрия-vs-конкурент), сам eval-JSON
никто не читал. Прямой верификации нет — только подгонка под наблюдаемые 9968 и поведение.

---

## 4. Как собрать matching-стенд (рецепт, всё проверено по коду)

Цель: локальный fulfill-C-инстанс, на котором **флагман** даёт ~9968@25k → faithful eval-proxy.

**Шаг 1 — (если меняем errands/teamSize) сгенерить `.agents`+`.tasks`** (чистый Python
data-gen, НЕ билд/бенч — можно локально): добавить в `GENERATORS` в
`scripts/generate_test_system_inputs.py` (после :168):
```python
"fulfill-calib": {
    "map": "example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map",
    "agents_out": "example_problems/warehouse.domain/agents/fulfill-calib_10000.agents",
    "tasks_out":  "example_problems/warehouse.domain/tasks/fulfill-calib_10000.tasks",
    "team_size": 10000, "tasks_count": 100000,
    "waypoints": [2, 3],            # errands; для H-errands → [2,3,4,5]
    "seed": 5100,
},
```
`python3 scripts/generate_test_system_inputs.py --only fulfill-calib --force`.
(Distance-based — НЕ доступно; сначала дописать distance-weighted sampling в `sample_tasks`.)

**Шаг 2 — создать JSON** `example_problems/warehouse.domain/fulfill-calib.json` (teamSize,
agentCounter, **delay** тут):
```json
{ "mapFile": "maps/warehouse_long_corridor_large.map",
  "agentFile": "agents/fulfill-calib_10000.agents", "teamSize": 10000,
  "taskFile": "tasks/fulfill-calib_10000.tasks", "numTasksReveal": 1.5,
  "version": "2026 LoRR", "agentCounter": 10, "agentSize": 1.0,
  "delayConfig": { "seed": 0, "minDelay": 20, "maxDelay": 60,
    "eventModel": "poisson", "pDelay": 0.012,
    "durationModel": "gaussian", "gaussMeanRatio": 0.5, "gaussStdRatio": 0.22 } }
```
(minDelay/maxDelay/pDelay — свипаемые ручки калибровки; пример ≈ pDelay 0.012 × avg 40 ≈ 48%.)

**Шаг 3 — зарегистрировать сценарий** в `scripts/benchmark.py` TEST_SYSTEM_PARAMS (:842):
```python
"fulfill-calib": { "input": "example_problems/warehouse.domain/fulfill-calib.json",
    "map_type": "WAREHOUSE", "sim_ticks": 25000, "plan_budget_ms": 3000 },
```

**Шаг 4 — прогон флагманом (не EPIBTX3!), ОБЯЗАТЕЛЬНО `--steps 25000`:**
```
./scripts/run_remote.sh --scenario fulfill-calib \
    --steps 25000 --plan-budget-ms 3000 --delay enable \
    --parallel 1 --threads 16 --build-jobs 32
```
(10000 агентов × 25000 тиков — дорого; `--parallel 1` при RAM-давлении. Флаги планера опущены
→ компилируемый флагман kDefaults PEPIBTX_LNS+ALNS/STEP.) Метрика — `numTaskFinished` в
`logs/`. Альтернатива без правки benchmark.py: `--input …fulfill-calib.json --steps 25000
--plan-budget-ms 3000`.

---

## 5. План калибровки (найти eval-верный delay)

1. **Свип delay ФЛАГМАНОМ @25k** (не EPIBTX3 — прошлая лестница была на EPIBTX3), цель
   `finished ≈ 9968`. Начать выше C-3 (34%): pDelay {0.010, 0.013, 0.016, 0.020} × magnitude
   {20-60, 40-120}. Модель: 40–50% agents-in-delay. 1-2 прогона (fulfill дорогой, шум 1-3%).
2. **Кросс-проверка эквивалентности:** на найденном delay замерить и **fulfill-A-аналог**
   (agentCounter=5, delay тот же) — конкурент C≈A, значит на eval-верном delay наш разрыв
   A-vs-C должен схлопнуться до ~агентКаунтер-эффекта, а НЕ 2×. Если не схлопывается — delay
   не единственная ось (включать H-errands/H-taskdist).
3. **Побочно (дёшево): H-errands** — клон с `waypoints=[2,3,4,5]` при base-delay: падает ли
   finished? H-distributions — bernoulli/uniform-клоны.
4. Зафиксировать найденный конфиг как канонический `fulfill-C-eval` стенд (JSON + запись
   сюда + baselines).

---

## 6. На eval-верном стенде — качать delay-robustness (после калибровки)

Карта РОУТАБЕЛЬНА (широкие горизонт-аллеи + узкие верт-проходы, объезд есть, в отличие от orz)
→ congestion можно разгрузить. Рычаги:
- **DHM-тюнинг** (djl>6, anticipatory_lambda) — djl=6 уже даёт +10–33% (единственный живой рычаг).
- Congestion-aware guidance / traffic-flow по аллеям, flow-metering.
- **throttle на COMBINED** — `active_nearest_fraction` сейчас track-gated (`shared_env_bridge.cpp:292`,
  только S-track); попробовать на флагмане (не track-gated).
- Механизм: флагман motion_ratio 0.57, congestion_share 0.93 → 93% W = пробки. Где теряем
  0.40 vs конкурентских 0.77 тик/агент.

---

## 7. Вычёркнуто (не пробовать снова на fulfill-C)
- ~~**SYNC_STEP — мёртв**~~ **← ОПРОВЕРГНУТО eval-сабмитом #72 (2026-07-12).** SYNC_STEP даёт
  fulfill-C **+17.5% на eval** (9678→11368) — это ЖИВОЙ per-map рычаг (см. §0 UPDATE). Локальный
  вывод «STEP ≥ SYNC» держался только на мягком local-delay. **SYNC — ГЛАВНЫЙ кандидат fulfill-C**
  (per-map override, НЕ глобально — на iron/fulfill-A/B катастрофа).
- **DELAY_HANDLING=1** (−3..−33%, over-reservation), **ASYNC_STEP_RESYNC=1** (0 finished,
  сломан для EPIBTX3-STEP), **djl=0** (регресс, djl=6 лучше на +10-33%), **magnitude-narrow**
  delay-клоны (убивают сигнал). Полная таблица 18 гипотез — в investigation-доке.
- **plan_budget как рычаг** — нерелевантен (воркер не голодает).

## 8. Открытые вопросы
- Прямо верифицировать eval-JSON (delay/errands/task-dist) — вся delay-теория на инференсе.
- Почему fulfill-C не вернулся к SYNC-пику #28=13215 после прокачек #47+ (STEP вырос 6248→~10k,
  но SYNC-ветка 13k потеряна) — есть ли конфиг, держащий оба.
- Distance-based генератор тасков (code-gap; `nightly_agent_2026-07-12.md:70` — открытый TODO).
