# Замеры: planner mode × planner type × scenario family

Систематическое сравнение режимов планировщика (`LORR_PLANNER_MODE`) для
планеров EPIBTX-семейства на трёх семействах сценариев. **Этот файл — индекс**;
подробные таблицы вынесены в `results_*.md` (раздел разросся, см. ссылки ниже).

## Deadline-модель STEP/LEAD worker'а — STEP-freeze вылечен (2026-07-20, planning-54/step-deadline-model)

Budget-система worker'а удалена целиком; единственный стоп — cooperative
`planner_solve_deadline`, который executor arm'ит на boundary-harvest'е
(tick_entry + move_tl − 10 − 10 = 80ms; `LORR_STEP_COOP_YIELD` default ON, =0 → легаси).
Корень freeze был двойной: (1) budget `period·at−20 = 280ms` систематически не влезал в
реальное paced-окно ~270ms; (2) даже с armed-дедлайном flagship-worker (PEPIBTX_LNS)
не проверял его в MT-циклах (проверки были в 4 местах из ~30) → систематический miss →
stale→dead-tick spiral. Фикс: `planner_deadline_reached()` во ВСЕХ solve-циклах всех
планеров + launch STEP уехал с boundary-тика на следующий (boundary = только harvest ≤90ms;
predict-roll ~50ms больше не выталкивает boundary за move_tl) + arm/disarm-протокол без
escape-путей (miss оставляет armed; launch force-arm'ит и disarm'ит перед новым job'ом).

Валидация (флагман CONFIG, 10k, real delay, STEP-форс, ×N нейтральных сэмплов):
fulfill-B **36456/36379/36551** (freeze 0/3, был ~50%), bos **16711/16658** (0/2),
block p95 ≤83ms, used_async 99.9%, worker пашет полное окно (solve ≈245ms/период 280ms).
LEAD-воркараунды planning-54 (fulfill-B X2 / iron X2 / bos X1) сняты — флагман снова
единый STEP; fulfill-C остаётся LEAD X=3 (throughput-выбор, не freeze). Полная история:
[`../../loop_ideas/lead_step_flagship/campaign_results.md`](../../loop_ideas/lead_step_flagship/campaign_results.md),
baselines: [`baselines_modes_depth.md`](baselines_modes_depth.md) (секция «Deadline-модель»).

## World::predict рефакторинг — mode-sweep на исправленном предикторе (2026-07-17)

Валидация рефакторинга предиктора (todo/57: безусловная пауза отвергнутого mid-primitive
continuation, guard-реплика ON, stale-flush-реплика ON, `World::validate()`, delay-стратегии
из config). **Plain EPIBTX(3), НЕ флагман** — ranking режимов на идентичном билде/сценариях;
для submit-выводов нужен отдельный прогон флагмана (см. урок про TestConfigOverride ниже).
Конфиг: scheduler/executor/guidance = CONFIG (kDefaults), dense-группа (50 сценариев =
simple+tunnel+maze+room+rand), 10k тиков, real delay, p16×t1, `--build-jobs 64`, single-run,
PULL_JSON=0. Сырьё: `bench_results/world_predict_2026-07-17/{modes,lead,delay_model,observe_validate}/`.

Команды (4 серийных этапа):
```
./scripts/run_remote.sh --scenario dense --steps 10000 --parallel 16 --threads 1 --build-jobs 64 \
    --planners EPIBTX --env-sweep LORR_PLANNER_MODE=DEFAULT,TICK,SYNC_STEP,STEP
…   --env-sweep LORR_PLANNER_MODE=LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=1,3,5,7
…   --env-sweep LORR_PLANNER_MODE=STEP --env-sweep LORR_PREDICT_DELAY_MODEL=OPTIMISTIC,SMART
…   --env-sweep LORR_PLANNER_MODE=STEP --env-sweep LORR_WORLD_OBSERVE=1 --env-sweep LORR_WORLD_FULL_STATE=1
```

**finished_total по группам (Σ 50 сценариев):**

| config | simple | tunnel | maze | room | rand | **Σ** |
|---|---:|---:|---:|---:|---:|---:|
| DEFAULT | **1321** | 4718 | 7624 | 15894 | 19662 | 49219 |
| TICK | 1334 | 5302 | 10194 | **21302** | 45809 | 83941 |
| SYNC_STEP | 1289 | **5680** | 9355 | 21191 | 46134 | 83649 |
| STEP (PESSIMISTIC) | 933 | 4178 | 11735 | 20674 | 59301 | 96821 |
| LEAD_STEP X=1 | 1100 | 4637 | 10986 | 21107 | 47779 | 85609 |
| LEAD_STEP X=3 | 1088 | 4107 | 11979 | 20770 | 54736 | 92680 |
| **LEAD_STEP X=5** | 1033 | 4378 | **12339** | 20811 | **59615** | **98176** 🏆 |
| LEAD_STEP X=7 | 1030 | 3932 | 11853 | 20550 | 59487 | 96852 |
| STEP + SMART | 951 | 4734 | 12254 | 20508 | 59480 | 97927 |
| STEP + OPTIMISTIC | 936 | 4610 | 12511 | 20021 | 59525 | 97603 |
| STEP + observe+full_state | 941 | 4631 | 12055 | 20798 | 59016 | 97441 |

**Вердикты:**
1. **Исправленный предиктор перевернул STEP↔SYNC на plain EPIBTX**: STEP = SYNC**+15.7%**
   (96821 vs 83649), тогда как кампания 2026-06-22 на старом предикторе давала STEP −4.8%
   (57014 vs 59878; состав сценариев другой — сравнивать только ранжирование). SYNC/TICK/
   DEFAULT предиктор не используют = внутрипрогонные контроли.
2. **LEAD-кривая впервые здорова**: монотонный рост X=1→5, без нулей/коллапсов (старый
   X=7 = 0 на dense не воспроизводится; исходный репро fulfill-C-D2H — отдельная проверка),
   и **X=5 бьёт оба конца интерполяции** (+1.4% над STEP, +17.4% над SYNC) — «свежее
   состояние + почти полный бюджет» стало реальным рычагом после фиксов
   (freeze mid-period + пауза отвергнутых continuation + wait-box frozen-агентов).
   ⚠ X кламплен per-map (`ac`=3/5/10 у разных карт) — на ac≤5 картах X=5 ≡ STEP.
3. **Delay-стратегии**: SMART +1.1%, OPTIMISTIC +0.8% vs PESSIMISTIC — на грани шума
   (между-прогонный rand ~2.5%), нужен второй прогон до выводов; направление за SMART.
4. **Валидация чиста**: `metrics.world.validate_failures = 0` на 500k наблюдённых реальных
   тиков (observe-этап, 50×10k), ноль `[World::validate]`-WARN; observe+full_state
   не меняет результат (97441 ≈ 96821, шум) и не тормозит.

Следующие шаги: (а) прогон ФЛАГМАНА (PEPIBTX_LNS, без mode-override) до/после дефолтов
предиктора — guard/stale-flush меняют flagship-STEP предикт; (б) fulfill-C-D2H репро
LEAD X=7; (в) 2-й прогон delay-стратегий.

## LEAD_STEP (2026-07-17, ночная сессия)

> ⚠️ **BASELINE CONFOUND — ВСЕ ДЕЛЬТЫ НИЖЕ НЕВАЛИДНЫ ДЛЯ SUBMIT-ВЫВОДОВ.** Флагман применяет
> ПЕР-МАП тюнинг через TestConfigOverride-таблицу (`config.hpp:2677/3260`: малые карты SYNC_STEP,
> fulfill/orz/iron/bos = STEP + параметры; `env сильнее таблицы`). Форсируя `LORR_PLANNER_MODE`
> глобально через `--env-sweep`, я ЗАТИРАЛ этот тюнинг → мой «SYNC»-baseline ≠ флагман (deдградирован).
> Доказательство: pure-flagship rand /test = **79420**, forced-SYNC rand = **40405**, forced-LEAD = **57549**
> → LEAD-everywhere ПРОИГРЫВАЕТ флагману −28% (а не «+42%» против сломанного baseline). На fulfill
> флагман юзает STEP (хорошо), forced-SYNC=7521 (плохо) → «LEAD +95%» = мираж. **Корректная методика:
> сравнивать LEAD-everywhere vs pure-flagship (без mode-override), НЕ vs forced-SYNC.** Ниже — сырые
> цифры «как есть» (forced-mode), помечены как невалидная база; корректное ре-баseline — отдельно.

### КОРРЕКТНЫЙ ВЕРДИКТ (pure-flagship baseline): LEAD_STEP = NEGATIVE, dominated

Pure-flagship rand (без оверрайдов) = **79673**, `mode=STEP` (флагман юзает STEP на rand!). vs
forced-LEAD+DIV5 = 57549 = **−28%**. rand-A: flagship-STEP 19851 vs LEAD 13412 = **−32%**.

**Почему LEAD проигрывает ВЕЗДЕ (фундаментально):** флагман через TestConfigOverride уже выбирает
ОПТИМАЛЬНЫЙ endpoint пер-мап — **STEP** где forward-prediction помогает (rand, fulfill, orz, iron),
**SYNC** где вредит (simple, tunnel, maze, room). LEAD_STEP = интерполяция МЕЖДУ SYNC и STEP (0<X<ac),
т.е. по определению суб-оптимальна относительно лучшего из двух концов:
- на STEP-картах (rand/fulfill): LEAD между SYNC и STEP → хуже STEP-флагмана (rand −28%);
- на SYNC-картах (малые): LEAD (X≥1 → к STEP) → хуже SYNC-флагмана (dense forced-SYNC≈flagship: simple −16%, tunnel −11% — эти дельты валидны).

**Итог: LEAD_STEP НЕ добавляет ничего над per-map mode-selection флагмана. Не submit.**
Урок методики: **НЕ форсить `LORR_PLANNER_MODE` глобально** — затирает пер-мап тюнинг флагмана;
сравнивать LEAD-everywhere vs pure-flagship (без mode-override). Полезное независимо от вердикта:
#4 budget_ticks-cap (LEAD X=ac ≡ STEP байт-в-байт), gridlock-корень=плотность + DIV-механика,
clamp DEBUG_LOG, урок EPIBTX≠LNS по бюджету.

### [ниже — устаревшие цифры против forced-SYNC, НЕВАЛИДНЫ, оставлены для истории]

> **ИТОГ (обновлён — EPIBTX ввёл в заблуждение):** голый LEAD X=1 = −8.6% dense-EPIBTX. С `LORR_STEP_SYNC_RESOLVE_DIV=5`
> (fallback в SYNC при divergence>5%) чинится gridlock. **На флагманском PEPIBTX_LNS картина СМЕШАННАЯ, не чистый негатив:**
> dense-LNS LEAD+DIV5 = **+16.9%** (rand **+36.7%**, maze/room нейтр., simple/tunnel −11%), fulfill-B +7.6%, НО
> **fulfill-A = −62%** (budget-starvation jam: op_accepted 1070 vs 7857, dead 0.69; posMiss 0.08% → DIV не ловит).
> Тестируется **REJ-gate** (`LORR_STEP_SYNC_RESOLVE_REJ`, fallback по infeasibility) — спасёт ли fulfill-A, не убив
> rand-gain. EPIBTX-«+32..96% fulfill» — артефакт (non-anytime, budget-insensitive), на LNS не переносится. Детали ниже.

Кампания «починить LEAD_STEP + лучшие параметры». EPIBTX, real delay. Итоги:

**1. Map-split подтверждён (кто любит lead):**
- fulfill-C-D2H (delay, ac=10, 3000т): монотонно ХУЖЕ с lead — X=0(SYNC)=**6004** > X1=5322 > X5=4520 > X10(STEP)=3280. **X=7=0 (gridlock-аномалия)**.
- fulfill-A (ac=5): наоборот, STEP≫SYNC (X0=7733 → X4=22450), см. секцию 2026-07-16.

**2. Dense SYNC vs LEAD X=1 (10k, p16×t1) — РЕШАЮЩИЙ:**
| группа | SYNC | LEAD X=1 | Δ% |
|---|--:|--:|--:|
| simple | 1325 | 1116 | −15.8% |
| tunnel | 5234 | 4631 | −11.5% |
| maze | 11086 | 10363 | −6.5% |
| room | 20951 | 14967 | **−28.6%** |
| rand | 46543 | 46716 | +0.4% |
| **ALL** | **85139** | **77793** | **−8.6%** |

**Вердикт: LEAD_STEP NEGATIVE.** Даже крохотный lead=1 кратно вредит малым/средним картам; выигрыш только на fulfill-A (одна карта, к тому же на убитом v2-GG). **Лучший параметр = X=0 (SYNC) = текущий флагман.**

**3. Gridlock = ПЛОТНОСТЬ агентов** (не X=7-специфично). room (одна карта, LEAD X=1): 100 аг→1483✓, 200→1623✓, но 600→794 (posMiss **49.7%**, dead 0.79), **700→0** (dead **0.998**), 800→1534. На плотном трафике forward-предсказание даёт pos-miss до 50% → план под неверные позиции → массовый reject → traffic-jam спираль. Флагман юзает SYNC (без предсказания) именно поэтому. Финализатор (#2) НЕ лечит (данные: X=7 ON=0) — он про overlap, а корень — inaccuracy+jam.

**4. Фикс «SYNC-safe LEAD» (`LORR_STEP_SYNC_RESOLVE_DIV=N`)** — при divergence>N% агентов синхронный пересчёт от реального state (=SYNC). Dense LEAD X=1 + DIV:
| DIV | simple | tunnel | maze | room | rand | ALL | vs SYNC |
|---|--:|--:|--:|--:|--:|--:|--:|
| off | −15.8% | −11.5% | −6.5% | −28.6% | +0.4% | 77793 | −8.6% |
| **5** | −13.7% | −10.2% | **+8.1%** | −4.4% | +1.3% | **84983** | **−0.2%** |
| 10 | −16.1% | −10.2% | −20.6% | −8.0% | +1.3% | 81030 | −4.8% |

**DIV=5 восстанавливает dense до ≈SYNC (−0.2%, шум) И ЧИНИТ gridlock** (room-700 0→норм; только tunnel-28=0 = deadlock у всех). DIV=10 менее агрессивен → хуже.

**5. fulfill: DIV=5 держит upside (EPIBTX, 10k, p2×t16):**
| fulfill | GG | SYNC | LEAD X=1+DIV5 | Δ |
|---|---|--:|--:|--:|
| A | v2 | 7733 | 12961 | +68% |
| A | **file** | 7521 | **14717** | **+95.7%** |
| B | file | 26719 | **35293** | **+32.1%** |

На fulfill divergence 0.2–0.6% < 5% → DIV НЕ триггерит → LEAD-план применяется → gain. **file-GG применился** (сдвинул LEAD 12961→14717, но НЕ SYNC — EPIBTX-SYNC на fulfill-A искренне ~7500).

**EPIBTX казался net-positive** («SYNC-safe LEAD» = LEAD X=1 + DIV5 = dense −0.2% + fulfill +32..96%), НО...

**6. PEPIBTX_LNS (флагман, file-GG, 10k) — СМЕШАННО, НЕ чистый негатив:**

LEAD X=1 + DIV=5 vs SYNC:
| карта | SYNC | LEAD+DIV5 | Δ |
|---|--:|--:|--:|
| **rand** (dense-подгруппа, p16×t1) | 38915 | **53215** | **+36.7%** |
| dense simple | 1553 | 1387 | −10.7% |
| dense tunnel | 7132 | 6215 | −12.9% |
| dense maze | 12415 | 12438 | +0.2% |
| dense room | 17994 | 17938 | −0.3% |
| **dense ALL** | 78009 | **91193** | **+16.9%** |
| fulfill-A (p2×t16) | 7413 | **2816** | **−62.0%** ⚠ |
| fulfill-B (p2×t16) | 32917 | 35424 | +7.6% |

**dense-LNS +16.9% (rand +36.7%!)** — на LNS LEAD помогает rand/warehouse-B, но **fulfill-A = −62%** (budget-starvation jam: op_accepted 1070 vs 7857, dead 0.69; posMiss 0.08% → DIV не ловит). simple/tunnel −11% (genuine degradation, не jam). EPIBTX-«+32..96% fulfill» — артефакт non-anytime, на LNS не перенёсся, зато rand-выигрыш на LNS реальный.

**Вердикт (обновлён): MIXED, требует REJ-fallback.** fulfill-A jam ловится не позиционным DIV, а REJ-gate (`LORR_STEP_SYNC_RESOLVE_REJ`, по infeasibility плана). Гипотеза: LEAD X=1 + DIV5 + REJ спасёт fulfill-A (→ ≈SYNC), сохранив rand +37%/dense +17%. [REJ-тест идёт] Полезное независимо: #4 budget_ticks-cap; gridlock=плотность + DIV-фикс; урок EPIBTX≠LNS.

## LEAD_STEP свип SYNC↔STEP на fulfill-A + root-cause «почему SYNC плох» (2026-07-16)

Свип режимов планера на fulfill-A (EPIBTX d3): SYNC_STEP, STEP, LEAD_STEP X=0..10.
Config: scheduler TOPK_HUNGARIAN_GREEDY (BACKGROUND), executor PRIORITY_TPG, guidance ENABLE
(program v2-GG, вырожден на fulfill-A → абсолюты занижены, относит. сравнение валидно),
p2×t16, 10k, real delay, collision-finalizer OFF. Таблица + сырьё —
[`baselines_modes_depth.md`](baselines_modes_depth.md) (секция 2026-07-16) +
`bench_results/2026-07-16_fulfillA_mode_sweep/`.
```
run_remote --scenarios fulfill-A --planners EPIBTX --parallel 2 --threads 16 \
  --env-sweep LORR_PLANNER_MODE=LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=0,1,2,3,4,5,6,7,8,9,10
run_remote --scenarios fulfill-A --planners EPIBTX --parallel 2 --threads 16 \
  --env-sweep LORR_PLANNER_MODE=SYNC_STEP,STEP
```
**Итог (finished):** SYNC 7733 → LEAD 1..4: 14269/14276/15681/22450 → STEP ~22.4k.
⚠ **КЛАМП:** на fulfill-A `action_cost=5`, а `step_lead_ticks` режет lead в [0,action_cost], поэтому
**LEAD X=5..10 — ОДИН И ТОТ ЖЕ прогон (=STEP)**; «плато X=4..10» = артефакт (шум на STEP), а не
насыщение. Реальных точек 6 (X=0..5), кривая = гладкая SYNC→STEP; «колено X≈4» = lead дорос до
action_cost. **Колено привязано к action_cost** (fulfill-C с ac=10 → колено X≈10). **X=7 gridlock
(todo/57) на fulfill-A не существует** — X=7≡STEP (кламп); тот баг fulfill-C-D2H-специфичен.
**Почему X=1,2,3 плохи (не время):** solve 38–79ms ≪ бюджет (EPIBTX не anytime); `pos miss %` РАСТЁТ
с lead (точность НЕ драйвер). Механизм — **качество predicted-committed state, доказано E2**: STEP+
`zero_predict` (план из РЕАЛЬНОГО state) = −33%. Больше lead = больше forward-роллинга = агенты
раскатаны/де-congested → EPIBTX больше непротиворечивых ходов (`op_accepted` 17k→31k, idle 3.1%→1%).
Low-lead = ожидаемый SYNC-конец (не баг), «чинится» только бóльшим lead. Бюджет-гипотеза рефутирована
E1 (FULL_BUDGET −34%, move_all_wait tax). [[project_step_vs_sync_verdict]].

## TrafficFlow congestion-presence: fulfill-A +37% / C-D2H −36% (2026-07-13)

Root-fix оживил congestion-presence канал (был мёртвый no-op: presence-режим делает
`traffic_.clear()` → congestion-штраф читал пустой traffic). Правки default-off:
`epibtx_score.cpp` congestion-блок при `tflow_presence` читает `snap.presence_at(end)` (реальная
плотность агентов, ВНЕ stale-guard) + `epibtx_tflow_service.cpp` копирует presence в снимок когда
`tflow_presence && congestion_penalty_lambda>0` + accessor `presence_at`. Тест: `PRESENCE=1
FOLLOW=1 REWARD=0 PENALTY=0 CONGESTION_PENALTY_LAMBDA=λ` (изолирован density-канал; follow off —
он ВРЕДИТ, iter1 reward2/5 = −9..15%). Стенд: no-delay, p2×t16, EPIBTX(3) SYNC_STEP, v2-GG, 10k, DHM-off.

| congestion λ (threads) | fulfill-A (baseline 8763) | fulfill-C-D2H (baseline 42185) |
|---|---|---|
| 2 (threads=4) | **12019 (+37.1%)** | 33034 (−21.7%) |
| 2 (threads=1) | 10747 (+22.7%) | 35188 (−16.6%) |
| 4 (threads=1) | 11887 (+35.7%) | 27173 (−35.6%) |
| 1 (threads=1) | 7878 (−10.1%) | 41099 (−2.6%) |

**Вывод: congestion-presence — рычаг ДЛЯ fulfill-A (uniform задачи → реальные динамические заторы,
density-обход +37%, воспроизведён 2 прогона), но ВРЕДИТ на distance-based C-D2H (GG-flow уже
оптимален, монотонно −36%).** Знак = task-distribution. fulfill-A любит threads=4 (budget 5000
есть CPU на presence), C-D2H тесный budget=3000. **follow-ветка (reward/penalty) вредит всегда**
(гейтится stale-guard + конфликт с GG). ⚠ no-delay EPIBTX3 = прокси; НЕ сабмит — валидировать
REAL delay + flagship PEPIBTX_LNS STEP. Разбор: `loop_ideas/tflow_fulfill/iter{1,2,3}_*.md`.

## Trailing-turn пул (allow_trailing_turns): EPIBTX dense A/B (2026-07-14) — [negative]

**Гипотеза/правка.** Разрешить в пуле операций «спекулятивные» повороты в конце
(снять правило 1 в `verify_operation`, флаг `LORR_EPIBTX_ALLOW_TRAILING_TURNS`,
default-off). Пул растёт 17→31 op: добавляются CWW/RRW/FRR/FCW/… (довернуться под
следующий тик, не сходя с клетки). WC-фильтр сохранён → поворот ПОСЛЕ wait (FWC/FWR)
по-прежнему запрещён. `get_operation_next` получил fallback по состоянию (RRW≡CCW
делят состояние → dedup держит одну → иначе shift-closure assert 25). Верифицировано
Python-моделью до прогона.

**Конфиг.** Чистый `EPIBTX(3)` STEP, 50 dense-карт, 10000 тиков, `--parallel 16
--threads 1`, A/B через `--env-sweep` (`=0` пул 17, `=1` пул 31).

```
./scripts/run_remote.sh --scenarios dense --parallel 16 --threads 1 \
    --planners EPIBTX --env-sweep LORR_EPIBTX_ALLOW_TRAILING_TURNS=0,1
```

### finished по группам (было `=0` пул17 → стало `=1` пул31)
| группа | было | стало | Δ | Δ% |
|---|---:|---:|---:|---:|
| simple | 1303 | 896 | −407 | **−31.2%** |
| tunnel | 5659 | 697 | −4962 | **−87.7%** |
| maze | 11282 | 3148 | −8134 | **−72.1%** |
| room | 21162 | 18472 | −2690 | **−12.7%** |
| rand | 59542 | 33700 | −25842 | **−43.4%** |
| **TOTAL** | **98948** | **56913** | **−42035** | **−42.5%** |

### per-scenario (finished было→стало, Δ%, `planner.rotate_share` 0→1)
| scenario | было | стало | Δ% | rot 0→1 |
|---|---:|---:|---:|---|
| simple-1 | 101 | 99 | −2.0% | 0.39→0.43 |
| simple-2 | 178 | 174 | −2.2% | 0.41→0.44 |
| simple-3 | 213 | 209 | −1.9% | 0.42→0.45 |
| simple-4 | 229 | 240 | +4.8% | 0.43→0.46 |
| simple-5 | 213 | 155 | −27.2% | 0.40→0.61 |
| simple-6 | 200 | 4 | −98.0% | 0.38→0.90 |
| simple-7 | 149 | 12 | −91.9% | 0.31→0.89 |
| simple-8 | 20 | 3 | −85.0% | 0.19→0.91 |
| tunnel-2 | 252 | 250 | −0.8% | 0.30→0.30 |
| tunnel-4 | 438 | 403 | −8.0% | 0.32→0.39 |
| tunnel-8 | 606 | 11 | −98.2% | 0.34→0.97 |
| tunnel-10 | 605 | 10 | −98.3% | 0.34→0.97 |
| tunnel-12 | 619 | 2 | −99.7% | 0.33→0.98 |
| tunnel-14 | 583 | 1 | −99.8% | 0.33→0.98 |
| tunnel-16 | 627 | 7 | −98.9% | 0.33→0.97 |
| tunnel-18 | 573 | 2 | −99.7% | 0.33→0.98 |
| tunnel-20 | 538 | 2 | −99.6% | 0.32→0.98 |
| tunnel-22 | 414 | 3 | −99.3% | 0.30→0.98 |
| tunnel-24 | 308 | 3 | −99.0% | 0.25→0.98 |
| tunnel-26 | 96 | 3 | −96.9% | 0.19→0.98 |
| tunnel-28 | 0 | 0 | — | 0.00→0.98 |
| maze-1 | 20 | 20 | +0.0% | 0.18→0.18 |
| maze-40 | 1029 | 902 | −12.3% | 0.27→0.43 |
| maze-50 | 1323 | 107 | −91.9% | 0.29→0.93 |
| maze-80 | 1707 | 357 | −79.1% | 0.29→0.77 |
| maze-120 | 1075 | 249 | −76.8% | 0.27→0.86 |
| maze-160 | 805 | 171 | −78.8% | 0.34→0.95 |
| maze-200 | 1425 | 213 | −85.1% | 0.37→0.95 |
| maze-300 | 943 | 111 | −88.2% | 0.34→0.97 |
| maze-400 | 725 | 102 | −85.9% | 0.32→0.98 |
| maze-500 | 656 | 94 | −85.7% | 0.32→0.97 |
| maze-600 | 465 | 57 | −87.7% | 0.24→0.98 |
| maze-A | 463 | 117 | −74.7% | 0.23→0.76 |
| maze-B | 646 | 648 | +0.3% | 0.21→0.24 |
| room-1 | 10 | 10 | +0.0% | 0.09→0.09 |
| room-100 | 1471 | 1382 | −6.1% | 0.14→0.19 |
| room-150 | 1477 | 1178 | −20.2% | 0.19→0.38 |
| room-250 | 1631 | 880 | −46.0% | 0.23→0.56 |
| room-300 | 1922 | 1852 | −3.6% | 0.23→0.39 |
| room-400 | 1994 | 1850 | −7.2% | 0.24→0.43 |
| room-500 | 2186 | 2172 | −0.6% | 0.24→0.42 |
| room-600 | 2499 | 2346 | −6.1% | 0.25→0.43 |
| room-700 | 2584 | 2368 | −8.4% | 0.25→0.46 |
| room-800 | 2844 | 1988 | −30.1% | 0.26→0.52 |
| room-A | 1696 | 1579 | −6.9% | 0.21→0.34 |
| room-B | 848 | 867 | +2.2% | 0.17→0.21 |
| rand-A | 14663 | 10260 | −30.0% | 0.32→0.54 |
| rand-B | 6680 | 6536 | −2.2% | 0.32→0.40 |
| rand-C | 25099 | 4758 | −81.0% | 0.33→0.75 |
| rand-D | 13100 | 12146 | −7.3% | 0.33→0.45 |

**Вывод (регресс, вне шума).** Trailing-turn пул — сильный негатив: TOTAL −42.5%,
tunnel почти полностью встаёт (−87.7%, tunnel-8..26 → околонуль). Механизм по данным:
`planner.rotate_share` взрывается (tunnel 0.33→**0.98**, maze-50 0.29→0.93, rand-C
0.33→0.75) при падающем wait — спекулятивные повороты в конце op позволяют агенту
«доворачиваться» на месте, меняя facing каждый тик; при равной endpoint-HM это
выигрывает ничьи у forward (пул вырос → tie-break scaling `dist·|ops|` сдвинут), и
агенты входят в circular re-orientation вместо движения → gridlock. Регресс тем
сильнее, чем плотнее/уже карта (tunnel/maze). Правило 1 в `verify_operation`
(«не нужно поворотов на конце операции») подтверждено как корректное — trailing
turns вредны. Флаг оставлен research-knob (default-off, baseline не тронут).
Направление «спекулятивная предориентация через пул операций» вычёркиваем.

**Ретест на обновлённом main (@6c57f02, +traffic_flow congestion, 2026-07-14):**
TOTAL −40.95% (simple −41.8%, tunnel −87.4%, maze −77.2%, room −12.2%, rand −39.3%)
— та же картина, вывод устойчив. Baseline `=0` 99773 ≈ 98948 (первый прогон,
+0.8% within between-run шума) → merge с traffic_flow эталон не сдвинул (congestion
default-off на dense). Разброс регресса vs первого прогона (−41.0% vs −42.5%) — шум.

### Фиксы rotate-lock (2026-07-14)
Диагноз rotate-lock: среди НЕПОДВИЖНЫХ op (`WWW`/`Rww`/`Cww`, равный HM) `−desired`
tie-break предпочитает поворотные (индекс выше) → агент крутится вместо ожидания с
сохранённым facing. Три пробы фикса (чистый EPIBTX, dense, TOTAL finished):

| комбо | TOTAL | vs baseline |
|---|---:|---:|
| baseline (пул 17) | 98611 | — |
| rotate-lock (пул 31, allow=1) | 59310 | −39.9% |
| **#1 allow=1 + `leading_rotate_penalty=1`** | **72270** | **−26.7%** |
| #2 allow=1 + `drop_desired_tiebreak=1` | 60812 | −38.3% |
| контроль: baseline + `leading_rotate_penalty=1` | 90746 | −8.0% |

По группам (baseline→rotlock→#1→#2): rand 59362→37146→**48934**→37271; maze
11306→2748→**2258**→3529; tunnel 5630→569→736→983; room 21011→18123→19555→18118.

- **#1 (leading_rotate_penalty)** — частично чинит (−39.9%→−26.7%), драйвер rand
  (+32% от rotlock). НО штраф **глобальный** → бьёт продуктивные повороты: maze
  становится ХУЖЕ (2748→2258), и сам штраф роняет baseline на −8%. Не полный фикс.
- **#2 (−desired)** — почти не чинит (−38.3%): drop сам вреден (baseline −43%),
  замена одного сломанного tie-break другим.
- Вывод мотивирует **#3 preorient-to-goal** (точечный штраф ТОЛЬКО стоячему повороту
  НЕ к цели, не трогает продуктивные) — результат ниже.

### #3 preorient-to-goal (флаг `preorient_penalty`, 2026-07-14)
Штраф стоячей поворотной op (endpoint==старт, first R/C), если forward после
поворота не приближает по HM. Разворот К цели → 0 штрафа; верчение от цели давится.

| комбо | TOTAL | vs baseline |
|---|---:|---:|
| baseline | 97827 | — |
| baseline + `preorient_penalty=1` | 98457 | **+0.6%** |
| rotate-lock (allow=1) | 62238 | −36.4% |
| **#3 allow=1 + `preorient_penalty=1`** | **70612** | **−27.8%** |

По группам (#3 vs rotate-lock): rand **+26.4%**, simple +8.8%, tunnel +2.3%, maze
−7.5%, room −11.3%.

**Вывод.** #3 работает как задумано — **точечный**: baseline `+0.6%` (vs глобальный
#1 `−8%`), меньше вредит maze (−7.5% vs #1 −17.8%). НО не решает проблему (−27.8% ≈
#1 −26.7%): драйвер починки везде — rand (+26–32%), а узкие карты (maze/room/tunnel)
в минусе при любом подходе. **Итог серии: trailing-turns фундаментально не окупаются
на dense; предориентация помогает только на открытом rand.** Если развивать —
единственное живое направление: trailing-turns + preorient под `*_RANDOM_ONLY`-гейтом
(rand +26%, узкие не тронуты). Иначе направление закрываем. Все флаги default-off.

## `−desired` tie-break ablation: EPIBTX dense A/B (2026-07-14) — [negative]

**Гипотеза/правка.** Убрать арбитражный `− desired` из финальной формулы smart_dist
(`dist·|ops| − desired → dist·|ops|`) под флагом `LORR_EPIBTX_DROP_DESIRED_TIEBREAK`
(default-off → baseline байт-в-байт; правки в `config.hpp/.cpp` + `epibtx_score.cpp`).
Повод: комментарий к `gait_tiebreak` ([config.hpp](../../src/utils/config.hpp)) утверждает, что
`−desired` берёт «rotate-first / leading-wait op → 360°-спины».

**Конфиг.** Чистый `EPIBTX(3)` STEP + `TOPK_HUNGARIAN_GREEDY` + guidance ENABLE (CONFIG) +
executor CONFIG, 50 dense-карт, 10000 тиков, `--parallel 16 --threads 1`, табличный plan-budget.
A/B одним прогоном через `--env-sweep` (ячейка `=0` = было, `=1` = стало). Сырьё:
`logs/benchmark_results.csv`.

```
./scripts/run_remote.sh --scenarios dense --parallel 16 --threads 1 \
    --planners EPIBTX --env-sweep LORR_EPIBTX_DROP_DESIRED_TIEBREAK=0,1
```

### finished по группам (было `=0` → стало `=1`)
| группа | было | стало | Δ | Δ% |
|---|---:|---:|---:|---:|
| simple | 1301 | 927 | −374 | **−28.8%** |
| tunnel | 5663 | 844 | −4819 | **−85.1%** |
| maze | 10752 | 362 | −10390 | **−96.6%** |
| room | 21076 | 7531 | −13545 | **−64.3%** |
| rand | 59401 | 46516 | −12885 | **−21.7%** |
| **TOTAL** | **98193** | **56180** | **−42013** | **−42.8%** |

### per-scenario (finished было→стало, Δ%, `planner.wait_share` 0→1)
| scenario | было | стало | Δ% | wait 0→1 |
|---|---:|---:|---:|---|
| simple-1 | 101 | 52 | −48.5% | 0.09→0.53 |
| simple-2 | 178 | 123 | −30.9% | 0.11→0.43 |
| simple-3 | 213 | 179 | −16.0% | 0.14→0.37 |
| simple-4 | 229 | 174 | −24.0% | 0.17→0.45 |
| simple-5 | 213 | 180 | −15.5% | 0.23→0.47 |
| simple-6 | 195 | 133 | −31.8% | 0.31→0.58 |
| simple-7 | 149 | 65 | −56.4% | 0.44→0.73 |
| simple-8 | 23 | 21 | −8.7% | 0.74→0.87 |
| tunnel-2 | 252 | 54 | −78.6% | 0.07→0.79 |
| tunnel-4 | 442 | 85 | −80.8% | 0.10→0.83 |
| tunnel-8 | 606 | 126 | −79.2% | 0.16→0.85 |
| tunnel-10 | 605 | 115 | −81.0% | 0.21→0.88 |
| tunnel-12 | 619 | 83 | −86.6% | 0.24→0.90 |
| tunnel-14 | 583 | 69 | −88.2% | 0.28→0.93 |
| tunnel-16 | 627 | 77 | −87.7% | 0.30→0.93 |
| tunnel-18 | 573 | 71 | −87.6% | 0.33→0.93 |
| tunnel-20 | 538 | 74 | −86.2% | 0.37→0.93 |
| tunnel-22 | 414 | 44 | −89.4% | 0.43→0.94 |
| tunnel-24 | 308 | 34 | −89.0% | 0.54→0.96 |
| tunnel-26 | 96 | 12 | −87.5% | 0.70→0.98 |
| tunnel-28 | 0 | 0 | — | 1.00→1.00 |
| maze-1 | 20 | 0 | −100.0% | 0.01→0.99 |
| maze-40 | 1029 | 3 | −99.7% | 0.08→0.99 |
| maze-50 | 1325 | 5 | −99.6% | 0.06→0.99 |
| maze-80 | 938 | 12 | −98.7% | 0.19→0.99 |
| maze-120 | 1659 | 15 | −99.1% | 0.18→0.99 |
| maze-160 | 703 | 13 | −98.2% | 0.43→0.99 |
| maze-200 | 1077 | 25 | −97.7% | 0.25→0.99 |
| maze-300 | 1036 | 32 | −96.9% | 0.36→0.99 |
| maze-400 | 747 | 53 | −92.9% | 0.44→0.99 |
| maze-500 | 617 | 84 | −86.4% | 0.49→0.98 |
| maze-600 | 492 | 115 | −76.6% | 0.58→0.95 |
| maze-A | 463 | 5 | −98.9% | 0.06→0.98 |
| maze-B | 646 | 0 | −100.0% | 0.05→0.99 |
| room-1 | 10 | 4 | −60.0% | 0.16→0.77 |
| room-100 | 1525 | 421 | −72.4% | 0.29→0.82 |
| room-150 | 1476 | 486 | −67.1% | 0.36→0.84 |
| room-250 | 1601 | 664 | −58.5% | 0.40→0.85 |
| room-300 | 1902 | 630 | −66.9% | 0.40→0.85 |
| room-400 | 2059 | 703 | −65.9% | 0.41→0.85 |
| room-500 | 2130 | 775 | −63.6% | 0.43→0.86 |
| room-600 | 2492 | 824 | −66.9% | 0.43→0.86 |
| room-700 | 2503 | 878 | −64.9% | 0.44→0.84 |
| room-800 | 2836 | 1063 | −62.5% | 0.44→0.84 |
| room-A | 1696 | 560 | −67.0% | 0.37→0.85 |
| room-B | 846 | 523 | −38.2% | 0.31→0.60 |
| rand-A | 14709 | 11421 | −22.4% | 0.16→0.38 |
| rand-B | 6635 | 5350 | −19.4% | 0.20→0.39 |
| rand-C | 24908 | 19176 | −23.0% | 0.15→0.38 |
| rand-D | 13149 | 10569 | −19.6% | 0.17→0.37 |

**Вывод (регресс, вне любого шума).** `− desired` — **несущий** тай-брейк, убирать нельзя:
TOTAL −42.8%, узкие карты почти встают (maze −96.6%, `maze-1`/`maze-B` → 0 finished; tunnel −85%).
Механизм подтверждён: `planner.wait_share` монотонно ползёт к ~0.99 (maze 0.06→0.99) — при равной
endpoint-HM без тай-брейка планер выбирает op **с наименьшим индексом = принудительный WWW**
(вставлен в `pool.begin()`, [operations.cpp](../../src/planner/epibt/operations.cpp)), т.е. `WAIT` →
массовое стояние. Пул отсортирован по возрастанию `get_operation_weight` (FORWARD +, WAIT/ROTATE −),
поэтому `− desired` при ничьей тянул к **forward-heavy** op (больший индекс), а не к спинам.
**Комментарий `gait_tiebreak` про «`−desired` → rotate-first/leading-wait → спины» данными опровергнут:**
`−desired` — движущий элемент; его удаление и даёт стояние. Флаг оставлен как research-knob
(default-off, baseline не тронут). Направление «убрать индексный тай-брейк» из поиска вычёркиваем.

## fulfill-C-D2H (no-delay) поведение planner×mode×GG + plannerOps-виз (2026-07-13)

Наблюдательные smoke-debug прогоны (`--delay disable`, `LORR_SMOKE_DEBUG=1`) на
distance-based fulfill-C-D2H @10k — посмотреть КАК ведёт себя планер без delay-шума и
проверить новую визуализацию плана планера. **Не сабмит-бенч** (delay выключен → throughput
завышен; реальный delay искажает — см. правило `no-delay`). GG = дефолт ENABLE (файловый
warehouse) кроме одной no-GG точки. Сырьё out.json — `bench_results/viz_runs/`.

Команда (пример флагмана):
```
LORR_SMOKE_DEBUG=1 ./scripts/run_remote.sh --scenario fulfill-C-D2H \
  --planners "PEPIBTX_LNS(3)" --env-sweep LORR_PLANNER_MODE=STEP \
  --env-sweep LORR_SMOKE_DEBUG=1 --env-sweep LORR_EPIBTX_PLAN_DUMP=1 \
  --env-sweep LORR_EPIBTX_PLAN_DUMP_EVERY=0 --delay disable \
  --steps 10000 --plan-budget-ms 3000 --parallel 1 --threads 30 --build-jobs 32
```

### finished (без delay)
| планер + mode | GG | finished |
|---|---|---|
| **PEPIBTX_LNS(3) STEP** (флагман) | ENABLE | **47995** |
| EPIBTX(3) SYNC_STEP | ENABLE (файловый) | 40662 |
| EPIBTX(3) STEP | ENABLE | 35401 |
| EPIBTX(3) SYNC_STEP | **PROGRAM v2 (ok=2/против=100), p1×t30** | **42509 / 42223** (2 прогона, разброс 0.67%) |
| EPIBTX(3) SYNC_STEP | PROGRAM v2 (ok=2), p2×t16 | 40394 |
| EPIBTX(3) SYNC_STEP | PROGRAM v2+ok=1, p2×t16 | 39584 |
| EPIBTX(3) SYNC_STEP | PROGRAM v2+ok=3, p2×t16 | 37970 |
| EPIBTX(3) SYNC_STEP | PROGRAM v2+ok=4, p2×t16 | 36950 |
| EPIBTX(3) SYNC_STEP | PROGRAM v1 (ok=10, V-along=100/1000) | 25423 |
| EPIBTX(3) SYNC_STEP | DISABLE | 22316 |

- **GG критичен:** без графового гайданса EPIBTX SYNC_STEP 40662→22316 (**−45%**) — GG задаёт
  потоковую разметку складских коридоров.
- **Кастомный PROGRAM-GG (эксперимент юзера), новые ручки `LORR_GG_WH_OUTSIDE_OK`/`_V_TUNNEL_ALONG`/
  `_H_TUNNEL_ALONG` (2026-07-13, default-off, флагман байт-в-байт):**
  - **v1** (внутри `ok=10`, V-туннели along=100/против=1000, H против=20, cross=10, снаружи 1/5) =
    **25423 (−37.5% vs файловый)** — провал. ПРИЧИНА: `V_TUNNEL_ALONG=100` (10× базы) пере-штрафует
    проезд ПО вертикальным аислам, которые агентам необходимы → избегают → заторы.
  - **v2** (внутри `ok=2`/против=100 равномерно, снаружи 1/5), **p1×t30** = **42509 / 42223**
    (2 прогона, разброс 286 = 0.67%) = **+4.5% vs файловый 40662, ПОДТВЕРЖДЁН вне шума**. Убрав
    V-along пере-штраф и сделав дешёвую базу (2) + умеренный против (100), простая схема ОБОШЛА
    hand-tuned файловый GG. ⚠ no-delay — для сабмит-вывода нужна валидация на РЕАЛЬНОМ delay; но
    направление «cheap base + moderate contraflow» перспективно.
  Сырьё: `bench_results/viz_runs/fulfillC-D2H_customGG{,v2}_nodelay.json`.
  - **OK-свип внутри склада (2026-07-13, ось `LORR_GG_WH_OK`, поверх v2, ⚠ `p2×t16`):**
    `ok=1` = **39584**, `ok=2` = **40394**, `ok=3` = **37970**, `ok=4` = **36950**. Оптимум оси —
    `ok=2` (снижение до 1 не помогает; рост 2→3→4 к дефолту 10 монотонно душит проезд ПО аислам,
    тот же механизм, что `V_TUNNEL_ALONG` выше базы).
  - **⚠ THREADING-конфаунд (важно):** весь ok-свип шёл на `parallel=2×threads=16`, а рекорд v2 —
    на `parallel=1×threads=30`. ТОТ ЖЕ `ok=2` конфиг: **40394 на p2×t16 vs 42509/42223 на p1×t30**
    — systematic **~2000 (5%) от THREADING, НЕ от ok и НЕ шум**. Механизм: при `plan-budget-ms=3000`
    (wall-clock) одна симуляция на 30 потоках получает больше эффективного CPU → больше solve-итераций
    планера за бюджет → лучше план → выше throughput. **Вывод: ok-свип (p2×t16) нельзя прямо сравнивать
    с рекордом (p1×t30); для тюнинга GG на fulfill-C держать ОДИН threading.** Сырьё:
    `bench_results/viz_runs/out_fulfill-C-D2H_gg_{ok3_37970,v2_repro_p1t30_42223}.json`.
- **Флагман PEPIBTX_LNS STEP лучший (47995)** — LNS оптимизирует joint-план.
- **EPIBTX: SYNC_STEP (40662) > STEP (35401)** на fulfill-C — STEP планирует на ПРЕДСКАЗАННОМ
  boundary-состоянии и расходится (согласуется с историческим «SYNC>STEP на fulfill-C»).

### Поведение простоя (кто стоит — баг или congestion?)
Анализ actualPaths + actualSchedule (простой = действие `W` при активной задаче; NB: при
`action_cost=10` клетка меняется раз в 10 тиков — меряем по ДЕЙСТВИЮ, не смене клетки):

| конфиг | ср. доля W при задаче | W-стриков ≥300т | ≥500т | застряли ≥800т |
|---|---|---|---|---|
| PEPIBTX_LNS(3) STEP | 18.2% | **2** | 0 | 0 |
| EPIBTX(3) SYNC_STEP | 16.4% | **65** | 1 | 0 |

- **Вечно-стоящих НЕТ** (0 агентов ≥800т) — оба конфига здоровы (в отличие от one-way-GG,
  где 3659 агентов заморожены навсегда — `scheduler/results.md`, `readme/todo/53`).
- **Парадокс:** PEPIBTX_LNS ждёт БОЛЬШЕ в среднем (18.2% vs 16.4%), но throughput выше —
  LNS делает больше РАВНОМЕРНЫХ sacrificial-ожиданий (одни уступают → другие текут), почти
  без длинных застоев (2 стрика ≥300т). EPIBTX SYNC_STEP ждёт меньше в среднем, но
  КОНЦЕНТРИРОВАННО (65 агентов ≥300т) — локальные затыки разруливаются хуже.
- **«Стоит, но должен двигаться» — НЕ баг:** худший затык (агент 2506, EPIBTX SYNC_STEP,
  520т в клетке (37,322)) по `plannerOps` = сам планер выдавал `wwF` (ждать) весь застой и
  сменил на `FFw` (ехать), когда congestion рассосалась (тик 3226). Intent==факт → легитимное
  congestion-ожидание, не заморозка. `plannerOps` позволяет отличить «планер решил ждать»
  (`wwF`) от «планер хотел ехать, а исполнитель заблокировал» (последнее = потенциальный баг).

### Инструмент plannerOps (добавлен 2026-07-13, default-off)
Дамп плана планера в `out.json["plannerOps"]` = `{tick, [операция на агента]}` на КАЖДЫЙ
solve планера (не тик-страйд), операция фикс. длины depth (EPIBTX(3)→3, напр. `wwF`/`RFw`/
`FCF`) из `get_action_horizon()` (интент планера ДО executor-override; хвостовые W допаддены
до depth — `get_action_horizon` их срезает). Хук в SYNC (`executor_dispatch.cpp::run_micro_solver`)
И STEP (`async_step_planner.cpp` worker). Gate `LORR_EPIBTX_PLAN_DUMP=1` (+ `_EVERY`),
default-off, флагман байт-в-байт. Вьюер `scripts/viewer.html`: клик/Shift-drag по агенту →
операция строкой над ним + в панели; delayed-агенты красным; Targets off по умолчанию.

## TICK-TRUE reservation mode 2: dense Σ −6.9%, ось закрыта с механизмом (2026-07-11, planning-42)

Round-2 tick-резервации по мандату юзера («с нуля»): `LORR_EPIBTX_RESERVATION_MODE=2`
внутри EPIBTX — время таблицы ≈ реальному (W=1 тик — Simulator потребляет staged-W за
move; F/R/C=action_cost; фаза mid-primitive из primitive_progress; tail-hold) + 4 ручки:
`_RELEASE_LAG` / `_TAIL_AC` / `_LEADW_TICKS` / `_SRC_HOLD`. Default-off, флагман
байт-в-байт. Полная история: `loop_ideas/tick_sipp/00-05*.md`, сырьё
`bench_results/tick_sipp_dense10k_{v1,final}_20260711/`.

Команда финала: `run_remote.sh --scenario dense --planners EPIBTX --epibt-depth 3
--steps 10000 --parallel 64 --threads 1 --env-sweep LORR_EPIBTX_RESERVATION_MODE=0,2
--env-sweep LORR_EPIBTX_TICKTRUE_LEADW_TICKS=3` (лучшая точка: sh1/lag0/lw3/tail-full).

| группа | mode 0 | mode 2 best | Δ% | заметка |
|---|---:|---:|---:|---|
| simple Σ8 | 1 155 | 1 203 | **+4.2%** | стабильный плюс во всех 4 прогонах |
| tunnel Σ13 | 4 895 | 4 907 | +0.2% | @1k был +3..5% (lag0), шумит |
| maze Σ | 11 389 | 12 727 | +11.7% | m0 словил дедлок-карманы (stuck 33%) — бимодальный шум |
| room Σ | 20 523 | 19 902 | −3.0% | |
| rand Σ4 | 59 049 | 51 570 | **−12.7%** | тюрьмы накапливаются: 1k −9% → 10k −13% |
| **ALL Σ50** | **97 011** | **90 309** | **−6.91%** | (v1 lag1: −13.0%) |

**Вердикт: [negative] для dense-total, но ось закрыта С МЕХАНИЗМОМ (7 опровергнутых
гипотез, все контр-экспериментами):**
1. Модель коллизионно-звуковая (0 errors без delay) — проблема не в корректности.
2. Слипы/delay — не причина (tunnel-коллапс воспроизводится без delay).
3. Короткий tail-hold — хуже (фантомные планы сквозь парковки).
4. Оконные ведущие W (LEADW) — не двигают.
5. Release-lag — монотонный минус (лечит errors ×2, режет throughput по −8%/тик).
6. stuck-tiebreak — усугубляет (стоячие клеймят первыми).
7. Отказ от source-hold — катастрофа −42..−80% (mid-F циклы, непереплануемые).

**Корневой механизм (главное знание):** правдивая single-owner таблица не выражает
парный хэндофф «въезжаю, пока он выезжает». В этой системе его исполняет
**амортизатор ActionModel** (mid-primitive W-пауза, executor per-tick retry) + ре-солв
каждые ac тиков. С source-hold правда тюрьмит эскейпы (перманентные конвои-карманы на
rand: dest-claim соседа блокирует F-выход из клетки), без него — разрешает встречные
транзиты с разнесёнными на 1-2 тика dest-слотами (в depth-модели они падают в ОДИН
слот и сериализуются!) → mid-F взаимные заморозки. **Mode 0 — не «неточная», а
равновесная модель, ко-дизайненная с амортизатором: depth-фикция и есть интерфейс к
нему.** SIPP-поиск поверх правдивой таблицы закрыт той же логикой: поиск оптимизирует
внутри модели конфликтов, а связывающее ограничение — сама модель (−5..−80% в любом
варианте правды). Tick-edge реален только на simple (+4%) и эпизодически
tunnel/bottleneck — ~6% dense-веса, rand-доминация решает.

## hit_tail_mode=4 (at-goal promotion): флагман PEPIBTX_LNS dense Σ +0.9%, simple-1 +16% (2026-07-10, planning-39)

Продолжение секции ниже (mode3). **mode4 = mode3 + AT-GOAL PROMOTION**: цель под ногами +
известен `targets[1]` → op'ы скорятся сразу к СЛЕДУЮЩЕМУ waypoint'у (агент не теряет boundary
на ожидание переключения target; errand завершается гарантированно — location меняется в конце
primitive). Дефолт ветки planning-39. Ключевое: mode4 **planner-зависимый** — у жадного EPIBTX
ломает maze (−7.6%, insta-exit без repair), у LNS-семейства repair чинит съезды → все семейства
в плюсе. EPIBTX standalone не шипится → глобальный дефолт по LNS-данным.

Конфиг тот же (dense 50 ячеек, 10k, p64×t1, within-run 0↔4), крашей нет:

| группа | EPIBTX_LNS (4 прогона) | PEPIBTX_LNS флагман (3 прогона) |
|---|---|---|
| simple | +8.9 / +9.0 / +10.0 / +11.1 | +9.7 / **+10.9** / +10.1 (simple-1: 78-80→93, **+16%** во всех) |
| tunnel | +1.0 / −0.3 / +2.0 / −1.5 | −1.3 / +0.3 / +1.3 |
| maze | +2.3 / −2.8 / +5.2 / −1.5 | −2.2 / +2.1 / +4.2 |
| room | +1.8 / +1.0 / +0.3 / +2.3 | +4.1 / +0.5 / +0.8 |
| rand | +1.3 / +1.7 / +1.2 / +1.2 | +0.3 / +1.1 / +1.3 |
| **Σ** | +1.60 / +0.92 / +1.68 / +1.02 (avg **+1.31%**) | +0.64 / +1.17 / +1.69 (avg **+1.17%**) |

**Вердикт: работает на флагмане, gate-free, все прогоны Σ+** (итог 5 прогонов флагмана:
+0.64/+1.17/+1.69/+0.72/+0.38 = avg **+0.92%**; EPIBTX_LNS 6 прогонов avg +1.30%;
simple-1=93 во ВСЕХ). Big-валидация (PEPIBTX_LNS, p2×t16, 0↔4): fulfill-A +0.4% / bos −0.1% /
orz +0.2% — нейтрал, регрессий нет.

Побочно вскрыт и **ПОЧИНЕН базлайновый краш-класс** (~1-2%/LNS-ячейку, SIGSEGV в unmodifiable
Simulator: один 100ms-хиккап `next_command` в последних тиках → dead-tick записи за пределы
чанк-буферов, аллоцированных ровно под simulation_time). Триггер — диск-шторм финиширующих
соседних ячеек бенча; писатели на hot-path: (1) predict-NDJSON с per-round fflush
(predict_quality_sink.cpp), (2) unbuffered stderr-лог (std::cerr unitbuf, log.hpp). Фиксы:
setvbuf 64KB + отложенный flush из saveResults (warn/error флашатся сразу; на терминале
поведение прежнее). Верификация на краш-композиции: **4/200 → 1/200 → 0/200** крашей.
Механика bench-only (LORR_STATS-артефакты; на eval sink'и не активны).

**Рефутировано в ту же ночь (infinity-кампания, всё поверх mode4):** early_hit_bonus
(флагман −2%), inherit_bonus 2/8 (плато, ib=8 знак флипается: +0.58/−0.60), path-walk destroy
`LORR_LNS_PATHWALK_DESTROY` (MAPF-LNS2 random-walk по блокерам маршрута: нейтрал ±0.3%,
стенд-прайор «stuck-op мёртв на dense» подтверждён на lifelong; код в дереве default-off),
lns_anneal_tol=0.5 (solo avg +0.66% шумит, в стеке с mode4 НЕ аддитивен → откачен из дефолта).
Сырьё всей кампании: `bench_results/2026-07-09_epibtx_op_metric/` (RESEARCH.md + архивы 00-28).

## hit_tail_mode=3: анти-спин на errand'ах = dense Σ +1.47% gate-free (2026-07-09, planning-39)

**Корень (найден target-trace'ом на simple-1, 1 агент 3×3):** при цели ПОД НОГАМИ (errand
только что назначен/завершается) early-hit в `get_smart_dist_IMPL` даёт dist=0 ВСЕМ op с
неподвижным первым шагом, и тай-брейк `−desired` выбирает максимальный индекс = движение-тяжёлый
спекулятивный разворот (RFF/CFF), чьё направление флипает от валидности хвоста при смене
ориентации → холостая пара R↔C на КАЖДОМ errand'е (~весь rotate 42% simple-1). Прежний диагноз
«diagonal axis-tie livelock» опровергнут (цель была не диагональный угол, а собственная клетка);
шедулер-churn исключён (`reassignment_rate=0` корректен, прогрессия errand'ов чистая).

**Фикс `hit_tail_mode` (config.hpp, env `LORR_EPIBTX_HIT_TAIL_MODE`):** оценка post-arrival
хвоста hit-op'ов. `1` = слепой спин-штраф (+1 HM повороту после прибытия); `2` = next-wp ±1
(reward −1 РЕФУТИРОВАН: score-инфляция — dist=−1 < WWW=0 раздувает diff на ~N, at-goal агенты
перевешивают проезжающих в push-конфликтах → разреженный maze −4.5/−12.7%); **`3` (дефолт
ветки planning-39) = next-wp penalty-only**: +1 HM-юнит hit-op'у, чей хвост УВОДИТ от следующего
waypoint'а (`robots[r].targets[1]`); драйв-к-следующему выигрывает ничьи через индекс без
инфляции. Не-hit ordering не задет (hit ≤ 3 < 4 ≤ min non-hit raw).

Конфиг: EPIBTX (flagship-overrides: малые SYNC_STEP d3, rand STEP), sched TOPK_HUNGARIAN_GREEDY
BACKGROUND, exec PRIORITY_TPG, GG ENABLE + PriorityField PROGRAM, 10k тиков, реальный pDelay,
`--parallel 64 --threads 1`, within-run A/B `--env-sweep LORR_EPIBTX_HIT_TAIL_MODE=0,3`, 2 прогона.

| группа | mode3 Δ% (run F) | mode3 Δ% (run G) | 2-run avg |
|---|---:|---:|---:|
| simple | +11.2 | +10.6 | **+10.9** |
| tunnel | +1.0 | +1.2 | +1.1 |
| maze | +4.3 | +3.3 | **+3.8** |
| room | +0.8 | +1.1 | +1.0 |
| rand | +1.8 | +0.3 | +1.05 |
| **Σ (50 ячеек)** | **+1.95** (95149→97002) | **+1.00** (96070→97032) | **+1.47** |

**Вердикт: работает, gate-free — все 5 семейств в плюсе в обоих прогонах** (разброс Σ 1.0↔2.0
шумный, но знак стабилен). Поведение: simple-1 rot 42→37, plW 8→21 (агент закрывает errand стоя
и едет к следующему вместо спекулятивных разворотов). Остаточный минус: tunnel-26 −16% (плотный
коридор, мягче mode1 −60%); maze-50 — хаос-аттрактор (±35% между прогонами в обе стороны).
Big-валидация fulfill-A/bos/orz — см. дополнение ниже. Сырьё:
`bench_results/2026-07-09_epibtx_op_metric/` (RESEARCH.md + архивы 00-15). Побочные знания:
op_inherit map-split (rand +5.8% / tunnel −5.4%, изоляция inherit_bonus 0↔4); obj_profile
Δ-комбайнеры (first-step-bonus β / penalize-backward κ в целой HM-шкале) выбор op почти не
флипают — endpoint-base доминирует; op-type reward (движение≻WAIT) несущий (−41% без него).

## dense: depth=4 НЕ переносится на флагман PEPIBTX_LNS (2026-07-08)

Матрица ниже (EPIBTX) показала «STEP d4 = лучший». Проверка на РЕАЛЬНОМ флагмане
(PEPIBTX_LNS+ALNS, kDefaults, override-таблица в коде, dense 50 ячеек p64×t1) — **вывод НЕ
перенёсся**. Baseline = текущий override (все малые SYNC d3, rand STEP d4+knobs) = **120440**.
Два A/B через правку `test_config_override`:

| группа | baseline SYNC d3 | maze/room→STEP d4 | все малые SYNC d4 | вывод по d4 (флагман) |
|---|---:|---:|---:|---|
| simple | 1207 | 1285 (+6.5%) | 1288 (+6.7%) | d4 помогает |
| tunnel | 5449 | 5874 (+7.8%) | 6079 (+11.6%) | d4 помогает |
| maze | **14135** | 12676 (−10.3%) | 13091 (−7.4%) | **d4 ВРЕДИТ** |
| room | **19354** | 19221 (−0.7%) | 18472 (−4.6%) | d4 вредит (в SYNC) |
| rand | 80295 | 80192 | 80435 | не тронут |
| **TOTAL** | **120440** | 119248 (−1.0%) | 119365 (−0.9%) | нет-регресс |

**Вердикт: на флагмане PEPIBTX_LNS depth=4 — НЕ рычаг на dense.** Помогает только simple/tunnel
(+6.7/+11.6%), но вредит maze/room (−7.4/−4.6% — это ЧИСТО эффект d3→d4, режим = baseline SYNC).
Матричный вывод EPIBTX «малые→d4 +5.5%» НЕ переносится на PEPIBTX_LNS+ALNS (planner-зависимо:
LNS+ALNS уже извлекает глубину свипами, лишний depth удорожает solve и рушит координацию на
maze/room). maze→STEP тоже негатив (−10.3%). Максимум = d4-только-simple/tunnel ≈ +0.7% (в шуме
~1.5%). depth-ось для флагман-dense закрыта. Baseline-конфиг (SYNC d3 малые) остаётся.

## dense: EPIBTX depth × mode матрица (2026-07-08)

Полная матрица depth{3,4,5} × mode{STEP,SYNC_STEP} на dense (50 ячеек, EPIBTX, sched
TOPK_HUNGARIAN_GREEDY·BACKGROUND, GG ENABLE + PriorityField PROGRAM, 10k тиков, реальный pDelay,
`--parallel 64 --threads 1`). Режим пиннится `--env-sweep LORR_PLANNER_MODE=...` (пин отключает
flagship-override флип STEP→SYNC, [shared_env_bridge.cpp:176](../../src/bridge/shared_env_bridge.cpp)).
Команда — `run_remote.sh --scenario dense --planners "EPIBTX(3)" "EPIBTX(4)" "EPIBTX(5)"
--env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP --parallel 64 --threads 1`.

| группа | STEP d3 | STEP d4 | STEP d5 | SYNC d3 | SYNC d4 | SYNC d5 |
|---|---:|---:|---:|---:|---:|---:|
| simple | 817 | 810 | 774 | **1051** | 1024 | 968 |
| tunnel | 4076 | 4587 | 4534 | 4833 | **5014** | 4901 |
| maze | 12313 | 13216 | **13845** | 11598 | 11969 | 13369 |
| room | 18984 | 20189 | 19402 | 20216 | **20427** | 17524 |
| rand | 57923 | **61183** | 60033 | 55365 | 41901 | 6304 |
| **TOTAL** | 94113 | **99985** | 98588 | 93063 | 80335 | 43066 |

Реконструированный флагман (mixed: SYNC d3 на simple/tunnel/maze/room + STEP d3 на rand) = **95621**.

**Вердикт:**
1. **Лучший единый конфиг = pure STEP depth=4 = 99985 = +4.6% над флагманом** (вне шума ~1.5%).
2. **depth=5 не окупается** (98588 < 99985): помогает только maze, режет rand/tunnel.
3. **SYNC ломается на глубине** (не budget — solve_avg 9.5/1.8ms << 5000ms): rand SYNC d4 −32%,
   d5 −89% (gridlock, dead_tick 0.39, агенты стоят). SYNC жив только при d3. Подтверждает: EPIBTX
   держится на speculative STEP-predict, «от реального состояния» разваливается на открытых плотных.
4. **maze хочет STEP, не SYNC**: STEP d4/d5 (13216/13845) > флагманский SYNC d3 (11598) на +14/19%.
   Флагман зря флипает maze в SYNC — потенциальный точечный выигрыш.
5. Per-map oracle (mode+depth по группе) = **101520 (+6.2%)**: rand=STEP d4, maze=STEP d5,
   room/tunnel=SYNC d4, simple=SYNC d3.

⚠ depth=4 глобально на fulfill РЕГРЕССИРУЕТ (fulfill-A EPIBTX −8.5%, PEPIBTX_LNS −21.5%,
см. [baselines_maps.md](baselines_maps.md)) — depth=4 гейтить ТОЛЬКО для dense, не глобально.

## rand-A: agent-priority uniform_power + flat order = +7.2% над d4-STEP best, 2026-07-06

Ресёрч «приоритеты агентов на random» поверх лучшего baseline EPIBTX_LNS d4 STEP (17708). Гипотеза:
крутой приоритет `robot_power=rank^exp` (exp=3) даёт sacrificial-lock, LNS отвергает разблокировку
хвостов. Свип 2×2 `obj_uniform_power {0,1}` × `robot_power_exponent {3.0,1.0}` на rand-A{,-2,-3,-4}
(10k, budget 250, STEP, p16t4). Заметки: `loop_ideas/rand_a_priority/`.

| uniform | exp | MEAN finished | vs baseline |
|---:|---:|---:|---:|
| 0 | 3.0 (baseline) | 17674 | — |
| 0 | 1.0 | 18493 | +4.64% |
| 1 | 3.0 | 18854 | +6.68% |
| **1** | **1.0** | **18954** | **+7.24%** 🏆 |

**Вердикт (работает, вне шума):** `obj_uniform_power=1` (вес=1 всем активным → LNS максимизирует
ЧИСЛО движущихся, а не взвешенную сумму) воспроизводит прежний +6.67% и на новом d4-STEP baseline.
`robot_power_exponent` продолжает влиять на ПОРЯДОК обработки (order сортируется по rank^exp даже при
uniform objective), поэтому exp=1 поверх uniform добавляет ещё +0.5%. Лучшее = **uniform=1 + exp=1 =
18954 (+7.24%)**. Разброс 4 сэмплов ~1% → сигнал. Подтверждает интуицию про приоритеты: на открытой
random-карте ПЛОСКИЙ приоритет бьёт крутой rank-based. Шиппабельная форма (гейт на random):
`LORR_EPIBTX_OBJ_UNIFORM_POWER=1 LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY=1` (+ exp=1).

**iter2 — heat-priority (+~0.7%):** uniform=1 fixed, heat_priority_lambda≈4 (насыщается к 8) добавляет
~+0.7% (congestion-aware порядок обработки); exp=0.5 не лучше exp=1. Лучшее накопленное = **uniform=1
+ exp=1 + heat_λ=4 = 19150 (+8.35% над 17674, +19.3% над исходным флагманом PEPIBTX_LNS(3) STEP=16054)**.
heat на грани шума, робастное ядро = uniform (+6.68%) + exp=1.

**iter3 — congestion исчерпан:** на приоритетно-уплощённом baseline усиление `dijkstra_lambda`
(6→9→12) или `stuck_lambda` (3→5) МОНОТОННО регрессирует (−2..−5%). uniform уже максимизирует
движение → доп. congestion-штраф только тормозит. Дефолты dj=6/stuck=3 оптимальны, ось закрыта.

**Итоговая рекомендация rand-A:** EPIBTX_LNS d4 STEP + `OBJ_UNIFORM_POWER=1` (random-only) +
`ROBOT_POWER_EXPONENT=1.0` (+ опц. `HEAT_PRIORITY_LAMBDA=4`). Заметки: `loop_ideas/rand_a_priority/`.

**A/B EPIBTX_LNS vs PEPIBTX_LNS (оба на полном оптимизированном конфиге d4 STEP + все knobs):**
EPIBTX_LNS 19695 (solve 2.8ms) vs PEPIBTX_LNS 19409 (solve 447ms) = PEPIBTX_LNS **−1.45%** (проигрывает
на всех 4 сэмплах). PEPIBTX_LNS solve=447ms пробивает budget 250ms → MT-ALNS заточен под большие
карты; на тесном rand плоский EPIBTX_LNS быстрее. Гэп сузился с −4.1% (голый) до −1.45%, знак тот же.

**SHIPPED — RAND override (держим единый флагман PEPIBTX_LNS, no hybrid по map_type):**
`config::test_config_override` case RAND переведён с `SYNC_STEP` на профиль **d4 STEP + agent-priority
knobs**: `epibt_depth=4, robot_power_exponent=1.0, obj_uniform_power=1, heat_priority_lambda=4.0,
dist_compress_scale=16.0` (+ прежний `active_nearest_fraction=0.6` для S-track). Механизм: расширен
`TestConfigOverride` (+ per-map depth/knobs) + сеттеры (`config.cpp`) + `apply_test_config_overrides`
(env-precedence: явный `LORR_*` сильнее). Верификация чистым флагманом (без env-pinов) rand-A×4:
override сам применил depth=4/STEP/uni=1/exp=1/heat=4/dc=16, MEAN=**19333** vs прежний
PEPIBTX_LNS d3 SYNC 16224 = **+19.2%**. Байт-в-байт off-rand (только `TestType::RAND`); откат
`LORR_TEST_OVERRIDES=0`.

## rand-A: EPIBTX_LNS d4 STEP = лучший (+10.3% над флагманом), 2026-07-06

Свип planner × mode × depth на **rand-A** (4 task-сэмпла `rand-A{,-2,-3,-4}`, одна карта
random-64-64-10 N=1500, разные RNG-потоки задач). Флагманские дефолты (TOPK_HUNGARIAN_GREEDY
BACKGROUND / PRIORITY_TPG / GG ENABLE), track COMBINED, 10k тиков, budget 250ms, реальный delay,
`--parallel 16 --threads 4`. Архив: `logs_rand-A/`. Полная таблица — в
[`baselines_modes_depth.md`](baselines_modes_depth.md) («rand-A × planner × mode × depth»).

```
./scripts/run_remote.sh --scenarios rand-A rand-A-2 rand-A-3 rand-A-4 \
  --planners 'EPIBTX(3)' 'EPIBTX(4)' 'EPIBTX_LNS(3)' 'EPIBTX_LNS(4)' 'PEPIBTX_LNS(3)' 'PEPIBTX_LNS(4)' \
  --env-sweep LORR_PLANNER_MODE=SYNC_STEP,STEP --steps 10000 --parallel 16 --threads 4 --build-jobs 64
```

**finished_total (mean 4 сэмпла), топ:**
| config | MEAN | vs флагман PEPIBTX_LNS(3) STEP |
|---|---:|---:|
| **EPIBTX_LNS(4) STEP** | **17708** | **+10.3%** |
| PEPIBTX_LNS(4) STEP | 17007 | +5.9% |
| EPIBTX_LNS(3) STEP | 16354 | +1.9% |
| PEPIBTX_LNS(3) STEP (флагман) | 16054 | — |
| EPIBTX_LNS(4) SYNC_STEP | 12718 | −20.8% |

**Вердикт (работает):** для rand-A оптимум — **EPIBTX_LNS, depth 4, PlannerMode STEP**. (1) STEP≫SYNC
на d4 (SYNC d4 коллапс −28%, подтверждает map-override «rand·SYNC только d3»); d3 STEP≈SYNC. (2) d4
помогает в STEP, вредит в SYNC. (3) **Флагманский ALNS/MT (PEPIBTX_LNS) не окупается**: solve≈450ms
пробивает budget 250ms → морит итерации; plain EPIBTX_LNS solve~3ms делает ~130 LNS-свипов и
выигрывает +4%. Разброс между 4 сэмплами ~1-1.4% → вне шума. ⚠ вывод rand-специфичен (budget 250ms);
на fulfill/iron с большим budget MT-ALNS выигрывает.

## EPIBTX4 direction-first — NEGATIVE, ось порядка кандидатов закрыта (2026-07-02, planning-29)

Dir-first перебор кандидатов: dense 2-run **−3.95%** (rand −5.6/−4.4%), fulfill −1.3/−1.5%;
target-reservation fulfill **−6.6…−9.1%** (over-reservation, второй некролог после per-tick);
group-cap sweep: cap1 **−29%** / cap2,3 −18% — cap форсирует раннее переключение направления.
Спектр eager-switch ← plain (оптимум) → lazy-switch: глобальный smart_dist-порядок пула —
локальный оптимум с двузначными стенками, порядок кандидатов НЕ рычаг (согласуется с
EPIBTX_ASTAR-паритетом). Полные таблицы и механика —
[`baselines_solvers.md`](baselines_solvers.md), секция EPIBTX4.

## Per-test override SYNC_STEP — A/B на малых картах (2026-06-27, EPIBTX(4) d4)

Валидация per-test config override (`test_config_override` в `utils/config.hpp`):
малые карты флипаются STEP → SYNC_STEP. A/B `--env-sweep LORR_TEST_OVERRIDES=0,1`
(0 = STEP baseline, 1 = SYNC override) на `--planners EPIBTX(4) --schedulers CONFIG
--guidances CONFIG --scenarios simple tunel dense maze room --parallel 64 --threads 1
--steps 10000`. Парное сравнение (оба режима на одном сценарии), 50 сценариев.

| группа | STEP | SYNC | Δ% | вердикт (vs шум) |
|---|---:|---:|---:|---|
| simple | 799 | **1014** | **+26.9%** | SYNC, вне шума |
| tunel | 4404 | **4834** | **+9.8%** | SYNC, вне шума |
| maze (13) | 11377 | **12145** | **+6.8%** | SYNC нетто (per-cell шумно ±7-14%; eval maze-A/B +15.8%) |
| room (12) | 20123 | **20437** | +1.6% | ≈нейтрал (room-шум ±2.5-5%; eval room-A/B +9.1%) |
| **rand** | **61305** | 54812 | **−10.6%** | **STEP** (rand-C −19.2%, rand-D −7.2%, rand-A −4.4%; вне шума) |
| TOTAL | 98008 | 93242 | −4.9% | total тащит вниз rand (⅔ абс. объёма) |

**Вывод:** SYNC выигрывает simple/tunel/maze (eval) и нейтрален на room; **rand на d4
регрессирует** — ровно d4-эффект из этого файла («mode×depth: maze-A/B+room-A/B+rand-A/B/C/D STEP→d4, SYNC→d3»).
**Решение: rand исключён из override (→ STEP), simple/tunel/maze/room → SYNC.**
Итог такого конфига = `SYNC(simple+tunel+maze+room) + STEP(rand)` = 99735 vs all-STEP
98008 = **+1.8%**. ⚠ Один A/B-прогон; тест на EPIBTX(4) (не на LNS-флагмане — там
results.md ниже показывал всю maze-A/B+room-A/B+rand-A/B/C/D → STEP при d4, проверить отдельно если флагман=LNS).

> 📄 **Полная matrix EPIBTX/EPIBTX_LNS × d3/d4 × STEP/SYNC_STEP на всех малых картах
> (per-group + per-scenario):** [`depth_mode_matrix_2026-06-27.md`](depth_mode_matrix_2026-06-27.md).
> Вывод: **depth — рычаг.** simple/tunel → SYNC на всех; dense (maze/room/rand) **d3 → SYNC**
> (выигрывает всё, Σ LNS +5.5%), **d4 → STEP** (rand коллапсит на SYNC: +53-60%). Лучший
> малый конфиг = **d3 + SYNC_STEP**. ⚠ STEP смещён oversubscribe'ом (p64 async-worker) — STEP-победы надёжны.

> 📄 **Та же matrix на fulfill** (warehouse, p4×t16 БЕЗ oversubscribe — честно) — в том же
> файле [`depth_mode_matrix_2026-06-27.md`](depth_mode_matrix_2026-06-27.md) (секция «fulfill»).
> **Зеркало малых: fulfill → STEP во ВСЕХ 24 ячейках** (Σ STEP +13÷38%). d4+SYNC на warehouse =
> коллапс (fulfill-A/C −55÷63%). Лучший fulfill = **EPIBTX_LNS·STEP**. Подтверждает гейт
> «SYNC на малых, STEP на fulfill» — override прав, что FULFILL_A/B/C не флипает.

## EPIBT depth-sweep на текущем коде — EPIBTX + LNS (2026-06-26, planning-5)
Полный разбор: [`epibt_depth_research_2026-06-26.md`](epibt_depth_research_2026-06-26.md). STEP флагман,
10k, p64×t1 (small) / p4×t16 (fulfill), within-run `--env-sweep LORR_EPIBT_DEPTH`.

**Лучшая глубина (вывод):**
- **Малые карты → d4** (сдвиг с d3-дефолта на текущем коде, ВНЕ шума, 2 прогона + кросс-валидация
  2026-06-25): EPIBTX maze-A/B+room-A/B+rand-A/B/C/D **+5.5%** / tunel **+7.6%** (ALL 70204 vs d3 66524); LNS·STEP maze-A/B+room-A/B+rand-A/B/C/D **+6.6%**,
  ALL 84469 (+8.3%). simple нечувствителен (шум). solve_ms-цена d4 ×1.9 (maze-A/B+room-A/B+rand-A/B/C/D 14→26мс).
- **tunel любит глубину:** EPIBTX d4; **LNS монотонно глубже = лучше (d6 +52.7%)**.
- **fulfill (warehouse):** EPIBTX → нейтрален (navigation-limited): A/B d3/d4/d5 в ±2% (шум), d5 A −6.6%,
  d4 режет schErr 448→191. **EPIBTX_LNS fulfill-A → d3 строго** (d4 −11.9%, d5 −24.7%, мой прогон ≈
  2026-06-25 d4 −12.5%; budget-bound: глубже base морит LNS-свипы); fulfill-B плоско. Лучший fulfill = d3.
- **mode×depth (LNS):** maze-A/B+room-A/B+rand-A/B/C/D STEP→d4, SYNC→d3 (знак переворачивается режимом).
- **d5 нигде не оптимум; d6 коллапс на maze-A/B+room-A/B+rand-A/B/C/D у обоих** (LNS budget-starved −76÷95%; SYNC rand-C SIGSEGV;
  plain EPIBTX wall-explosion). **LNS·d4 = лучший общий small-конфиг (ALL 84469, +20% над EPIBTX·d4).**
- **Кандидат:** сменить дефолт d3→d4 на малых (нужно eval-подтверждение orz/iron/bos + учёт wall ×1.9).

## Refactor-верификация EPIBTX·STEP (2026-06-24, сервер 96 ядер)

После рефактора epibtx-подсистемы (split `epibtx.cpp` → internal.hpp + score/build/solve,
вынос вариантов lns/micro/tick/snapshot/pepibtx в свои папки, миграция env-кнобов в
`config.hpp`, `Timer` вместо `steady_clock::now()`, вывод через `LOG(...)`, causal_pibt
`ASSERT`) + смена kDefaults `planner.type` **PEPIBTX_LNS → EPIBTX**. Сборка `lifelong` зелёная,
0 ошибок компиляции (весь пул).

**Конфиг:** EPIBTX · STEP · depth 3 · op_inherit=1 · scheduler TOPK_HUNGARIAN_GREEDY/BACKGROUND ·
executor PRIORITY_TPG · guidance DISABLE · stuck/dijkstra `random_only=true` (planning-3) ·
10000 тиков · `run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --parallel 64 --threads 1` ·
сервер 96 ядер / 193 GB.

| группа | finished (2026-06-24) | EPIBTX·STEP baseline (2026-06-22, results_per_scenario) | Δ |
|---|---|---|---|
| simple | 802 | 839 | −4.4% |
| tunel | 4103 | 4219 | −2.7% |
| maze-A/B+room-A/B+rand-A/B/C/D | **55057** | 51956 | **+6.0%** |
| **Σ** | **59962** | **57014** | **+5.2%** |

schedule errors: **25** (rand-C 2, rand-D 23); остальные 27 сценариев = 0; tunnel-28=0 (как в baseline).

**⚠️ Сравнение конфаундится — это НЕ чистый refactor-A/B.** Между baseline (2026-06-22) и сейчас
изменилось 3 вещи: (1) `stuck_random_only`/`dijkstra_random_only` false→true (planning-3,
2026-06-24, **не рефактор**) — раньше штрафы ВКЛ везде, теперь только на RANDOM → меняет
simple/tunel/maze/room; (2) сервер 64→96 ядер; (3) `--parallel` 16→64. EPIBTX·STEP — anytime+async,
`finished` зависит от wall-clock компьюта на тик → машина и параллельность влияют.

**Вердикт: рефактор EPIBTX не сломал — byte-identical by construction.** `git diff config.hpp`
показывает единственное изменение поведенческого дефолта — `.type`; прочие правки — чистая
реорганизация (split/перенос/LOG/Timer/ASSERT), алгоритм/дефолты не тронуты. Числа в ожидаемом
диапазоне EPIBTX·STEP, формы по картам совпадают, структурных регрессий нет. Дельты vs baseline =
planning-3 гейты + смена машины/параллельности, не рефактор. Для чистого byte-identical нужен
old-vs-new бинарь на ОДНОЙ машине/конфиге.

## STEP vs SYNC_STEP на текущем флагмане EPIBTX_LNS (2026-06-25, сервер 96 ядер)

> 📄 **Полный самодостаточный разбор (контекст + per-scenario таблицы d3/d4 × оба режима + механизм +
> карта-гейт):** [`step_sync_depth_matrix_2026-06-25.md`](step_sync_depth_matrix_2026-06-25.md).
> Ниже — краткая выжимка.

A/B `LORR_PLANNER_MODE=STEP,SYNC_STEP` (env-sweep, одна команда) на ТЕКУЩЕМ kDefault
(`planner.type=EPIBTX_LNS`, резервация mask=51, depth=3, scheduler TOPK_HUNGARIAN_GREEDY,
executor PRIORITY_TPG, guidance ENABLE — всё CONFIG). 10k тиков, реальный pDelay,
`--parallel 64 --threads 1` (запрос юзера; 96 ядер → не oversubscribe). Команда:
`run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --threads 1 --parallel 64 --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP`.

| группа | STEP | SYNC_STEP | Δ% | STEP wall | SYNC wall |
|---|---:|---:|---:|---:|---:|
| simple | 983 | **1184** | **+20.4%** | ~895 s | ~81 s |
| tunel | 4808 | **5278** | **+9.8%** | ~938 s | ~161 s |
| maze-A/B+room-A/B+rand-A/B/C/D | 72838 | **76037** | **+4.4%** | ~900–966 s | ~82–311 s |
| **Σ29** | 78629 | **82499** | **+4.9%** | — | — |

Крайности: simple-8 3→**48**, tunnel-24 192→**304** (+58%), tunnel-26 70→**122** (+74%),
rand-B +9.0%. Регрессий вне шума нет.

**Вердикт: SYNC_STEP побеждает STEP на всех трёх группах** — throughput +5…+20% и wall в 3–11× ниже.
Двойная причина: (1) STEP async-worker планирует на предсказанном состоянии, `pos_miss=95–100%` с
реальными delays → горизонт под неверный мир (= E2 «predicted-state» в `BENCHMARK_BASELINES.md`);
(2) `EPIBTX_LNS` budget-bound — в async-worker крутит весь plan-budget непрерывно (avg step
**89 ms** vs SYNC **8 ms** на simple-1) → wall взрывается, SYNC LNS выходит рано. Подтверждает
кампанию 2026-06-22 (EPIBTX_LNS: SYNC_STEP 72285 > STEP 68225) и orz-оптимум (SYNC_STEP +33%).
Зеркало — fulfill (STEP > SYNC, predicted-committed = качество). **Гейт: SYNC_STEP вне warehouse,
STEP на fulfill.** ⚠ Замечен устаревший комментарий `info.hpp:240` «Дефолт: DEFAULT» — реальный
kDefault `config.hpp` = `STEP`; истина по коду.

### depth=4 — режим × глубина взаимодействуют (2026-06-25)

Тот же A/B + `--env-sweep LORR_EPIBT_DEPTH=4`. rc=0, wall 972s.

| группа | STEP d4 | SYNC d4 | Δ(SYNC/STEP) | лучший из 4 (d3/d4 × mode) |
|---|---:|---:|---:|---|
| simple | 1028 | **1265** | +23.1% | SYNC·d4 **1265** |
| tunel | 5555 | **6484** | +16.7% | SYNC·d4 **6484** |
| maze-A/B+room-A/B+rand-A/B/C/D | **78101** | 68997 | −11.7% (STEP!) | STEP·d4 **78101** |
| Σ29 | **84684** | 76746 | −9.4% | — |

**depth=4 vs depth=3:** STEP +7.7% ALL (maze-A/B+room-A/B+rand-A/B/C/D +7.2% — глубина помогает STEP везде); SYNC maze-A/B+room-A/B+rand-A/B/C/D
**−9.3%** (глубина ВРЕДИТ SYNC на maze-A/B+room-A/B+rand-A/B/C/D → ALL −7.0%). Все 4 rand на d4 в пользу STEP (+7.6…+17.8%).

**Вывод: на maze-A/B+room-A/B+rand-A/B/C/D знак переворачивается с глубиной.** d3 → SYNC лучший; **d4 → STEP лучший** (STEP·d4
= глобальный maze-A/B+room-A/B+rand-A/B/C/D-максимум). simple/tunel — SYNC лучший на обеих глубинах. Механизм (= depth-sweep
2026-06-20): LNS budget-bound любит мелкую глубину → в SYNC·d4 EPIBT-solve дороже, меньше
LNS-итераций, maze-A/B+room-A/B+rand-A/B/C/D проседает; STEP async-worker от глубокого горизонта на плотных rand выигрывает
(исторический «EPIBTX STEP +20% maze-A/B+room-A/B+rand-A/B/C/D»). Гейт: simple/tunel → SYNC_STEP (d3-4); maze-A/B+room-A/B+rand-A/B/C/D → SYNC при d3 /
**STEP при d4** (лучший maze-A/B+room-A/B+rand-A/B/C/D-вариант, но +900s wall = practical-риск eval-таймлимита; d4·STEP vs
d3·SYNC +2.7% на грани шума → 3-run median для submission).

### fulfill-A/B (warehouse, КРУПНЫЕ карты) — STEP vs SYNC_STEP × depth (2026-06-25)

Отдельный прогон p4×t16 (fulfill тяжёлые), 10k, реальный delay, budget config (A=5000/B=900ms).

| тест | STEP·d3 | SYNC·d3 | STEP·d4 | SYNC·d4 | лучший |
|---|---:|---:|---:|---:|---|
| fulfill-A (10000 аг) | **22997** | 17627 | 20123 | 12650 | STEP·d3 |
| fulfill-B (5000 аг) | 35042 | 30822 | **35193** | 29157 | STEP·d4≈d3 |

**Знак ПРОТИВОПОЛОЖЕН мелким картам — на warehouse STEP доминирует:** A STEP·d3 **+30.5%** над SYNC·d3
(d4 +59%), B **+13.7%** (d4 +20.7%). **depth=4 не окупается:** A d4 хуже d3 (STEP −12.5%, SYNC −28%);
B d4≈d3 (шум). **SYNC нестабилен на fulfill-A:** schedule errors 581(d3)/335(d4) vs STEP 1–3
(синхронный solve не успевает за 10000 агентов → заморозка). Sanity vs эталон 2026-06-22: STEP·d3
A 22997≈21419, B 35042≈34546 — совпало. **Лучший fulfill = STEP·d3.** Полный разбор:
[`step_sync_depth_matrix_2026-06-25.md`](step_sync_depth_matrix_2026-06-25.md).

## EPIBTX solve_passes / single-pass (2026-06-26, planning-6)
Полный разбор: [`epibtx_solve_passes_2026-06-26.md`](epibtx_solve_passes_2026-06-26.md). Новый флаг
`LORR_EPIBTX_SINGLE_PASS=1` (default-off, байт-в-байт) форсит один EPIBTX::solve() вместо multi-pass
(default solve_passes=4, score-gated).

**Вывод: single_pass НЕ окупается.** Within-run A/B sp=0,1:
- **EPIBTX small −19.3%** (ALL Σ29, 2 прогона, разброс 0.4%; maze-A/B+room-A/B+rand-A/B/C/D −19.6%, tunel −15.9%, simple −12.4%)
  за ~18% экономии solve_ms (maze-A/B+room-A/B+rand-A/B/C/D 11→9мс). Multi-pass рефайн дёшев (gated early-stop) и критичен.
- **EPIBTX fulfill** бьёт меньше (navigation-limited): A −6.0% (solve 97→51мс ~2×), B +1.4% нейтрал.
  Шкала вреда = coordination-limited: small maze-A/B+room-A/B+rand-A/B/C/D −19% ≫ fulfill-A −6% ≫ fulfill-B нейтрал.
- **EPIBTX_LNS** baseline уже single (default); double_base=1 нейтрал (−0.1%); + budget-bound → speedup'а нет.
- Дефолт multi-pass (4, gated) — верный; флаг остаётся default-off research-рычагом. Починен стале-коммент
  config.hpp:730 «solve_passes 1 (default)» → 4.

## Индекс файлов с результатами

| Файл | О чём | Ключевой итог |
|------|-------|---------------|
| [`results_mode_campaign.md`](results_mode_campaign.md) | Кампания 2026-06-22 (mode × family × op_inherit) + STEP(N)-свип + исторические mode-матрицы (2026-05-31, 2026-06-21) | **SYNC_STEP — лучший режим у всех планеров.** Топ-инструмент **EPIBTX_LNS·SYNC_STEP = 72285**; лучший без LNS — EPIBTX·SYNC_STEP·inh1 = 59878. EPIBTX ≫ MSEPIBTX (+47%). op_inherit=1 для EPIBTX-цепочки. Дедлайн: EPIBTX укладывается, MSEPIBTX переполняет. |
| [`results_per_scenario.md`](results_per_scenario.md) | Полные per-scenario замеры (finished по каждой из 29 карт) — все планеры × режимы | tunnel-28=0 у всех; на simple лучший TICK, на tunel/maze-A/B+room-A/B+rand-A/B/C/D — SYNC_STEP; rand-C определяет лидера; MSEPIBTX·TICK рушится в коридорах. |
| [`results_step_lns.md`](results_step_lns.md) | STEP-pipeline, EPIBTX_LNS dead-ticks + adaptive-фикс, fulfill-замеры, SIM_SYNC oracle | Коллапс STEP+LNS на fulfill = **dead ticks** (не «опоздание плана»); adaptive-budget фикс. Perfect-sync (SIM_SYNC) проигрывает по throughput. |
| [`step_vs_sync_fulfill.md`](step_vs_sync_fulfill.md) | STEP vs SYNC_STEP на fulfill-A/B × EPIBTX/EPIBTX_LNS (2026-06-22, p2×t16) | **STEP выигрывает всегда** (A +39/+53%, B +18/+28%). Глобальный max fulfill = **EPIBTX_LNS·STEP** (B 34546). Причина — plan-quality (stuck-агенты у SYNC), не таймаут. |
| [`results_depth.md`](results_depth.md) | Depth-свип EPIBT-солвера (depth 3/4/5/6) + iterative-deepening | **EPIBTX_LNS d3 = 68695** — лучший; EPIBTX оптимален на d4 (+20.5% LNS d3 над EPIBTX d4). d6 деградирует (−26%). |
| [`results_internals.md`](results_internals.md) | Solver-внутренности: per-tick reservation (`reservation_mode`) + унификация диспатча планеров | per-tick reservation = режим внутри EPIBTX (default 0 = byte-identical флагман). Диспатч сведён в единый `Planner`/`make_planner` (byte-identical). |
| [`planner_mode_deep_dive.md`](planner_mode_deep_dive.md) | **Почему TICK < STEP/SYNC_STEP** — механизм каждого режима по коду (`file:line`) + локализация по данным + контр-эксперимент period-ladder + per-tick trace | **Дело не в частоте, а в commitment'е.** `TICK ≡ SYNC_STEP(period=1)` (51857≈51327); `SYNC_STEP(period=action_cost)`=59878 (+17%). TICK выкидывает depth-2/3 резерв-горизонт → churn/повороты на больших картах (maze-A/B+room-A/B+rand-A/B/C/D −15%, tunel f_reject ×12); но оптимальный период зависит от размера карты — на крошечной simple (3×3, до 89% занятости) TICK лучший, и тем сильнее, чем плотнее коллизия. |
| [`results_orz.md`](results_orz.md) | **orz (GAME orz900d) кампания 2026-06-24** — planner×mode×scheduler.mode грид + ablation post-#25 фич (dijkstra/stuck) + source_weight | **orz хочет SYNC_STEP+plain-EPIBTX** (противоположно fulfill). Exp1: EPIBTX·SYNC_STEP·DEFAULT=5620 = **+33.5%** над main (LNS·STEP·BG=4210). mode=+20% (доминирующий), EPIBTX>LNS=+9%, sched.mode нейтрал. Конфликт с флагманом → trade-off orz↔fulfill. |

## perf-loop: ускорение per-tick compute (SIMD/ISA/cache, ветка `perf-*`)

| Файл | О чём | Ключевой итог |
|------|-------|---------------|
| [`../../../loop_ideas/perf_loop/iter1_march_v3.md`](../../../loop_ideas/perf_loop/iter1_march_v3.md) | iter1: глобальный `-march=x86-64-v3` (AVX2/FMA) под CMake `LORR_MARCH_V3` (default-OFF, `-ffp-contract=off`) | **НЕГАТИВ.** maze-A/B+room-A/B+rand-A/B/C/D finished −0.25% (шум), fulfill-A solve_ms +2.8% (не быстрее, в ±15% шуме), finished +0.28% (шум). Hot-path = HM-scatter / pointer-chasing → gcc auto-vec эмитит AVX2 лишь в холодном коде (8206 инстр., не в bottleneck). ISA-безопасно (0 AVX-512 по objdump). **Код удалён** (негатив, не захламлять); разбор сохранён. |
| [`../../../loop_ideas/perf_loop/iter2_profile.md`](../../../loop_ideas/perf_loop/iter2_profile.md) | iter2: профиль fulfill (diag phase_us) + software-prefetch MLP в `get_used` (`LORR_EPIBTX_PREFETCH`, default-OFF) | **НЕГАТИВ + ключевой профиль.** Доминирует **solve_loop/get_used = 56.6%** (НЕ init_smart_dist=11%); hot-path ~85% scatter/memory-bound. prefetch maze-A/B+room-A/B+rand-A/B/C/D Σ8 −0.27% (ноль: OoO покрывает + нет cache-промахов в L1/L2); fulfill INCONCLUSIVE (parallel=2 memory-contention). Измерение: finished ±0.6%, solve_ms ±15% → мерить через LNS finished. Вывод: SIMD/prefetch per-tick неприменимы (Zen3 без gather/scatter). |

## Исторические/семейные прогоны (depth=3, GREEDY-эпоха)

| Файл | О чём | Ключевой итог |
|------|-------|---------------|
| [`epibt_series_sweep.md`](epibt_series_sweep.md) | Полный sweep EPIBT2…EPIBT37 × 3-4 mode × 3 семейства (Σ finished + cur/max) | STEP — самый надёжный у всех версий; SYNC_STEP был сломан у EPIBT18–33 (починен); maze-A/B+room-A/B+rand-A/B/C/D-чемпион EPIBT27·SYNC_STEP=37960 (concave-компрессия). |
| [`epibtx/dense_compression_and_family.md`](epibtx/dense_compression_and_family.md) | Concave-сжатие дистанции в EPIBTX (SHIP под `random_only`) + семейство EPIBTXn=EPIBTn+резервация | Компрессия log1p@12 → maze-A/B+room-A/B+rand-A/B/C/D +6% SYNC / +12–17% STEP (rand-only гейт, `config.hpp:1476-1478`). EPIBTXn на maze-A/B+room-A/B+rand-A/B/C/D — паритет с флагманом (±2%). |
| [`fulfill_snapshot_replay.md`](fulfill_snapshot_replay.md) | Snapshot-реплей EPIBTX/EPIBTX_LNS/PEPIBTX_LNS/2 на fulfill — **одношаговый score, НЕ finished** | PEPIBTX_LNS (best-of-16) лучший: +13.9% A / +3.0% B над single-LNS; portfolio > shared-main MT. |
| [`mode_matrix_heatmap.md`](mode_matrix_heatmap.md) | Heatmap-конвейер (C++ `out.json["heatmap"]` → PNG) для mode-матрицы 2026-06-04 | Числа матрицы — в `results_mode_campaign.md`; здесь pipeline + раскладка логов + MSEPIBTX·TICK 1.5GB-дамп. |

## Краши (статус)
- ✅ **MSEPIBTX·STEP segfault — ИСПРАВЛЕН** (commit `84a936b2`, порт `skipped_init_`):
  bad_exit=0 во всех 4 режимах × 29 сценариев. Разбор —
  [`results_mode_campaign.md`](results_mode_campaign.md).
- ⚠️ **MSEPIBTX_TICK·TICK·simple-7 → SIGSEGV** (найден 2026-06-22, не исправлен):
  невалидный horizon ломает unmodifiable `Simulator::move`. Follow-up задача
  заведена. Бэктрейс — `bench_results/tick_variants_modes_20260622/`.

## Что за режимы

| Mode | Как работает | Что видит planner |
|------|--------------|-------------------|
| **STEP** | bridge возвращает пустой plan; solver зовётся из executor на step-boundary через async worker, horizon пишется в `staged_actions` side-channel'ом. **kDefaults (production flagship)** | predict_states |
| **SYNC_STEP** | как STEP, но solver зовётся СИНХРОННО в main thread на boundary (без async worker'а) | predict_states |
| **DEFAULT** | bridge выдаёт полный multi-step plan; executor (PRIORITY_TPG) делает `process_new_plan` (MCP + TPG) + per-tick `next_command`; planner в отдельном thread параллельно с executor moves | predict_states (MCP forward) |
| **TICK** | per-tick replan через `next_command_micro_planner` | per-tick |

> Не путать с **SIM_SYNC** (`LORR_SIM_SYNC=1`) — это экспериментальный
> *последовательный loop симулятора* (planner видит РЕАЛЬНЫЕ позиции), живёт в
> unmodifiable-файлах (`src/CompetitionSystem.cpp`, `src/Simulator.cpp`) →
> **на eval-сервере затирается, не shippable**. См. раздел «SIM_SYNC oracle» в
> [`results_step_lns.md`](results_step_lns.md).

## Методология бенча

- Бенч-сервер через `./scripts/run_remote.sh` (rsync → build → run → pull logs).
- **`--delay enable`** на всех прогонах (eval-реалистично; delays по `delayConfig` в JSON).
- `--steps 10000`, planner `EPIBTX(3)` / `MSEPIBTX(3)` (depth=3).
- `--schedulers GREEDY --guidances ENABLE --executors PRIORITY_TPG --combined-mode`.
- **Threading:** simple/tunnel/maze-A/B+room-A/B+rand-A/B/C/D (≤1500 агентов) — `--parallel 16 --threads 1`.
  fulfill (5000-10000 агентов) — `--parallel 1 --threads 32`.
- **Budget:** simple/tunnel — `--plan-budget-ms 1000` (нет config-дефолта).
  maze-A/B+room-A/B+rand-A/B/C/D/fulfill — из конфига сценария (НЕ override'им).
- Метрика — `finished tasks` (= throughput, то что считает eval-скор).
- Парсер верификации — [`scripts/parse_planner_sweep.py`](../../../scripts/parse_planner_sweep.py).

---

## F-edge резервационная модель EPIBTX — параметризация + lookahead (2026-06-25, todo/11)

Ресёрч: КАКИЕ из 6 directed-рёбер F-хода (A→B) реально стоит резервировать. Рейнейм
`forward_edges6`→`forward_edges`. Маска `f_edge_mask` (config, env `LORR_EPIBTX_F_EDGE_MASK`,
default 63=все) **запекается в построение `Graph::forward_edges`** (graph.cpp: немаскированные
рёбра занулены → hot-path их пропускает; чтение остаётся быстрым, симметрия авто). Биты:
0=A→B(ход), 1=B→A(swap), 2/3=перп-въезд в A (origin), 4/5=перп-выезд из B (dest).

### Свип маски (Σ finished, vs mask=63 = текущая модель)

| режим / карты | m1 ход | m3 +swap | **m15** (перп-A, drop перп-B) | **m51** (перп-B, drop перп-A) | m63 все |
|---|--:|--:|--:|--:|--:|
| малые SYNC_STEP p64 | −95% | −19% | **+12.9%** | **+12.9%** | baseline |
| малые ФЛАГМАН CONFIG/STEP | — | — | +12.1% | **+13.1%** | baseline |
| fulfill-A SYNC_STEP | — | +4.4% | **+13.9%** | +12.2% | 14700 |
| fulfill-B SYNC_STEP | — | −4.2% | +7.3% | +7.6% | 25041 |
| fulfill-A ФЛАГМАН CONFIG | — | — | +2.0% | **+2.8%** | 19524 |
| fulfill-B ФЛАГМАН CONFIG | — | — | +0.9% | **+1.1%** | 29763 |

**Вердикт: РАБОТАЕТ (вин на малых, скромный плюс на fulfill).** Текущая модель (все 6) ПЕРЕ-резервирует.
- `swap` [1] КРИТИЧЕН: без него (m1) head-on дедлоки, −95%.
- Держать ОБА перп-набора (m63) over-constrain'ит flow; убрать ОДИН (m15 или m51) → **+12-13% малые**.
- Совсем без перп (m3) теряет защиту от clip → −19% малые.
- **m51 (drop перп-въезд-A [2,3]) стабильно чуть лучше m15** в флагман-CONFIG → рекомендация default 63→51.
- Почему: перп-рёбра дублируют executor-валидацию континуальных clip'ов; в дискретном планинге пара
  перп over-constrain'ит. Одного набора достаточно (m51 = follow-through на origin A).
- fulfill-плюс скромнее в флагман-STEP (+2-3%, у носа шума fulfill 1-3%), но НЕ отрицательный; крупный
  +14% был SYNC_STEP-специфичен (флагман на fulfill — STEP, сам сильнее SYNC).

### Depth+1 lookahead (config `reserve_lookahead`, env `LORR_EPIBTX_RESERVE_LOOKAHEAD`)

Действие держит вершину ещё на d+1 (force-or-skip, не самоконфликтует при WAIT). Default 0.

| | mask=63 | mask=15 | mask=51 |
|---|--:|--:|--:|
| lookahead 1 vs 0 (малые ФЛАГМАН) | −9.3% | −10.9% | −11.2% |

**Вердикт: НЕГАТИВ −10%.** Работает (не падает), но over-constrain'ит — ровно как предсказывала Часть 1
(меньше резерва = лучше, больше = хуже). Адресует delay, но вред flow > польза. Default-off / откинуть.

### Команды
- `run_remote.sh bench --scenario simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --parallel 64 --threads 1 --steps 10000 --env-sweep LORR_EPIBTX_F_EDGE_MASK=1,3,15,51,63` (+ `LORR_EPIBTX_RESERVE_LOOKAHEAD=0,1`)
- fulfill: `--scenario fulfill-A fulfill-B --parallel 4 --threads 16 --env-sweep LORR_EPIBTX_F_EDGE_MASK=15,51,63` (± `LORR_PLANNER_MODE=SYNC_STEP`)

### Финер-свип (одиночные перп-рёбра, малые ФЛАГМАН CONFIG, Σ vs m63=59550)
| m15 пара[2,3] | m51 пара[4,5] | m7 [2] | m11 [3] | m19 [4] | m35 [5] |
|--:|--:|--:|--:|--:|--:|
| **+12.7%** | **+12.8%** | −5.4% | −11.8% | −5.2% | −7.8% |

**Одиночное перп-ребро ХУЖЕ baseline** (−5÷−12%): асимметрия (блокируем лишь одно перп-направление)
ломает защиту от clip. **Оптимум — симметричная ПАРА** (m15≈m51, +12.7-12.8%). Итог: держать
move+swap+ОДНУ полную перп-пару. m51≈m15 (тай); рекомендация default 63→51 (в флагман-CONFIG чуть стабильнее).

## Reservation function unify + depth-mask (2026-06-25, todo/12, planning-4)

Продолжение F-edge (todo/11). Две части: (1) рефактор 6 mode-0 сайтов резервации в
единый `for_each_op_reservation` (детали — [`epibtx/reservation_function.md`](epibtx/reservation_function.md));
(2) новая ось — **depth-зависимая** F-edge маска.

**Рефактор byte-identical:** система НЕ детерминирована run-to-run (budget-bound `solve`
+ timing-зависимый scheduler: два прогона ОДНОГО кода на simple+tunel разошлись на 20/21
сценариев, simple-1 1-агент 72↔73). Критерий — агрегат. EPIBTX DEFAULT p1×t1: branch
Σ(s+t)=4961 vs parent 4972 = **−0.22%** (≪ 2% шум parent-vs-parent), mixed-sign, rc=0,
0 крашей. + доказательство по построению.

**Depth-mask:** на `depth >= f_edge_deep_from` к рёбрам применяется `& f_edge_deep_mask`.
Свип `from∈{1,2}`×`mask∈{0,2,3,63}` (флагман STEP, p64×t1, 10k):

| вариант (на depth≥from) | tunnel | maze-A/B+room-A/B+rand-A/B/C/D Σ | вывод |
|---|--:|--:|---|
| mask 0/2 (дроп move-ребра 0) | 34-509 | −15÷37% | **move(0)+swap(1) критичны на ВСЕХ глубинах** |
| from=1 mask=3 (дроп перп-выезд d1+d2) | 1819 | +1.8% | шумнее |
| **from=2 mask=3 (дроп перп-выезд только d2)** | 1716 | **+4.4%** | maze-A/B+room-A/B+rand-A/B/C/D вверх, tunnel вниз |
| mask=63 (no-op baseline) | 4076 | — | — |

**Map-зависимость (from=2, mask=3):** перп-выезд B (биты 4,5) на глубине 2 over-constrain'ит
ОТКРЫТЫЕ карты, но нужен УЗКИМ (clip-защита):

| карты | mode | Δ (3-run) | гейт |
|---|---|--:|---|
| **random** (rand-A/B/C/D) | STEP | **+4.4% / +4.5% / +3.2%** (медиана +4.4%) | ✅ ON |
| random | SYNC_STEP | **+3.0%** | ✅ ON |
| tunnel | STEP | **−59%** | ❌ gated out |
| room | STEP | −2÷10% | ❌ gated out |
| maze | STEP | +2÷45% (шумный, maze-B скачет) | ❌ gated out |
| simple | STEP | ~0% | — |
| fulfill-A/B (warehouse) | STEP | **−0.6 / −0.9%** | ❌ gated out |

**НЕ шипается (решение юзера 2026-06-25):** map-зависимый +4.5% только на RANDOM требовал бы
map-гейта (`random_only`), который **убран по запросу** — без него depth-mask на дефолте опасна
(tunnel −59%). Оставлен **default-off research-рычаг** `f_edge_deep_from`/`f_edge_deep_mask` (env,
deep_from=MAX → байт-в-байт), компилируемый дефолт НЕ меняется. Знание сохранено: глубокий
перп-выезд B over-constrain'ит открытые карты, но **move-edge(0)+swap(1) критичны на любой глубине**
(дроп → −15÷37%), узким/структурным (tunnel/room/warehouse) перп-выезд НУЖЕН. `lookahead` (todo/11)
остаётся −10%. Главный результат итерации — **рефактор** (единое параметризуемое место `for_each_op_reservation`).

## EPIBTX vs EPIBTX_LNS + резервация (mask 63→51), 2026-06-25

Сравнение планеров EPIBTX (plain) vs EPIBTX_LNS и эффект смены резервационной модели
(`f_edge_mask 63→51`). Sched TOPK_HUNGARIAN_GREEDY, exec PRIORITY_TPG, guid CONFIG(ENABLE),
mode STEP, 10k тиков, real delay. (Малые — p64×t1, fulfill — p4×t16. Per-action таблица резервации.)

### A. EPIBTX vs EPIBTX_LNS (текущая резервация mask=51)

| карты | EPIBTX | EPIBTX_LNS | Δ |
|---|--:|--:|--:|
| simple Σ | 798 | 1003 | +25.7% |
| tunnel Σ | 4117 | 4924 | +19.6% |
| maze-A/B+room-A/B+rand-A/B/C/D Σ | 61553 | 73173 | +18.9% |
| **малые ALL** | **66468** | **79100** | **+19.0%** |
| fulfill-A | 19732 | 22853 | +15.8% |
| fulfill-B | 30185 | 34908 | +15.6% |

**EPIBTX_LNS стабильно +15÷19%** над plain EPIBTX. Причина: LNS выжигает весь plan-budget на
destroy/repair и дотягивает решение; plain EPIBTX сходится рано и бюджет не тратит. **Цена — wall-clock
~×10** (budget-bound каждый planning-call): EPIBTX_LNS на 10k тиков ~1000s/ячейка малые, fulfill-A ~30 мин.

### B. Резервация ДО (mask 63) → ПОСЛЕ (mask 51) — прямое A/B на одном коде

| | EPIBTX | EPIBTX_LNS |
|---|---|---|
| малые Σ (STEP) | 59810 → **67631 (+13.1%)** | ~68225 (records, inh1) → 79100 (не чистое A/B) |
| fulfill-A | 19564 → 19732 (+0.9%) | 21872 → 22853 (+4.5%) |
| fulfill-B | 29756 → 30185 (+1.4%) | 34668 → 34908 (+0.7%) |

Смена резервации (`mask 63→51`, убрана перп-пара въезда в A) — **крупный плюс на малых** (EPIBTX +13%),
**скромный на fulfill** (+0.7÷4.5%, у носа шума fulfill 1-3%). «До»-числа fulfill совпали с историческими
records (LNS-B 34668≈34546/34789, LNS-A 21872≈21419) → records были mask=63 era.

### Вывод / submission

Флагман-дефолт переключён `planner.type EPIBTX → EPIBTX_LNS` (config.hpp, commit `a7dc968a`) для теста
в eval — +15÷19% на дефолтном бюджете. ⚠ LNS budget-bound → риск на крупнейших eval-картах под жёстким
лимитом времени (причина прошлого отката на plain 2026-06-24). Откат: `type=EPIBTX` / `=PEPIBTX_LNS`.
Резервация: `f_edge_mask=51` + per-action материализованная таблица (byte-identical). Эксперимент
«F резервирует и клетку A» — негатив −17% (откатан, см. epibtx/reservation_function.md).

_(Сырые json затёрты последующими прогонами; числа выше — из распарсенных out_*.json, продублированы в
[`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md).)_

## EPIBTX_ASTAR — A*-перебор кандидатов В рекурсии + persistent warm-start (2026-06-26, planning-8)

EPIBTX_ASTAR = флагман EPIBTX (рекурсия `build_impl` под копирку), но кандидат-операции
рекурсия берёт не из статического пула `robot_desires[r]`, а ранжируя их на лету (видя
live `used_pos/used_edge`) через виртуальный хук `build_candidates`. Полный разбор —
[`epibtx_astar.md`](epibtx_astar.md).

**Команды** (rand-C, STEP, `--steps {2000,10000} --parallel 1 --threads 12`,
`LORR_EPIBTX_ASTAR_RANK={0,1,2}` режим ранжирования):
```
python3 scripts/benchmark.py --scenarios rand-C --planners EPIBTX_ASTAR --steps 10000 --parallel 1 --threads 12 --build-jobs 12
```

**Главная находка — разрыв был в persistent warm-start, НЕ в ранжировании.** Свежий
инстанс каждый тик (как было) → нет `op_inherit` plan-inertia флагмана → 53% @10k.
Добавлен `epibtx_astar_persistent_round` (owned-инстанс, `set_inherited_seed` +
multi-pass, кэш кандидатов сбрасывается перед каждым solve) → **паритет**.

| | finished @10k | % EPIBTX | примечание |
|---|---|---|---|
| EPIBTX_ASTAR raw-DHM, fresh (старое) | 12975 | 53% | thrashing + нет warm-start |
| EPIBTX flagship (avg 2 run) | **24620** | — | спред 0.69% |
| ASTAR mode 1 conflict-tie (avg 2 run) | **24592** | **99.9%** | default |
| ASTAR mode 2 push-friendly (avg 2 run) | 24582 | 99.8% | |
| ASTAR mode 0 пул-порядок (avg 2 run) | 24382 | 99.0% | спред 2.2% (шумнее) |

**Вердикт: паритет, режимы неразличимы в пределах шума.** Ранжирование кандидатов —
НЕ узкое место; reservation-aware tie-break (1/2) пул не бьёт (и не вредит).
«A* вместо пула» при той же smart_dist-эвристике ≈ no-op (пул И ЕСТЬ smart_dist-A*).
Reservation-awareness могла бы выиграть на budget-лимитированных БОЛЬШИХ картах
(прунинг мёртвых ops экономит recursion budget) — нужен сервер, на rand-C не видно.
Механизм-хук `build_candidates` + персистентный round чистые, переиспользуемые.

## Lazy OperationsMap: per-solve rebuild → iron=0; fix = кэш между solve'ами + FIFO-cap (2026-06-27)

**Контекст.** Сабмит #49 (`1ce04068`) сделал OperationsMap ленивой на огромных
картах (iron OOM-fix: полная таблица [node][op] ~78 ГБ + HM 51 ГБ > 128 ГБ).
`prepare()` строил строки только для нод агентов per-solve. Iron на eval → **0
задач** (на iron не тестилось при сабмите).

**Метод локализации (iron не запускался).** Добавлен `LORR_OPMAP_FORCE_LAZY`
(force lazy на любой карте, default-off) + `LORR_OPMAP_STATS` (счётчик fallback).
A/B на rand-C (EPIBTX, STEP, 10k): `LORR_OPMAP_FORCE_LAZY=0,1`.

| rand-C EPIBTX d3 | finished | solve_avg ms | solve_max ms | wall |
|---|---|---|---|---|
| lazy OFF (full precompute) | 23986 | 19.6 | 36 | 142s |
| lazy ON, **до фикса** | 24419 | 31.7 | **1214** | 180s |
| lazy ON, **после фикса** | 24498 | 20.3 | **45** | 143s |

**Корень.** Лог: `[opmap] prepare source=1500 populated=1500 fallback_hits_total=0`
×3332 — `prepare()` **очищал и перестраивал ВСЕ строки агентов КАЖДЫЙ solve**
(O(agents×ops) аллокаций на boundary), `fallback_hits_total=0` (premise «запрос
только из нод агентов» верна, корректность идеальна). Старый full-precompute делал
это ОДИН раз. На rand-C (1500 агентов, 14749-нодный плотный массив в кэше) это
+62% solve, +27% wall — throughput не страдает. На **iron** (10000 агентов, 8.4M-
нодный разрежённый массив → cache-miss на строку + ~1.5M аллокаций/solve, depth 4)
раздувает plan-время за бюджет 3000ms → worker не успевает → пустые горизонты → 0.

**Фикс** (`operations_map.{hpp,cpp}`). Кэш строк ПЕРЕЖИВАЕТ solve'ы (строки
node→path неизменны): `prepare()` достраивает лишь впервые встреченные ноды (агенты
двигаются на ~1 клетку/solve → почти всё уже в кэше). Память ограничена бюджетом
`LORR_OPMAP_LAZY_BUDGET_MB` (default 8192 = 8 ГБ → ~925k нод на iron, +51 ГБ HM ≪
128 ГБ); при переполнении — FIFO-вытеснение самых старых строк.

**Валидация фикса (оба регима, rand-C proxy):**
- build-кэш (budget 8192, cap не достигается): `populated` растёт 1500→14742 затем
  плато, build перестаёт зваться → solve_avg 31.7→20.3, solve_max 1214→45, wall
  180→143s, throughput в пределах шума. ✅
- FIFO-вытеснение (budget 11 → cap 5140): `populated` упёрся в 4797<cap, fallback=0,
  **краша нет**, finished 24451≈24477 (вытеснение корректно, throughput сохранён;
  медленнее — ожидаемый trade-off крошечного кэша). ✅

**Вердикт.** iron-путь (lazy по threshold + дефолтный бюджет 8 ГБ) использует ровно
эти два механизма → per-solve rebuild устранён, память ограничена → iron должен
вернуться с 0 к baseline. Прямой iron-прогон не делался (по запросу) — нужна
eval/iron-валидация. Депт на бенче rand-C был 3 (`-d 3`), iron=4: при depth 4
старый баг ХУЖЕ (больше ops), фикс помогает сильнее.

### Подтверждение на iron (2026-06-27)

```
./scripts/run_remote.sh --scenarios iron --planners EPIBTX \
  --env-sweep LORR_OPMAP_STATS=1 --steps 10000 --parallel 1 --threads 16 --build-jobs 64
```

| iron EPIBTX d3 STEP 10k | finished | exit | RAM peak | solve_avg/max ms | sched_err |
|---|---|---|---|---|---|
| сабмит #49 (broken lazy) | **0** | — | (OOM/0 на eval) | — | — |
| **после фикса** | **18241** | 0 | **73 ГБ** (74792/193387) | 180 / 492 | 44 |

Лог: `[opmap] ctor lazy=1 nodes=8871037 num_ops=17 depth=3 estimated=19.9GB force=0`
(lazy сам включился по threshold), max `populated=3819919 < cap=3827956`
(FIFO-eviction активно — агенты обошли >3.8M нод), `fallback_hits_total=0` (premise
верна). solve ≪ budget 3000ms → нет обвала. RAM 73ГБ ≪ 128 (старый full-opmap
51ГБ HM + 78ГБ table = OOM). `planner errors=343864` — норм per-tick F-reject churn
на сверхплотном iron (10000 агентов), не падения.

**Вердикт: iron починен (0→18241), OOM устранён.** Прогон на depth 3 (bench
default `-d 3`); сабмит=depth 4 — там per-node-bytes больше, но `cap` так же держит
opmap ≤8ГБ (RAM safe), а старый per-solve-rebuild был ХУЖЕ → фикс помогает сильнее.
Прямой depth-4 iron-прогон не делался.

### Per-robot dense op-paths (убрать глобальную OperationsMap) — НЕГАТИВ (2026-06-27)

Гипотеза (запрос юзера): не держать глобальную таблицу `[node][op]`, а строить пути
плотно per-robot `[r][op]` в `init_smart_dist_dp` (тот же threaded r×op проход),
non-robot запросы — on-the-fly; «по скорости не должно ухудшиться». Реализовано под
флагом `LORR_EPIBTX_LOCAL_OP_PATHS` (default off): EPIBTX строит `local_op_*_[r*ops+op]`,
горячие чтения через `op_*_path(r,op)`; глобальная OperationsMap при флаге ОТКЛЮЧАЕТСЯ
(ctor без аллокаций, геттеры recompute с ring-буфером).

**A/B rand-C (EPIBTX, STEP, 10k, p2×t1):**

| flag | finished | solve_avg ms | solve_max ms | wall |
|---|---|---|---|---|
| OFF (eager таблица, текущее) | 23958 | **18.8** | 32 | **138s** |
| ON (per-robot dense) | 24418 | **30.0** | 44 | **177s** |

Корректность ОК (finished в пределах шума, краша нет, `[opmap] disabled` подтверждён —
двойной работы нет). Но **solve +60%, wall +28%** — РЕГРЕСС по CPU.

**Причина (вывод).** Глобальная таблица не «лишняя»: она **амортизирует** вычисление
путей между solve'ами — eager считает каждый `(node,op)` ОДИН раз за прогон; lazy+cap
(iron-фикс) — один раз на окно посещения узла (агенты возвращаются на недавние узлы →
cache hit). Per-robot стор амортизировать НЕ может: в STEP агенты двигаются, узлы
роботов меняются каждый solve → пересчёт ВСЕХ N×ops путей каждый boundary. На iron то
же: dense-rebuild-всех-N > lazy+cap-reuse. Единственный плюс (−8 ГБ RAM на iron) не
нужен — iron влезает в 73 ГБ. Подход **строго доминируется** текущим гибридом.

**Вердикт: НЕ адоптировать.** Флаг оставлен `default-off` (рабочее поведение байт-в-байт).
Оставляем гибрид eager(малые)/lazy+cap(iron). Урок: на движущихся агентах амортизация
требует node-keying (общая таблица), per-robot keying её ломает.

### OperationsMap-таблица УДАЛЕНА → dense per-robot везде (2026-06-27, финал)

Развязка предыдущих двух секций. Прогнав **iron depth 4** A/B (EPIBTX d4, p1 t16):

| iron d4 | finished | solve_avg | RAM |
|---|---|---|---|
| lazy+cap (старая таблица) | 19203 | 245.6 ms | 71 ГБ |
| **dense per-robot** | **19683** | **208.5 ms** | **58 ГБ** |

dense **обогнал** lazy+cap (solve −15%, RAM −13 ГБ, finished +2.5%). Причина: lazy+cap
читает разрежённый 8.87M-нодный массив (cache-miss на строку) + `prepare` однопоточный
+ eviction-машинерия; dense — плотный `[r][op]` + build **threaded** в `init_smart_dist_dp`.
На малых/средних (simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D, EPIBTX d4 p10 t4) dense throughput-нейтрален
(ALL 70659 vs 70882, в шуме; solve +16% но 1-24мс ≪ бюджета → не влияет).

**Вывод:** глобальная предпосчитанная таблица оправдана только там, где solve упирается
в бюджет — а это практически нигде (малые: огромный slack; iron: dense быстрее). По
решению юзера **таблица удалена полностью**:
- `OperationsMap` → тонкий on-the-fly шим: `get_*_path` считает через `compute_op_paths`
  в thread_local-кольцо (для редких не-робот-запросов: stuck-F prev-узел, MSEPIBTX
  concept-node, прочие планеры);
- EPIBTX держит пути **dense per-robot** (`[r][op]`, build в `init_smart_dist_dp` потоками) — единственный источник на горячем пути;
- удалены: eager-build, lazy+cap+eviction, `prepare_operations_cache`, флаги `LORR_OPMAP_*` / `LORR_EPIBTX_LOCAL_OP_PATHS`.

Компилируется (build ок, simple 8/8 rc=0). **⚠ НЕ проверено: флагман EPIBTX_LNS на
fulfill/iron с dense** (LNS до дедлайна → per-solve build конкурирует с LNS-итерациями;
тестился только плейн EPIBTX). Перед сабмитом прогнать EPIBTX_LNS fulfill+iron.

#### Регресс-чек после удаления OperationsMap (2026-06-27)

`run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners EPIBTX(4) --parallel 10 --threads 4` (10k):

| группа | после удаления | vs maze-A/B+room-A/B+rand-A/B/C/D-baseline (70659) | vs eager/старая таблица (70882) |
|---|---|---|---|
| simple | 814 | +1.4% | −0.6% |
| tunel | 4501 | −1.8% | −3.4% (шум tunnel) |
| maze-A/B+room-A/B+rand-A/B/C/D | 65512 | +0.4% | +0.2% |
| **ALL** | **70827** | **+0.2%** | **−0.1%** |

**Регресса нет** — ALL в пределах шума от обоих baseline. rand-D 5 sched-errors/13226 (scheduler-side,
ортогонально). Удаление глобальной таблицы сохранило throughput на малых/средних.

---

## EPIBTX2 / EPIBTX2_LNS — параметризуемая модель коллизий (2026-06-28, planning-13)

> ⚠️ **СТАТУС: слабый результат, не очень удачно — слабо/никак не улучшает throughput.**
> NOT флагман, default-off, под флагами `LORR_EPIBTX2_*`. PR #12 `[negative]`. Полный стек
> гейтов вытащил из катастрофы в паритет-в-шуме, но это «безопасно ≈ как EPIBTX», не выигрыш;
> остаётся tail-risk. Оставлено как чистый стенд для будущего collision-tolerant executor.
>
> **Итоговая таблица (best per-map config, Δ finished vs EPIBTX, 10k, флагман CONFIG):**
>
> | Карта | EPIBTX | EPIBTX2 (greedy) | EPIBTX_LNS | EPIBTX2_LNS |
> |-------|-------:|-----------------:|-----------:|------------:|
> | simple | 1038 | +0% | 1174 | +0.7% |
> | tunnel | 4803 | −5% | 5548 | −0.1% / −3% |
> | rand | 56057 | ≈0%* | 71877 | ≈−2%* |
> | room | 20118 | −8% | — | ≈+2%* |
> | maze | 12277 | −17% | — | ≈−3%* |
>
> *в пределах шума (1 прогон, высокодисперсные карты). «best» = свой penalty/stuck-порог на
> карту (открытые pen=4; тесные pen=8 + stuck-gate); ЕДИНОЙ конфигурации, бьющей EPIBTX везде,
> НЕТ. Greedy без stuck-gate на тесных картах — катастрофа (maze −88%, room −66%).

**Гипотеза:** разрешить агенту на разрешённых глубинах (depth >= collide_from_depth)
занимать ресурс, занятый другим (count-матрица + телескопич. штраф collide_penalty),
вместо рекурсивного push; depth < K — строгий push (как EPIBTX). Параметры
`LORR_EPIBTX2_*`: COLLIDE_FROM_DEPTH (K), COLLIDE_PENALTY, COLLIDE_EDGES,
COLLIDE_EMIT_SAFE (эмит только строгого префикса [0,K)), COLLIDE_PREFER_FREE (коллизия
как last-resort — только для агентов, что иначе встали бы в WAIT). EPIBTX2_LNS =
EPIBTX_LNS поверх (LNS максимизирует cur_score со штрафом → «оптимизирует коллизии»).

**Чистота реализации:** K=3 (collide off) == EPIBTX (+0.58% within-noise на dense,
1-агентные карты byte-level совпадают). Скорость: EPIBTX2 solve ≈ EPIBTX (малые 0.30 vs
0.28ms; fulfill 232 vs 206ms) — count-матрицы не bottleneck.

**Throughput (finished, vs EPIBTX baseline):**
| карта | EPIBTX | EPIBTX2 naive(pf=0) | EPIBTX2 prefer-free(pf=1) |
|-------|--------|---------------------|---------------------------|
| simple (dense, SYNC_STEP) | 1028 | 335 (−67%) | 986 (**−4%**) |
| tunnel | 4799 | 15 (−99.7%) | 1670 (−65%) |
| fulfill-A (STEP, p4t16) | 20409 | 109 (−99.5%) | 9166 (−55%) |
| fulfill-B | 30578 | 250 (−99.2%) | 27514 (**−10%**) |
K-свип dense SYNC_STEP: K=2 −94%, K=1 −99% (чем больше глубин коллизят — тем хуже).
STEP-режим (юзерский хинт) НЕ спасает: EPIBTX2 prefer-free в STEP тоже −49% на small.

**ВЕРДИКТ: [negative] — коллизии не улучшают throughput НИГДЕ.** Механизм (по данным):
1. EPIBTX-сила = планер разрешает конфликты push-цепочкой → глобально-согласованный план,
   где front-действия взаимно удовлетворимы per-tick TPG-executor'ом. Коллизия = планер НЕ
   пушит → разрешение перекладывается на executor-greedy (per-tick predict_resolve), который
   ХУЖЕ planner-push → стопит больше агентов (wait_share 0.82 при agents_wait_final≈0).
2. MAPF-симулятор ОТВЕРГАЕТ исполненные коллизии → коллизия в исполняемых шагах = чистый
   проигрыш; emit_safe убирает их из эмита, но потеря координации (lookahead на depth>=K)
   остаётся (особенно тесные tunnel −65% даже с prefer-free).
3. Планер НЕ time-bound (fulfill solve 92-206ms << budget ~1000ms+) → гипотеза «коллизии
   экономят время планера на больших картах» опровергнута: экономить нечего.
prefer-free СМЯГЧАЕТ (открытые simple −4%, плотная fulfill-B −10%), но не улучшает.

**Выводы (что НЕ пробовать):** релаксация координации EPIBTX через коллизии вредна под
collision-rejecting симулятором + coordination-dependent TPG-executor. Единственный
теоретический путь к выигрышу — collision-TOLERANT executor (агенты временно делят клетку,
разрешение размазано по тикам) — это отдельный крупный проект, не часть EPIBTX2. Реализация
EPIBTX2/EPIBTX2_LNS остаётся (чистая, параметризуемая, default-off) для таких будущих
экспериментов. EPIBTX2_LNS на fulfill — см. ниже (iter7).

**EPIBTX2_LNS (iter7-8):** fulfill (prefer-free, default penalty) −94.8%/−92.2% — LNS
УСУГУБЛЯЕТ greedy (максимизирует objective ЗА СЧЁТ коллизий при низком штрафе). penalty-свип
simple: =1 −62%, =8 −17%, =50 −16% — высокий штраф deter'ит, но ПЛАТО −16%, паритета с
EPIBTX_LNS НЕ достигает (в count-модели). Итог count-модели: коллизии strictly harmful.

### РЕДИЗАЙН: list-модель + score-gate + journaled multi-strict (2026-06-28, iter19-21)

Юзерский редизайн: хранить СПИСОК агентов на коллизионном слоте (не счётчик) → рекурсия
выталкивает блокеров по id. Новое:
- **score-gate** (`LORR_EPIBTX2_COLLIDE_SCORE_GATE`, def=1): коллизионный op только если
  `(smart_dist(r,0)−smart_dist(r,op))·power > penalty_scaled·|relaxed|`. Без гейта («ставим
  всегда» — точный дизайн юзера) tunnel = **−99.6%** (thundering-herd: вся толпа застрявших,
  очистив строгие слоты, ломится коллайдерами разом → planned_wait 0.36→**0.997** → gridlock).
- **journaled multi-strict** (`build_impl_collide` на in_multi_txn_ транзакции, 4 UndoKind для
  collide-списков): выталкиваем до `multi_max_deps_`=4 строгих блокеров с атомарным откатом
  рекурсивной цепочки. Раньше скип ≥2-strict op → конфаунд «слабого солвера».

**Результаты (10k, p64t1, флагман CONFIG, penalty-свип):**
| config | simple | tunnel |
|--------|-------:|-------:|
| EPIBTX / EPIBTX_LNS baseline | 1035 / 1174 | 4819 / 5548 |
| EPIBTX2 greedy gate=0 | −65% | −99.6% |
| EPIBTX2 greedy gate=1 pen=4 | −1.7% | −14.5% |
| EPIBTX2 greedy multi-strict pen=8 | −4.2% | −11.5% |
| **EPIBTX2_LNS multi-strict pen=4** | **+0.7%** | **−0.1%** (ПАРИТЕТ) |
| EPIBTX2_LNS multi-strict pen=8/12 | −2.3..−2.6% | −3.5..−4.6% |

**Локализация урона (greedy gate=1, по плотности tunnel):** tunnel-4 паритет (−3%), tunnel-8
−55% (wait_share 0.17→0.61), tunnel-12 −99.6% (planned_wait→0.997). Урон density-зависим и
ЧИСТО координационный — solve_ms≈0 у обоих, EPIBTX2 НЕ медленнее (журнал бесплатен).

**Что изменилось vs count-модель:** LNS+multi-strict+pen=4 ДОСТИГ паритета (count-модель —
нет, плато −16%). Конфаунд: greedy `build_impl_collide` — форк без Fix-B backtracking /
bargaining / WAIT_RETRY из `build_impl` → пол −12% даже при исчезающих коллизиях; multi-strict
снял ~4pp, LNS-реоптимизация снимает остаток. **Но потолок = ПАРИТЕТ: коллизии нейтральны
при pen=4, никакого improvement.** Юзерская идея «LNS оптимизирует коллизии прочь» работает
при ВЫСОКОМ penalty — но «прочь» = к нулю коллизий = к EPIBTX_LNS. fulfill — см. ниже.

---

## C1 anneal-tol RANDOM-ONLY поверх uniform-RO — НЕГАТИВ (planning-17, 2026-06-29)
Гипотеза: под uniform-RO плато rand окружено sacrificial-ходами (flat Σ-diff: один шаг −diff,
затем +diff) → малый `anneal_tol` (threshold-accepting) делает escape достижимым → +rand поверх
uniform-RO. Флаг `LORR_EPIBTX_LNS_ANNEAL_TOL_CFG` + `_RANDOM_ONLY` (machinery strict→anneal+restore
УЖЕ в solve():341-398, добавлен config-tol + MapType::RANDOM гейт; default tol=0 → байт-в-байт).

A/B rand p16×t1 10k SYNC_STEP, uniform-RO ВКЛ во всех армах, свип tol∈{0,1,2,4}; finished:
| scenario | tol=0 (base) | tol=1 | tol=2 | tol=4 |
|---|---|---|---|---|
| **rand-A (EVAL)** | **19627** | 18817 (−4.13%) | 19554 (−0.37%) | 19590 (−0.19%) |
| rand-B | 8931 | 8884 | 8941 | 9063 (+1.48%) |
| rand-C | 31774 | 30167 | 26484 (шум) | 32100 (+1.03%) |
| rand-D | 15383 | 15161 | 15410 | 15025 |
| **TOTAL** | **75715** | 73029 (−3.55%) | 70389 (−7.03%) | 75778 (+0.08%) |

**Вердикт: НЕ компаундит.** Ни один tol не бьёт baseline на eval rand-A; лучший total (tol=4)
= +0.08% мёртвый ноль. Корень: best-incumbent restore капит cur_score на strict-оптимуме →
anneal не вернёт выше строгого hill-climb; strict-оптимум под flatten уже в хорошем бассейне
(uniform-RO извлёк sacrificial ещё в seed/строгих свипах). Anneal активировался (op_considered
7899→10231, recursion 772→951 на tol1) но wandering заменил продуктивные строгие свипы → нейтрал/
вред. **Урок: SEARCH/ACCEPTANCE-ось исчерпана для rand под uniform-RO** (объективная ось дала
выигрыш и captured; релаксация поиска не находит лучший бассейн). Флаг default-off на planning-17.
Полный разбор: `loop_ideas/compound_uniform/iter1_results.md`.
## Компаунд/extend uniform-RO на rand — 2 попытки, ОБЕ НЕГАТИВ → rand-ось исчерпана (planning-17/18, 2026-06-29)
После uniform-RO win (PR #15: full-flatten robot_power на RANDOM, eval rand-A +6.3%) — ideas-раунд
(ultracode) на «что компаундит». Два кандидата, оба провалились (within-run vs флагман, rand 10k
SYNC_STEP):
- **C1 anneal-tol RANDOM-ONLY** (PR #16): threshold-accepting поверх uniform-RO, tol∈{0,1,2,4}.
  Ни один не бьёт baseline на eval rand-A (best total tol=4 +0.08%). Корень: best-incumbent restore
  капит cur_score на strict-оптимуме → anneal не находит лучший бассейн. **SEARCH-ось мертва.**
- **stuck-flatten** (PR #17): поднять power застрявших хвостов (consec_wait>=thr) до 1.0,
  thr∈{20,50,100}. Все нейтральны (±0.4%; uniform-RO в том же прогоне +6.15%). **Корень: таргетит
  не ту сторону** — поднимает вес ЖЕРТВ, но БЛОКЕР (near-goal, прогрессирует) остаётся high-вес →
  его WAIT дорогой → sacrificial отвергнут. **Анлок требует СНИЗИТЬ вес БЛОКЕРА = полный uniform.**

**ВЫВОД: full-uniform-RO = ЕДИНСТВЕННЫЙ rand-рычаг.** Objective-selective (floor/stuck) не анлочит;
снижение веса блокера ≈ uniform (sacrificial→вредит maze/room→random-only); search не находит
лучший бассейн. **rand тщательно картирован — не пробовать новые rand-варианты.** Разбор:
`loop_ideas/compound_uniform/{iter1,iter2}_results.md`. (Negative-knob A/B — baseline флагмана не
меняют, отдельные BENCHMARK_BASELINES-строки не заводил; флагман/uniform-RO строки уже есть.)
## 2026-06-29 — tick-резервация baseline (planning-14, EPIBTX_TICK[_LNS])

Команда: `run_remote.sh --scenario dense --planners EPIBTX EPIBTX_LNS EPIBTX_TICK
EPIBTX_TICK_LNS --epibt-depth 3 --steps 10000 --parallel 64 --threads 1` (SYNC_STEP
dense-дефолт, CONFIG sched/exec/guid, 1 прогон).

| group | EPIBTX | EPIBTX_LNS | EPIBTX_TICK | EPIBTX_TICK_LNS |
|---|--:|--:|--:|--:|
| simple | 992 | **1143** | 846 | 1105 |
| tunnel | 4707 | **5294** | 2506 | 5175 |
| maze | 11504 | **13651** | 7073 | 10699 |
| room | **20197** | 18901 | 19792 | 17453 |
| rand | 57401 | **71169** | 46406 | 39290 |
| **Σ** | 94801 | **110158** | 76623 | 73722 |

Вердикт: fixed-tick **−19% (TICK vs EPIBTX) / −33% (TICK_LNS vs EPIBTX_LNS)**. Не
окупается на dense total из-за over-reservation на открытом rand (−45%); tick
конкурентен только на tunnel-bottleneck (TICK_LNS −2% vs LNS). LNS на tick даёт
−3.8% (вредит). Корневой фикс по пути: EPIBTX_TICK_LNS отсутствовал в
`planner_is_epibt_family()` gate → давал 0 finished. Дальше: STEP-mode + param-wait
(EPIBTX3) тесты; при провале tick — pivot EPIBTX3 на улучшение step-EPIBTX.
## 2026-06-29 — ✅ obj_uniform_power RANDOM-ONLY (planning-15): EPIBTX_LNS +4.86% dense

Новый флаг `LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY` (default-off). Корень (iter4): rand-плато
= sacrificial-lock — consider() отвергает tail-unblocking ходы (robot_power exp3 → tail-вес
~0.001 → sacrificial score-негатив). obj_uniform_power (вес=1) лечит это (rand +5-8%), но на
тесных maze/room sacrificial вреден (−14..−16%); существующий гейт {SIMPLE,RANDOM,ROOM,MAZE}
включал вредные карты → net −0.9% → default-off. RANDOM-only гейт изолирует rand-выигрыш.

EPIBTX_LNS, dense d3 10k p64×t1 SYNC_STEP, within-run A/B, 2 прогона:
| | run#1 | run#2 | avg |
|---|--:|--:|--:|
| **TOTAL** | +3.73% | +5.98% | **+4.86%** |
| rand | +5.01% | +8.33% | **+6.67%** |

Вердикт: **РЕАЛЬНЫЙ выигрыш вне шума** (оба прогона >> 1.5% floor). rand — изолированный
gated-эффект; не-rand gated out (их дельты шум). Первый вне-шума планерный выигрыш над флагманом
за сессию. default-off, reversible, флагман байт-в-байт. EPIBTX base — тест идёт.

## 2026-06-29 — ❌ PEPIBTX кластеры (planning-24): −9…−75% на fulfill, НЕ окупается

Новый `PlannerType::PEPIBTX` (default-off) — параллельный plain EPIBTX через cap-bounded
кластеризацию агентов: footprint-overlap union-find (вершины+рёбра) → spatial cap-split на
чанки ≤ `LORR_PEPIBTX_CLUSTER_MAX_AGENTS`, per-cluster `EPIBTX::solve()` в потоках,
cross-cluster маскирование + серийная reconciliation (гарантия дизъюнктности pos+edge),
`suppress_xtick_epilogue_` против гонок по process-wide singleton'ам. ≤1 кластера → обычный
`solve()`. Подключён в `planner_is_epibt_family`/`async_step_lns_enabled_here`/диспатч/фабрики.

EPIBTX(3) STEP, depth=3, 10000 тиков, реальный pDelay, p4×t16, sched/exec/guid = CONFIG.
`--planners EPIBTX PEPIBTX --env-sweep LORR_PEPIBTX_CLUSTER_MAX_AGENTS=100,200,400`.

| scenario | EPIBTX single | cap100 | cap200 | cap400 |
|---|--:|--:|--:|--:|
| fulfill-A | **20471** (σ1.2%) | 5142 (−74.9%) | 7459 (−63.6%) | 9616 (−53.0%) |
| fulfill-B | **30472** (σ0.3%) | 18187 (−40.3%) | 25090 (−17.7%) | 27597 (−9.4%) |

Вердикт: **НЕ окупается, регресс вне шума на обеих картах.** EPIBTX 3-прогона разошлись
0.3-1.2% → дельты PEPIBTX (−9…−75%) далеко за шумом. Монотонно по cap (больше cap → меньше
регресс; cap→N = деградация в single baseline). **КОРРЕКТНОСТЬ подтверждена** (нет
краша/Invalid Actions, plannerErr/pos-miss не выше EPIBTX — STEP-артефакт predict-vs-actual у
обоих, не PEPIBTX-баг; масштабная диагностика: wait_final 6.9% vs 1.2%, motion_ratio 0.49 vs
0.64, moving 6101 vs 6878). ПРИЧИНА по данным: на плотном warehouse весь агент-сет ≈ ОДИН
конфликт-компонент; cap-split рвёт глобальные cross-cluster push-chains (которыми EPIBTX
разруливает затор), маскирование топит граничных агентов в WAIT. Кластер локально лёгкий
(op_accept 0.67 vs 0.11, solve_ms 79 vs 137), но координация потеряна → throughput падает.
Совпадает с приором линзы C: ниша cluster-decomp — средняя плотность + budget-bound, НЕ
fulfill/iron/tunnel. default-off, reversible, флагман EPIBTX/EPIBTX_LNS байт-в-байт.
**Дальше:** Phase 1 (кластеры) закрыта негативом; кооперативный shared-state MT (`solve_mt`
на plain EPIBTX, Phase 2 / рекомендация #1 SUMMARY) — отдельная ветка, не страдает от потери
глобальной координации (улучшает ОДНО общее состояние, а не делит). Архив
`bench_results/pepibtx_cluster_10k_20260629/`.
## 2026-06-29 — ⚠ PEPIBTX2 кооперативный shared-state MT (planning-25): +16-17% над plain, ≈ EPIBTX_LNS, region-div негатив

Фаза 2 (после Фазы 1 кластеров-негатива): `PlannerType::PEPIBTX2` (default-off) переиспользует
MT-машинерию `PEPIBTX_LNS2` (master plain `EPIBTX::solve()` + K=16 воркеров улучшают ОДНО общее
состояние push-chain'ом: ChainOverlay copy-on-touch / CAS-claim / validated commit под mutex),
+ `set_mt_mode(plain_base, region_diversity)`: plain K≤1 fallback + **региональная диверсификация
воркеров** (env `LORR_PEPIBTX2_REGION_DIVERSITY`, default on) — воркер стартует цепочки из своей
пространственной полосы (sort по pos → K чанков). `div0` ≡ существующий PEPIBTX_LNS2.

STEP, depth=3, 10000 тиков, p4×t16, реальный pDelay, sched/exec/guid=CONFIG. EPIBTX/EPIBTX_LNS ×2=шум.

| | EPIBTX plain | EPIBTX_LNS | PEPIBTX2 div0 | PEPIBTX2 div1 |
|---|--:|--:|--:|--:|
| fulfill-A | 20484 (σ0.3%) | 23639 (σ0.5%) | **24010** | 23789 |
| fulfill-B | 30496 (σ0.2%) | 35664 (σ0.02%) | 35581 | 35607 |

PEPIBTX2 div0: vs plain **A +17.2% / B +16.7%**; vs EPIBTX_LNS A +1.6% / B −0.2% (в шуме);
region-div div1 vs div0 A −0.9% / B +0.1%.

Вердикт: **смешанный.** ✅ Кооперативный shared-state MT над plain EPIBTX baseline ДОКАЗАН
(+16-17% над plain на обеих) — противоположность Фазе 1 (кластеры −53/−75%): кооперация над ОДНИМ
состоянием не теряет глобальную координацию, в отличие от деления задачи. ⚠ НО PEPIBTX2 ≈
EPIBTX_LNS (в шуме) — 16-поточный кооперативный MT и 1-поточный LNS сходятся к ОДНОМУ потолку
throughput на fulfill (budget-bound + LNS-качество solution); параллелизм не поднимает потолок →
НЕ submission-апгрейд над EPIBTX_LNS (div0 ≡ PEPIBTX_LNS2 → подтверждает, что существующий MT уже
≈ LNS). ❌ region-diversity (рекомендация SUMMARY #1) — НЕГАТИВ: MT-диагностика fulfill-A показала
больше итераций/accept'ов у div1 (286k→327k, меньше claim-contention) НО ниже committed_delta
(2.04M→2.02M) и finished → воркеры в полосах churn'ят на ЛОКАЛЬНЫХ ходах меньшей ценности, упуская
cross-region улучшения; commit-конфликты НЕ были бутылочным горлом (accept-rate 82-88% уже при
random). default-off, флагман EPIBTX/EPIBTX_LNS/PEPIBTX_LNS2 байт-в-байт. **Выводы:** кооперативный
MT — правильная архитектура (бьёт plain, не регрессирует как кластеры), но на fulfill упирается в
тот же budget/quality-потолок, что single-thread LNS → не превосходит его. Region-div вычёркиваем.
Ниша MT>LNS — вероятно очень большие N / iron, где single-thread LNS не успевает свипнуть (отд. тест).
Архив `bench_results/pepibtx2_shared_mt_10k_20260629/`.

## 2026-06-29 — ⚠ PEPIBTX редизайн: MT-постройка раундами + MT-LNS (planning-26): ≈ EPIBTX_LNS (паритет)

Редизайн PEPIBTX/PEPIBTX_LNS (ветка `planning-26`): убрана однопоточная master-постройка
`EPIBTX::solve()`; план строится K воркерами кооперативно раундами по priority-order
(feasibility-accept push-chains, как `EPIBTX::build_impl`), затем PEPIBTX_LNS добивает
MT-LNS до end_time. PEPIBTX = только постройка (`do_lns_phase=false`), PEPIBTX_LNS =
постройка + LNS. Удалены мёртвые кластеры (Фаза 1) и decomp PEPIBTX_LNS; PEPIBTX2→PEPIBTX,
PEPIBTX_LNS2→PEPIBTX_LNS (движок-класс `PEPIBTX_LNS2` оставлен). default-off (отд. типы),
флагман EPIBTX/EPIBTX_LNS байт-в-байт. dense p16×t4, 10k, реальный pDelay.

**Два бага найдены по данным (bench-driven):**
1. **consider-gate рушил постройку** (`run_chain` переиспользовался с `score_delta>=0`):
   tunnels −99% (EPIBTX 480→PEPIBTX 0). Sacrificial/neutral push-цепочки (агент отступает,
   чтобы протолкнуть колонну через узкий проход) запрещены гейтом → агенты стоят в WAIT
   (ровно [project_epibtx_score_gate]). **Фикс:** в фазе постройки feasibility-accept (первый
   достижимый op, без consider). → tunnel PEPIBTX 0→205, но rand −60%.
2. **Постройка-до-сходимости (32 раунда) голодала LNS на rand:** feasibility-accept на
   открытых картах осциллирует → десятки раундов → съедает бюджет → LNS-фаза (ниша rand,
   ~29k→~72k) ничего не получает (PEPIBTX_LNS rand ≈ construct-only). **Фикс:** cap 4
   раунда (≈ 1 main-pass + retry у EPIBTX) → постройка быстрая, бюджет уходит в LNS.

**dense PEPIBTX_LNS vs EPIBTX_LNS (cap=4), baseline = зафиксированный EPIBTX/EPIBTX_LNS
(тот же binary, p16×t4×64ядра — без oversubscribe → per-cell честно):**

| класс | EPIBTX_LNS | PEPIBTX_LNS | Δ% |
|---|--:|--:|--:|
| simple | 1198 | **1240** | +3.5 |
| tunnel | 5541 | 5300 | −4.3 |
| maze | 12549 | **12628** | +0.6 |
| room | 18927 | 16204 | **−14.4** (слабое место, вне room-шума ±5%) |
| rand | 67236 | **70206** | +4.4 |
| **TOTAL** | **105451** | **105578** | **+0.1** (паритет) |

Прогрессия фиксов на TOTAL vsELNS: **−40.9%** (consider-gate баг) → −16.5% (feasibility,
32 раунда) → **+0.1%** (cap4). PEPIBTX construct-only (без LNS) = −53% vs EPIBTX (слабая база,
не submission-цель). Краш maze-400 PEPIBTX_LNS (1 прогон, wall=0.040s) — **транзиентный**
init-краш `Map::load_from_lorr_grid` (та же карта OK у 3/4 планеров; не повторился), не баг.

**fulfill (p4×t16, all-4, within-run A/B):**

| scen | EPIBTX_LNS | PEPIBTX_LNS | Δ% |
|---|--:|--:|--:|
| fulfill-A | 23855 | 21855 | **−8.4%** |
| fulfill-B | 35666 | 35403 | −0.7% (паритет) |
| Σ | 59521 | 57258 | **−3.8%** |

**Вердикт: НЕГАТИВ (паритет на dense, регресс на fulfill).** Acceptance «PEPIBTX_LNS ≥
EPIBTX_LNS вне шума на dense» НЕ достигнут — dense +0.1% (паритет), fulfill Σ −3.8%
(fulfill-A −8.4%). Регресс концентрируется на САМЫХ ПЛОТНЫХ картах (dense-room −14.4%,
fulfill-A −8.4%) — там, где качество координированной постройки критично. **Ключевая
находка (Task 1 предвидел):** распараллеливание постройки (удаление однопоточного
`EPIBTX::solve()` master, как требовала спека) НЕ окупается — MT feasibility-постройка
(4 раунда) КАЧЕСТВЕННО хуже однопоточного `EPIBTX::solve()` (multi-pass + wait_retry +
prepass) на плотном warehouse. Прямое доказательство: phase2 `PEPIBTX2` (master
`EPIBTX::solve()` + MT воркеры) давал fulfill-A **+1.6%** vs LNS, мой MT-construct −8.4%.
MT-редизайн КОРРЕКТЕН (нет краша, матчит флагман на dense/открытых картах), но архитектурно
single-thread master + MT-LNS (phase2) ≥ full-MT (этот редизайн). **Выводы для дальнейшего:**
(1) не распараллеливать ПОСТРОЙКУ EPIBTX — single-thread `EPIBTX::solve()` master лучше на
плотном; (2) round-cap — компромисс rand↔dense (4 спасает rand, но мало для room/fulfill-A);
(3) объектив LNS сепарабелен/геймабелен — отдельная задача `todo/12_lns_objective_metric.md`.
Архивы: `bench_results/pepibtx_dense_cap4_20260629/`, `bench_results/pepibtx_fulfill_cap4_20260629/`,
сырьё бага `bench_results/pepibtx_dense_run1_broken_20260629/`.

## 2026-07-02 — PRIORITY_FIELD=PROGRAM: перекрёстки туннелей ×10 на fulfill (planning-27) ✅

Команды (×2 прогона, идентичные):
```
./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners "EPIBTX(3)" \
    --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE \
    --priority-fields DISABLE PROGRAM --steps 10000 --parallel 4 --threads 16 --build-jobs 64
```
Конфиг: EPIBTX d3, TOPK(BACKGROUND), exec CONFIG, GG ENABLE, delay real, budget 5000ms.

Фича: `PriorityField` — per-cell множители приоритета агентов (отдельная от GG структура,
режимы DISABLE/ENABLE/FILE/PROGRAM = зеркало `--guidances`; env `LORR_PRIORITY_FIELD`).
PROGRAM-построитель (WAREHOUSE): перекрёсток = все 4 ортогональных соседа свободны и ≥3
диагоналей — стены (пересечение туннеля ширины 1 с проходом ширины 1; на fulfill-карте
1860 клеток), множитель 10. Применение: `robot_power[r] *= field[pos]` в
`recompute_order_and_power` ПОСЛЕ всех power-модификаторов → агент на перекрёстке строится
раньше «паровозика», его поворот выигрывает захват ресурсов (гипотеза todo/20: раньше его
выталкивало мимо поворота и он ходил кругами).

| scen | DISABLE r1/r2 (mean) | PROGRAM r1/r2 (mean) | Δ mean |
|---|--|--|--:|
| fulfill-A | 20370/20349 (**20360**) | 22883/23046 (**22964**) | **+12.80%** |
| fulfill-B | 30469/30552 (**30510**) | 32865/32929 (**32897**) | **+7.82%** |

**Вердикт: РЕАЛЬНЫЙ выигрыш далеко вне шума** (разброс прогонов ≤0.71%, шум fulfill 1-3%).
Первая же программная разметка без тюнинга; открытые ручки: множитель (свип 3/10/30),
условие «только сворачивающим», другие карты (iron — коридорный), ручная докраска в
editor.html (слой "agent priority"). default DISABLE → флагман байт-в-байт; в сабмит
включать через `LORR_PRIORITY_FIELD=PROGRAM` (или ENABLE + нарисованный файл).
Сырьё: `bench_results/2026-07-02_priority_field_fulfill/` (run1/run2 CSV+log).

## 2026-07-03 — PEPIBTX_ALNS: потоки перестают крутиться вхолостую (planning-33) ✅

Команды (×3 прогона, идентичные; r3 — с skip-optimal фильтром replace):
```
./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners "PEPIBTX_LNS(3)" \
    --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE \
    --steps 10000 --parallel 4 --threads 16 --build-jobs 64 \
    --env-sweep LORR_PEPIBTX_ALNS=0,1 --env-sweep LORR_PEPIBTX_LNS2_STATS=1
```

Гипотеза (mt_alns_plan.md): MT-LNS фаза PEPIBTX_LNS жгла 16 воркеров на 99.7%
noop-коммитов (uniform-random re-place на качественной ST-базе). ALNS-режим
(`LORR_PEPIBTX_ALNS=1`, default-off): 5 destroy-операторов (replace/gap-target/
stuck-chain/hotspot/cluster), roulette по адаптивным весам (накопленный ratio
«закоммиченная дельта / время оператора», warm-up 32, eps-greedy 10%), совместный
multi-order repair наборов с push-chain'ами (V=3 порядков вставки, replay лучшего),
лестница acceptance-температур, followup-каскад.

| scen | base mean (r1/r2/r3) | ALNS mean (r1/r2/r3) | Δ mean | Δ пары |
|---|---|---|--:|--:|
| fulfill-A | 23554 (23331/23832/23498) | **23995** (24252/24190/23542) | **+1.87%** | +3.95/+1.50/+0.19% |
| fulfill-B | 35297 (35292/35363/35235) | **35927** (35975/35969/35837) | **+1.79%** | +1.94/+1.71/+1.71% |

**Вердикт: реальный плюс.** B консистентен во всех парах (вне разброса base
0.2-0.4%); A всегда положителен, амплитуда тонет в межранном шуме (~2%, r3 —
медленная фаза сервера: construct +15% → LNS-итерации −22% у обеих ячеек).
vs флагман EPIBTX_LNS: +2.8% (A) / +0.7% (B).

Механика по метрикам (главное — noop-диагноз подтверждён и вылечен):
- `mt_committed_delta_avg` +45% (A) / +28% (B); `mt_commit_noop_share` 0.997→0.970;
- gap-target + cluster = ~90% дельты; stuck/hot задушены адаптацией до 3-4% попыток;
- skip-optimal фильтр replace (r3): wrote_rate ×2, delta/attempt ×1.7;
- `mt_stale_aborts` не выросли (4.3→4.0) — конкуренция потоков под контролем.

Смоук с `LORR_PEPIBTX_LNS2_VERIFY=1` отловил два бага до бенча: REJECTED-дыра
build_set_variant (infeasible коммиты на ~2.5% boundary; фикс: WAIT-fallback
только после FAILED; после — 0 mismatch) и вырождение бинарного EMA-reward в
uniform (все веса на floor; замена на delta/time ratio).

Открыто: малые карты с MT (threads>1) не проверены — стандартный протокол p64 t1
выключает MT (K≤1 → single-thread fallback), а eval даёт всем картам 30+ ядер;
нужен отдельный прогон dense с threads>1 до сабмит-решения. Сырьё и per-operator
таблицы: bench_results/2026-07-03_pepibtx_alns/README.md.

### Дополнение (2026-07-03 вечер): dense-крах ALNS диагностирован и вылечен

Dense p16 t4 с ALNS: Σ −1.08%, tunnel −30.2%, simple −13.2% при rand +2.25%.
Метрики показали: на simple/tunnel сотни тысяч пустых попыток (wrote_rate≈0), а
редкие score-положительные коммиты set-repair глушили поток — WAIT-fallback
сажал соседей движущегося паровозика в WAIT (sacrificial-lock, аналог
consider-gate tunnels −99%). Фикс `LORR_PEPIBTX_ALNS_NO_NEW_WAIT` (default ON):
двигавшийся агент не может быть посажен в WAIT fallback'ом. Контр-эксперимент
tunnel: без запрета −23.5%, с запретом +1.25% vs ALNS-off.

Итог с фиксом (1-run, vs same-build ALNS-off): dense Σ **+1.49%** (simple +3.0 /
tunnel +2.6 / maze +0.9 / room −1.0 / rand +2.3), fulfill-A **+1.41%**,
fulfill-B **+0.94%** — плюс на всех группах без map-гейтов. До сабмит-статуса:
iron/orz чек + подтверждающий второй прогон.

## 2026-07-03 — PRIORITY_FIELD тюнинг: вес перекрёстков, классы клеток, AgentPriority decay (planning-34) [в процессе]

Продолжение planning-27 (перекрёстки ×10 → A +12.8%/B +7.8%). Конфиг всех прогонов
идентичен planning-27: EPIBTX d3, TOPK_HUNGARIAN_GREEDY(BACKGROUND), executor CONFIG,
GG ENABLE, `--priority-fields PROGRAM`, 10k тиков, p4×t16, plan-budget per-scenario
(A 5000ms / B 900ms), delay real. Все оси — env-свипы поверх одной сборки. Команды вида:

```
PULL_JSON=0 ./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners "EPIBTX(3)" \
    --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE --priority-fields PROGRAM \
    --env-sweep LORR_PRIORITY_FIELD_INTERSECTION_MULT=... [--env-sweep LORR_EPIBTX_PRIORITY_FIELD_DECAY=...] \
    --steps 10000 --parallel 4 --threads 16 --build-jobs 64
```

**1. Свип веса перекрёстков** `LORR_PRIORITY_FIELD_INTERSECTION_MULT` (1→1000):

| mult | fulfill-A | fulfill-B |
|--:|--|--|
| 1 (=off) | 20363 | 30530 |
| 2 | 22067 | 31542 |
| 5 | 22710/22900 | 32344 |
| 10 (старый дефолт) | 22688 | 32897 (planning-27 2-run) |
| 30 | 22858/22925 | 33283 |
| **100** | 23277/22709/23014 (**≈23000**) | **33428/33338 (≈33380)** |
| 300 | 22870 | 33384 |
| 1000 | 22662 | 33389 |

Кривая насыщается и НЕ ломается (×1000 безопасен — страх objective-искажения не
материализовался). A на плато с mult≈5, B — с 30-100. **W\*=100: B +1.6% vs дефолт-10**,
A в пределах шума (±1.2%, 3 сэмпла). «Рост к 100» на A в первом прогоне был шумом
(r2 22709, разброс пары 2.5%).

**2. Классы клеток** (PROGRAM-построитель, при ix=100): TEE (deg-3, ≥2 диаг. стены —
выходы туннелей на магистрали, 1975 кл.) ×{10,100} — нейтрал (B +0.1-0.3% в шуме, A чуть
ниже контроля); TUNNEL (deg-2 — внутренность туннелей, 27151 кл. = 70% free) ×3 —
**ВРЕДИТ** (A −3.8%, B −0.4-0.7%): буст 70% клеток демотирует агентов открытых
магистралей. Вывод: **перекрёстки-only — лучшая разметка**, плоские веса
tee/tunnel вычёркиваем.

**3. AgentPriority decay-хвост** (`LORR_EPIBTX_PRIORITY_FIELD_DECAY`, PEAK
`q=max(field,decay^dt·q)` vs EMA `q=a·q+(1−a)·field`, при ix=100):

| decay | PEAK A / B | EMA A / B |
|--:|--|--|
| 0 (контроль) | ≈23000 / ≈33380 | — |
| 0.5 | **23493** / 33182 | 23372 / 33215 |
| 0.8 | 23115 / 32488 | 23108 / 32380 |
| 0.95 | 22182 / 31643 | 22078 / 31542 |

PEAK≈EMA (<0.5%) — форма подъёма не важна. Длинный хвост (0.8-0.95) монотонно вредит
(до −5-6%): размазанный буст убивает контраст поля. Короткий (0.5) подтверждён ТРЕМЯ
сэмплами на A: {23493, 23665, 23520} = 23559 ± 0.7%, все выше максимума из 5 контролей;
B платит −0.6% (3 сэмпла: 33182/33109/33252). Уточнение вниз (0.25/0.35) — не работает
(A −0.9%): хвосту нужны именно ~2 тика. decay при слабом весе (ix=10) — ноль.

**4. База ранга** `LORR_EPIBTX_PRIORITY_BASE_NEXT_WP` (полная цепочка задачи vs только
следующий waypoint; полная цепочка = историческая база, bridge_state_convert.cpp:222):
A ненавидит next-wp (−3.6..−5%), B любит (+0.7..+1.3%) — противоположные знаки при
ОДНОЙ карте (гейт невозможен), net минус → **отвергнута**. Причина, предположительно,
плотность: на A (10k) SJF-порядок полной цепочки критичен.

**5. LINK-класс** (перемычки между перекрёстками = вертикальные проходы стеллажей,
1706 кл., `LORR_PRIORITY_FIELD_LINK_MULT`; идея «непрерывность приоритета при
вертикальном пересечении»): ×30 — нейтрал/минус (B −1.6%), ×100 — вред обоим
(A −3.2..−4.3%, B −3.4..−3.7%) — удвоение числа клеток-доминаторов разбавляет контраст.
**Отвергнут.** (Активация проверена по DEBUG-логу построителя: links=1706.)

**ФИНАЛ (подтверждение, все ветки 2-5 сэмплов из разных запусков):**

| конфиг | fulfill-A | fulfill-B | Σ vs старый дефолт |
|---|--|--|--:|
| ix=10, decay 0 (старый дефолт) | 22800 (×2) | 32876 (×3) | — |
| ix=100, decay 0 | 22964 (×5) | 33389 (×4) | +1.2% |
| **ix=100 + PEAK decay 0.5** | **23559 (×3, ±0.7%)** | 33181 (×3, ±0.4%) | **+1.9%** |

**Вердикт: РЕАЛЬНЫЙ плюс.** Новые дефолты фичи: `INTERSECTION_MULT` 10→100,
`priority_field_decay` 0→0.5 (kDefaults; инертно для флагмана — поле default DISABLE,
байт-в-байт). fulfill-A +3.3%, fulfill-B +0.9% vs старого дефолта поля; vs полностью
выключенного поля: A +15.7%, B +8.8%. Вычеркнуто данными: tee/tunnel/link плоские
классы, next-wp база, EMA≠PEAK, decay вне [0.5], NEAR-класс не бенчен (приоры
негативные после 3 проваленных пространственных классов; спатиальный smear ≠
темпоральный decay — тот буст только ПРОШЕДШИМ клетку). Открыто: EPIBTX_LNS/PEPIBTX_LNS
с полем не бенчены; MAZE/ROOM/IRON/GAME ветки построителя не бенчены (default mult
100 распространяется и на них — задокументировано в коде).

**Перенос на LNS-планеры (lns_transfer.csv, p4×t16, main после merge PR #31):**
PEPIBTX_LNS (флагман): A 24087→**25947 (+7.7%)**, B 35850→35836 (0.0%, шум);
EPIBTX_LNS: A 23556→24939 (+5.9%), B 35653→35802 (+0.4%, шум). Поле переносится на
флагман (A), на B нейтрально (ALNS сам разруливает то, что поле чинит у plain EPIBTX) —
вреда нет. Гейт не-warehouse карт закрыт АНАЛИТИЧЕСКИ (подсчёт по картам): iron 0 клеток,
maze 0, room 1, simple/tunnel/rand — пусто by map_type; единственная реальная разметка вне
warehouse была бы orz (GAME-«горлышки», 292 кл., не бенчено) → по решению юзера PROGRAM
сужен до ТОЛЬКО WAREHOUSE (прочие карты — пустое поле ≡ DISABLE), GAME-ветка удалена
(git history вернёт). **Дефолт LORR_PRIORITY_FIELD флипнут DISABLE→PROGRAM** — поле едет
в сабмит; вне warehouse флагман байт-в-байт. Смоук флипа: fulfill-B 1000t — поле активно
из чистых дефолтов (classes: intersections=1860 x100), maze-A — «field stays neutral».

Сырьё: `bench_results/2026-07-03_priority_field_mult_sweep/` (sweep1_salvaged — teardown
прошлой сессии убил 4 ячейки B до записи CSV, спасено из out.json; sweep2-6 + confirm_run1 +
lns_transfer).
Ветка planning-34/priority-field-weight-tuning. Инфраструктура: AgentPriority
(agent_priority.hpp — приоритет назначается ВНУТРИ структуры, PEAK/EMA/decay ручки),
классы клеток в PROGRAM-построителе (tee/link/tunnel/near, все default-off).

## 2026-07-04 — planner-throttle (disabling agents) EPIBTX(3) на big maps (planning-35) [ночь, промежуточно]

Механизм задачи 26/35 (`todo/35_disabling_agents.md`): scheduler назначает всем, планер
держит активными только `ceil(fraction·N)` ближайших к целям; остальные (с непочатой
задачей) уходят на парковку (retreat=1, ParkingField) или стоят (retreat=0). Локальная
mac-валидация давала fraction=0.9+retreat = +13% — ночная кампания проверяет на реальных
картах. Ветка `planning-35/epibtx-throttle-big-maps`.

Команда (batch1):
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners "EPIBTX(3)" \
    --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE \
    --env-sweep LORR_EPIBTX_THROTTLE_FRACTION=1.0,0.95,0.9,0.8,0.7 \
    --executor-env LORR_EPIBTX_THROTTLE_RETREAT=1 \
    --steps 10000 --parallel 4 --threads 16 --build-jobs 64
```

**batch1 — fulfill (1-run, retreat=1):**

| map | f=1.0 | f=0.95 | f=0.9 | f=0.8 | f=0.7 |
|---|--:|--:|--:|--:|--:|
| fulfill-A | **23145** | **23148** (+0.0%) | 22316 (−3.6%) | 22387 (−3.3%) | 20759 (−10.3%) |
| fulfill-B | **33174** | 32322 (−2.6%) | 30735 (−7.4%) | 24304 (−26.7%) | 24046 (−27.5%) |

Промежуточный вердикт: fulfill — монотонный НЕГАТИВ (движение-bound: выключенный агент =
чистая потеря throughput, разгрузка трафика не окупается; B страдает сильнее — плотнее
задачи). Совпало с ожиданием night-плана. Дальше iron → bos → orz (надежда на
congestion-bound orz/bos).

**batch2 — iron (1-run, retreat=1; control+0.8 добраны p2×t16 после OOM на p4):**

| map | f=1.0 | f=0.95 | f=0.9 | f=0.8 | f=0.7 |
|---|--:|--:|--:|--:|--:|
| iron | **18161** | 17895 (−1.5%) | 16934 (−6.8%) | 16396 (−9.7%) | 14724 (−18.9%) |

iron — тоже монотонный негатив (movement-bound). Операционный урок ночи: iron
влезает в 188GB только по 2 инстанса (~60-70GB каждый), p4 = OOM-kill части ячеек.

**batch3 — bos (1-run, retreat=1, p4×t16, все rc=0):**

| map | f=1.0 | f=0.95 | f=0.9 | f=0.8 | f=0.7 |
|---|--:|--:|--:|--:|--:|
| bos | **14554** | 14238 (−2.2%) | 13765 (−5.4%) | 12910 (−11.3%) | 11664 (−19.9%) |

bos — монотонный негатив; ожидание «congestion-bound город выиграет» не
подтвердилось. Остался orz.

**batch4 — orz (1-run, retreat=1, p1×t16 серийно, все rc=0):**

| map | f=1.0 | f=0.95 | f=0.9 | f=0.8 | f=0.7 |
|---|--:|--:|--:|--:|--:|
| orz | 5909 | 6053 (+2.4%) | 6040 (+2.2%) | 5879 (−0.5%) | 6004 (+1.6%) |

orz — единственная карта без явного минуса, но все дельты в пределах шума
(~7% на 1-run). Confirm-run 2 ({1.0, 0.95, 0.9}): control 6095, 0.95=6229, 0.9=6029.
2-run mean: control 6002 (разброс 3.1%), **f=0.95 6141 (+2.3%)**, f=0.9 6034 (+0.5%).
Знак @0.95 консистентен в обоих ранах, но +2.3% < разброса control → в пределах шума.

**ФИНАЛЬНЫЙ ВЕРДИКТ Part 1 (ночь 2026-07-04): НЕГАТИВ.** Planner-side throttle
(disabling agents, retreat на парковку) на больших картах НЕ работает: fulfill-B/iron/bos
— монотонные минусы (чем больше выключено, тем хуже, до −19..−27% @0.7), fulfill-A флэт
только при почти-выключенном режиме (0.95), orz — в шуме. Механика вреда: карты
movement-bound — каждый запаркованный агент = прямая потеря throughput; разгрузка
трафика её не компенсирует нигде, даже на congestion-heavy bos/orz. Локальная
mac-валидация (+13% на канарейках 32×32) на реальные карты не переносится —
канарейки были плотнее (30-40% заполнения) реальных сценариев. Phase 2 (refine)
и Phase 4 (dense regression) не выполнялись — нет пика для refine, лучшая глобальная
настройка = OFF. Механизм остаётся default-off. Направление «выключать агентов на
стороне планера» вычёркиваем; scheduler-side quota (S-track) — отдельный ресёрч
(Part 2 той же ночи, scheduling-18).

## 2026-07-04 — fulfill-C 2×2: mode (STEP/SYNC_STEP) × DHM (off/on) на EPIBTX(3) — SYNC-гипотеза ОПРОВЕРГНУТА ❌ / DHM +11% ✅

**Контекст.** Разбор сабмита #54 ([54-pepibtx-alns-priority-field.md](../problem/submission/54-pepibtx-alns-priority-field.md))
нашёл в истории «потерянный рычаг»: SYNC_STEP на fulfill-C давал +89% (#32) и +135%
(per-test гейт 2026-06-12), эпоха пиков #40-#44 ≈ 13k на eval; гейт выключен в #47.
Гипотеза: вернуть fulfill-C → SYNC_STEP ⇒ ~+30% к текущим 9-10k. Заодно — первая
локальная валидация DHM (dijkstra λ) именно на C (карта до сих пор локально не бенчилась).

**Команда** (remote id `20260704T071755Z_68284`):

```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenario fulfill-C \
    --planners EPIBTX \
    --dhm DISABLE ENABLE \
    --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
    --parallel 4 --threads 16
```

Конфиг: fulfill-C (10000 агентов, action cost 10), 10000 тиков, budget 3000ms (табличный),
реальный pDelay, EPIBTX d3, CONFIG-дефолты (TOPK sw=5 / PRIORITY_TPG / GG ENABLE /
PriorityField PROGRAM). DHM ENABLE = djl=6 (stl=3 на C неактивна — random-only гейт).
Применение env per-cell верифицировано по run-логам.

**Результат (finished @10k):**

| mode \ DHM | off (djl=0) | on (djl=6) |
|---|---:|---:|
| **STEP** | 10161 | **11280** |
| **SYNC_STEP** | 10156 | 9827 |

**Вердикт.**
1. **SYNC_STEP НЕ лечит fulfill-C на текущем коде**: без DHM идеальный паритет со STEP
   (10156 vs 10161), с DHM — худшая ячейка (−12.9% vs best). Историческое преимущество
   SYNC исчезло: STEP-ветка с #47 прокачана (f_edge51, lazy opmap, PriorityField,
   stuck-тюнинг DHM) и обогнала. Рекомендация «C → SYNC_STEP» из #54 снята.
2. **DHM (dijkstra λ=6) на C = +11.0% на STEP** (вне шума 1-3%) — прод-дефолт подтверждён
   первым прямым A/B на этой карте. На SYNC DHM вредит (−3.2%) — dijkstra-штрафы
   синергичны именно с async-STEP (компенсируют прогноз-промахи, предположительно).
3. **Бюджет почти не используется**: solve_time_ms_avg 30-65 ms из 3000 ms/call (1-2%).
   Это главный следующий рычаг C: покупать качество за бюджет (LNS-итерации, depth,
   anytime) — согласуется с разрывом конкурента ×1.9 tasks/action на eval.

Ограничения: 1 прогон (parity-пара 10161/10156 говорит о низком разбросе); 10k тиков
vs eval 25k; локальный уровень ≈2.8× eval-throughput — переносимы только относительные
выводы. Сырьё: `bench_results/fulfillC_mode_dhm_20260704/` (CSV + 4 run-лога + README).
Baselines: [`baselines_maps.md`](baselines_maps.md) секция fulfill-C (новая).

## 2026-07-04 — fulfill-C: тип планера × mode (DHM on) — бюджет КОНВЕРТИРУЕТСЯ, LNS-семейство +8-9% над plain ✅ → снять override C

**Контекст.** Утренний 2×2 показал: лучшая ячейка C = plain EPIBTX+STEP+DHM (11280), solve ест
1-2% бюджета (30-65 ms из 3000). Вопрос этого прогона: конвертируется ли праздный бюджет в
throughput тяжёлым солвером — и заодно перемер «plain > LNS на C» (основание per-map override
#52, опиравшееся на ошибочную атрибуцию «#47=13047»).

**Команда** (remote id `20260704T075427Z_69774`):

```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenario fulfill-C \
    --planners EPIBTX_LNS PEPIBTX_LNS \
    --dhm ENABLE \
    --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
    --parallel 4 --threads 16
```

**Результат (finished @10k; якорь EPIBTX — из утреннего 2×2):**

| planner \ mode | STEP | SYNC_STEP |
|---|---:|---:|
| EPIBTX (якорь) | 11280 | 9827 |
| EPIBTX_LNS | 12173 | 9437 |
| **PEPIBTX_LNS+ALNS** | **12277** | 9987 |

Solve: EPIBTX_LNS STEP lns_avg=637 ms/boundary, PEPIBTX_LNS STEP solve_avg=757 ms — бюджет
реально тратится. В SYNC_STEP LNS почти не итерирует (lns_avg=9.8 ms — только per-tick
exec-дедлайн): SYNC структурно не может потратить окно.

**Вердикт.**
1. **Бюджет на C конвертируется**: EPIBTX_LNS +7.9%, PEPIBTX_LNS+ALNS **+8.8%** над plain
   (11280→12277) — вне шума (1-3%). LNS vs PEPIBTX (+0.9%) — в шуме.
2. **«plain > LNS на fulfill-C» ОПРОВЕРГНУТ** на текущем коде — основание override #52 было
   артефактом атрибуции (пик ~13k делал SYNC-гейт эпохи #40-#44, а не plain).
3. SYNC_STEP хуже для всех трёх типов планера — подтверждение утреннего прогона + причина
   (LNS без окна).
4. **Действие: убрать FULFILL_C из `test_config_override` — ✅ СДЕЛАНО 2026-07-04** (запрос
   юзера; case BOS|FULFILL_C разделён, C теперь без override → флагман
   PEPIBTX_LNS+ALNS+STEP+DHM как fulfill-A/B). Ожидание на eval ~+9% (9988 → ~10.9k, score
   0.537 → ~0.59). ⚠ ОБНОВЛЕНИЕ (тот же день, запрос юзера): BOS и ORZ ТОЖЕ сняты с override — в
   test_config_override осталась только SYNC_STEP-группа малых карт. Для orz снятие
   самое рискованное: SYNC +8% (2026-06-28) и plain #25=12015 vs LNS~7900 мерились
   против старого флагмана; на PEPIBTX_LNS+ALNS orz не мерился; DHM на orz держится
   теперь только map-гейтами (dijkstra=RANDOM+WAREHOUSE), явного disable_congestion нет. plain-vs-флагман для bos на новом коде не
   мерился (LH 13057 был взят на plain; основание «plain +11%» — eval #50→#52 против
   старого флагмана EPIBTX_LNS d3). NB: SYNC_STEP-override'а у C не было и нет (только
   planner_type).

Сырьё: `bench_results/fulfillC_planner_mode_20260704/`. Baselines:
[`baselines_maps.md`](baselines_maps.md) секция fulfill-C.

## 2026-07-04 — orz 2×2 после снятия override: флагман ХУДШИЙ (−9.9%), прогрессирующий коллапс ❌ → рекомендация вернуть override

Команда: `PULL_JSON=0 ./scripts/run_remote.sh --scenario orz --planners PEPIBTX_LNS EPIBTX --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP --parallel 2 --threads 16` (сервер 193GB — две orz-ячейки параллельно ok).

| planner \ mode | STEP | SYNC_STEP |
|---|---:|---:|
| PEPIBTX_LNS (прод) | **5681** | 6161 |
| EPIBTX | 6140 | **6303** (старый override) |

1. **Снятие orz-override = −9.9%** (5681 vs 6303). Соотношения июньского orz-ресёрча
   воспроизведены (SYNC>STEP, plain>LNS; ср. Exp1/Exp4 выше: LNS+SYNC≪EPIBTX+SYNC).
2. Диагностика флагманской ячейки (новые mt.*-метрики): **прогрессирующий коллапс** —
   finished/window 51→11 (×4.5 вниз); **build_rejected 102→5168 (×50)**; planned_wait
   218→1063 (планер сам ставит W четверти флота); chain_depth 28→47 (max 96);
   mt.construct 28→117ms; **solve 268→356ms — систематически ВЫЛЕЗАЕТ за boundary-окно
   295ms** (p95 378, max 458); mt.iterations 353k→40k (×9 — LNS-итерации дорожают).
   НЕ причина: предикт (pos_miss 1.8%) и delays (1.2%) — на orz они лёгкие; причина —
   координационное удушение коридоров + удорожание поиска. Гипотеза юзера («агенты
   сильнее застрянут, планер хуже») подтверждена с избытком.
3. Патологии MT-LNS из задачи 37 воспроизводятся и на orz (noop_share 0.990) — но на
   orz поверх них solve не влезает в окно (на bos влезал: 247<295).
4. **Рекомендация: вернуть orz-override (EPIBTX + SYNC_STEP)** — git-история case ORZ
   в коммите e0322803. Сырьё: `bench_results/orz_flagship_matrix_20260704/`
   (+ флагманский json в logs/out/ для viewer).

---

## 2026-07-08 — Hindrance-preference (task 43, arXiv:2505.12623) — ❌ НЕГАТИВ

**Гипотеза:** PIBT hindrance-tiebreak (штраф ходам, ведущим к целям соседей) поднимет throughput
как в статье (lifelong random +40%). Обе формы под флагом default-off.

**Команды** (`run_remote.sh`, dense p64×t1, 10k, real delay, sched TOPK_HUNGARIAN_GREEDY + GG ENABLE):
```
--scenario dense --planners EPIBTX EPIBTX_LNS --env-sweep LORR_EPIBTX_HINDRANCE_LAMBDA=0,1,2,4
--scenario dense --planners EPIBTX          --env-sweep LORR_EPIBTX_HINDRANCE_TIEBREAK=0,1
```

**finished_total (dense grand):**

| форма | baseline(off) | on | Δ |
|---|--:|--:|--:|
| additive λ=1 (EPIBTX_LNS) | **116080** | 87474 | −24.6% |
| additive λ=4 (EPIBTX_LNS) | **116080** | 63051 | −45.7% |
| tiebreak (EPIBTX) | **95989** | 54929 | −42.8% |

**Вердикт: НЕ РАБОТАЕТ, сильный монотонный регресс на всех группах (maze/tunnel хуже всего,
−72..−87%).** Причина: hindrance-preference анти-throughput в плотном lifelong EPIBTX (продуктивный
прогресс необходимо идёт в общее goal-пространство). Оба флага default-off (flagship байт-в-байт).
Полный разбор — [loop_ideas/epibtx_lns_improve/CAMPAIGN_LOG.md](../../../loop_ideas/epibtx_lns_improve/CAMPAIGN_LOG.md).

---

## 2026-07-08/09 — Кампания «paper-ideas + LNS-efficiency» (43-46, 29, 37/30) — свод

7 экспериментов над EPIBTX-семейством, все reversible/default-off, flagship байт-в-байт.
Метрика — numTaskFinished. Полный разбор + таблицы: [loop_ideas/epibtx_lns_improve/CAMPAIGN_LOG.md](../../../loop_ideas/epibtx_lns_improve/CAMPAIGN_LOG.md).

| задача | лычаг | путь | вердикт |
|---|---|---|---|
| 43 | hindrance-preference (add + tiebreak) | smart_dist / init_robot_desires sort | **НЕГАТИВ −25..−87% dense** |
| 44 | regret-order LNS-repair | run_set_chain (MT) | нейтрал ±0.2% fulfill |
| 45 | RandomWalkProb destroy-seed | rebuild_alns_candidates (MT) | нейтрал ±0.25% fulfill |
| 29 | skip-on-best (LNS-02) | worker_loop_mt + solve() sweep | нейтрал (noop_share флэт) |
| — | solve_passes construction depth | solve_multipass | нейтрал ±0.2% fulfill |
| 37/30 | admission occupancy-metering | get_smart_dist_IMPL | нейтрал orz; tunnel-сигнал=шум |
| 37/30 | admission flow-aware (stuck-gate) | get_smart_dist_IMPL | нейтрал (identical-baseline вскрыл шум) |

**Вывод:** ALNS selection/repair/efficiency + construction-depth + corridor-admission = у ПОТОЛКА
throughput (подтверждает Step-1 baseline-note 7 независимыми экспериментами). Единственный класс
что ЛОМАЕТ = preference-штрафы за движение к чужим целям (hindrance). Реальный headroom по данным:
depth=4 (+2.8% dense, ЗАПРЕЩЁН) / orz flow-aware-directional admission (архитектурно; occupancy+heatmap
формы нейтральны → нужна temporal-directional координация) / per-tick (depth4-зависим).

**Методологический урок:** для МАЛЫХ карт (tunnel/maze) async-шум ±1.9% маскирует эффекты до ~2% —
ОБЯЗАТЕЛЕН identical-baseline контроль (несколько λ=0 ячеек в свипе) перед выводом о «сигнале».

**Флаги-knob'ы (все default-off, reversible):** `LORR_EPIBTX_HINDRANCE_{LAMBDA,TIEBREAK}`,
`LORR_PEPIBTX_LNS_{REGRET_ORDER,RANDWALK,SKIP_ON_BEST}`, `LORR_EPIBTX_LNS_SKIP_ON_BEST`,
`LORR_EPIBTX_ADMISSION_{LAMBDA,THR,WINDOW,STUCK_THR}`.

## 2026-07-10 — Ручное PriorityField на maze (рисунок из editor.html, 30 клеток ×10) — ❌ НЕГАТИВ

Пользователь нарисовал в gg-редакторе (слой "agent priority") поле для maze-32-32-2:
30 клеток с множителем 10 (файл `solution/guidance_graphs/maze-32-32-2_priority.txt`,
копия в архиве). Гипотеза: буст приоритета выбранных клеток улучшит throughput maze.

```bash
./scripts/run_remote.sh bench --scenarios maze --planners EPIBTX EPIBTX_LNS \
  --parallel 16 --threads 4 --csv logs/maze_epibtx_lns_r1.csv
./scripts/run_remote.sh bench --scenarios maze --planners EPIBTX EPIBTX_LNS \
  --parallel 16 --threads 4 \
  --env-sweep LORR_LOAD_PRIORITY_FIELD=solution/guidance_graphs/maze-32-32-2_priority.txt \
  --csv logs/maze_epibtx_lns_field_r1.csv
```

Конфиг (out.json["config"], main @ 19203388): SYNC_STEP d3 (per-map override maze),
TOPK BACKGROUND + PRIORITY_TPG + GG ENABLE, priority_field PROGRAM (+ явный файл поверх),
maze-группа 13 сценариев, 10k тиков, реальный pDelay, p16×t4, 1 прогон на арм. Загрузка
файла ВЕРИФИЦИРОВАНА: тег `load_priority_field=maze-32-32-2_priority` на всех 26
out-файлах, явный путь обязателен к загрузке (иначе exit(1)) — все ячейки rc=0.

| планер | baseline Σ | field Σ | Δ% |
|---|--:|--:|--:|
| EPIBTX | **12963** | 12669 | −2.3% |
| EPIBTX_LNS | **13513** | 12730 | **−5.8%** |

Вердикт: ❌ поле не окупается ни на одном планере. EPIBTX −2.3% на грани шума группы,
EPIBTX_LNS −5.8% похоже вне шума. Per-map качели ±20-38% (сильно больше дуп-шума 7.6%) —
поле реально перестраивает порядок постройки, но это разрушает больше, чем чинит; LNS
страдает сильнее (буст ломает пост-greedy consider-фазу сильнее, чем помогает жадной).
ПРИЧИНА по данным: систематического плюса нет ни в одном диапазоне численности (минусы
и на 40-120, и на 200-600). Программный вывод согласуется с priority_field.cpp: на maze
правило перекрёстков не находит ни одной клетки (широкие пересечения), а ручной выбор
30 клеток ×10 не нашёл рабочий паттерн. Направление «плоский буст горстки клеток maze»
вычёркиваем; если возвращаться — то с другим принципом разметки (напр. по данным
congestion/stuck, не визуально). Сырьё: `bench_results/maze_priority_field_20260710/`.

### Дополнение (2026-07-10, r2): вердикт скорректирован — В ПРЕДЕЛАХ ШУМА

r2 обеих рук (те же команды, серийно, CSV архивировались сразу):

| планер | base r1 / r2 | field r1 / r2 | Δ% avg | разброс между прогонами |
|---|--:|--:|--:|---|
| EPIBTX | 12963 / 12086 | 12669 / 11640 | −3.0% | base 6.8% / field 8.1% |
| EPIBTX_LNS | 13513 / 13355 | 12730 / **13877** | −1.0% | base 1.2% / field 9.0% |

Минус r1 у LNS (−5.8%) НЕ подтвердился: в r2 field-LNS обогнал свой baseline на +3.9%.
Между-прогонный шум Σ maze-группы 7-9% (budget-bound nondeterminism, см.
project_sim_nondeterministic) больше обеих средних дельт. Честный вердикт: ручное поле
НЕ улучшает maze (гипотеза не подтверждена ни в одном прогоне у EPIBTX и в среднем у LNS),
но и устойчивого вреда нет — эффект в пределах шума. Урок методики: на maze-группе выводы
о ±3% требуют within-run A/B (env-sweep обеих рук в одном прогоне), два отдельных прогона
не разрешают такую дельту.

### Дополнение (2026-07-10, fulfill): ручное поле 4023×100 vs программное 1860×100 — ❌ НЕГАТИВ

Продолжение сессии PriorityField: пользователь дорисовал fulfill-поле поверх посеянного
программного (перекрёстки 1860 ×100 → 4023 клетки ×100). Within-run A/B (команда и
верификация загрузки per-arm — в `bench_results/fulfill_priority_field_20260710/README.md`):
fulfill-A **−2.42%** (23274→22711), fulfill-B паритет (−0.01%), Σ −1.0%. Тот же механизм,
что у отвергнутых LINK/TUNNEL-расширений planning-34: больше клеток ×100 = меньше контраста
у настоящих доминаторов. Рисунок не шипнут (файл убран из auto-probe пути). maze-поле
(коммит 7e2bbca2) это НЕ затрагивает — там решение за eval-проверкой (todo/48).

### Дополнение (2026-07-10, TEE-класс): whole-map −2.4% → зона склада +0.6% на A

По запросу пользователя включён TEE-класс (T-junction «3 свободны + булыжник», ×100).
Whole-map повторил провал рисунка (A −2.38%, 84% из 1975 T-клеток — периметр открытых
коридоров); после гейта зоной склада (bbox перекрёстков, 317 кл.) — A **+0.60%**, B паритет.
Обе итерации within-run A/B, верификация по classes-строкам (tees=1975/317/0). Плюс мал
(≈ между-прогонный дрейф baseline-арма ~0.9%) — нужен r2 до коммита дефолта. Детали и
команды: `bench_results/fulfill_tee_20260710/README.md`. Урок подтверждён дважды за день:
покрытие решает — те же клетки ×100 вредят вне узкой зоны и помогают внутри неё.

### Дополнение (2026-07-10, VSTRIP): вертикальные полосы зоны ×100 — ❌ СИЛЬНЫЙ НЕГАТИВ

По запросу пользователя добавлен класс VSTRIP (сквозные вертикальные проходы стеллажных
рядов, 2179 кл., зона-гейт). A/B: fulfill-A **−10.18%**, fulfill-B **−4.45%**, Σ −6.82% —
худший вариант дня, приор LINK planning-34 (−3.7%) подтверждён с усилением. Итог трёх
экспериментов дня: буст работает ТОЛЬКО на точечных узлах (перекрёстки, зонные T);
любое протяжённое покрытие (полосы/периметр) разбавляет контраст и вредит
пропорционально площади. Класс в коде default-off. Детали:
`bench_results/fulfill_vstrip_20260710/README.md`.

### Финал (2026-07-10, TEE r2): зонный плюс не подтвердился — TEE остаётся off

r2 зонного TEE: A −0.69%/B −1.01%; среднее двух прогонов A −0.04%/B −0.51% = шум/лёгкий
минус (r1 +0.60% был дрейфом, между-прогонный разброс baseline-арма ~0.9% его накрывает).
Дефолт TEE возвращён в 1 (off); зонный гейт и ручки (TEE/VSTRIP) остаются в коде
задокументированными негативами. Итоговое поле fulfill = перекрёстки-only 1860 ×100,
как в planning-34. Сводка дня: точечные узлы — единственный работающий паттерн поля;
T-junctions нейтральны даже в зоне; протяжённые структуры вредят (−2.4%…−10.2%).

## 2026-07-13 — eval-match maze/room улучшение (6-итерационный мульти-агентный цикл, planning-47) — ✅ room d4+inherit24

**Запрос:** улучшить finished на eval-match наборе (flagship EPIBTX SYNC d3, eval-ticks). Мульти-агентный
цикл (6 идей→3 ревью→синтез) + 6 тест-итераций. Сырьё: `bench_results/task53_iter{1..6}_*_20260713/`, разбор
`loop_ideas/eval_match_improve/` (BASELINE + iter1_PLAN + iter1_RESULTS).

**Найдено — ЕДИНСТВЕННЫЙ реальный плюс = room override `depth 4 + inherit_bonus 24`:**
- room-A **+3.4%** (795 vs 769), room-B **+3.5%** (960 vs 928, КОНТЕСТНАЯ task52 −0.067) — 2 прогона + confirm
  через override; реализован (config.hpp ROOM_A/ROOM_B override, reversible). SUBMIT-кандидат, ждёт eval.
- Синергия: d4 в одиночку нестабилен на room-B (−4%), inherit24 стабилизирует → +3.9%. maze НЕ выигрывает
  (флагман d3 оптимален; override room-only).

**Негативы/плоское (вычёркиваем):**
- op-shape (momentum/f_streak/leading_rotate/gait) — ❌ (симптом rotation, урок task-53 подтверждён на eval-ticks).
- anti-thrash (pingpong_guard/min_hold_ticks/switch_margin) — ❌ (reassign = СИМПТОМ не горлышко; room-B −5% при over-guarding).
- congestion (flow-gate/near-goal/obj_stuck_flatten/congestion_lambda) — ⚪ flat/негатив (conglam не нормирован).
- robot_power_exponent/f_edge_mask_dense/jam_avoid — ⚪ flat.
- **DHM/Dijkstra ungate (task-53 И2) — no-op в SYNC_STEP** (recompute живёт только в STEP async-воркере; ревью поймало по коду).

**Урок:** симптомные рычаги (rotation, reassign) не конвертируются в throughput; помогла ПЛАН-ИНЕРЦИЯ
(inherit_bonus ↓churn) + глубина (d4) на room. maze/room флагман близок к локо-оптимуму по env-ручкам.

## 2026-07-13 — maze/room анти-wait/анти-spin op-shape knobs (EPIBTX4 SYNC, задача 53 И1) — ❌ НЕГАТИВ

**Запрос юзера:** улучшить maze/room для plain EPIBTX(4) SYNC_STEP (не-LNS рычаги, задача 53).
Ветка `planning-47`. Сервер (run_remote), группа `ab` (20 = эталоны maze-A/B, room-A/B + по 4
варианта), 10000 тиков, `--parallel 8 --threads 2`. Baseline-якорь Σ20=41901
(`bench_results/task53_epibtx4_sync_ab_20260713/`).

**База (диагностика, верифиц. по CSV+коду):** maze едет ~70% но 96-97% ожидания = эмерджентная
PIBT-congestion (spin/паровозики); room едет лишь 36-46% (простой 54-64%), `planned_wait` 19-27%,
`rot_oh` 0.63 (room-A), `reassign` 59-67%. Cost-функция на maze/room = чистый `HM+depth` (вся
congestion-машинерия выключена гейтами) → op-shape tie-break'и (планировщик-39) должны ломать
axis-tie livelock и WAIT-tail.

**Эксперимент (2 прогона):** screen — бинарный декартов свип 4 knobs (`momentum_bonus=0.5`,
`terminal_facing_bonus=0.5`, `leading_rotate_penalty=1`, `f_streak_bonus=4`; все default-off,
`epibtx_score.cpp`), 16 комбо × 20 = 320 ячеек; confirm — `f_streak ∈ {0,2,4,8}`, 80 ячеек.
Сырьё: `bench_results/task53_iter1_antiwait_antispin_20260713/`, разбор
`loop_ideas/ab_epibtx_sync/iter1_antiwait_antispin.md`.

**Вердикт — НЕГАТИВ (вне шума не выходит):**
1. Between-run шум: 3 SYNC-baseline Σ20 = 41901/41059/40544 → **3.3%**; short-haul -3 ячейки
   **±15-20%**, эталон room-B **±3-17%**. Порог сигнала ~3% Σ20.
2. Все OAT-дельты ≤ шума. Кажущийся `momentum +1.9%`/`f2 +2.5%` Σ20 = целиком шум maze-B-3
   short-haul (на стабильных maze −0.9%).
3. `f_streak=4` в screen дал +на всех 4 eval-эталонах (+4.7% Σ4) — но при **перезамере
   −3.8%** (room-A +7.7→−1.4, room-B +3.7→−16.6). Удачный розыгрыш, не сигнал. Магнитуда 2/4/8 не спасает.
4. Механика РАБОТАЕТ (companion: room-A `rot_oh` 0.63→0.53 при lrot1, motion 36→38%), но
   снижение вращения НЕ конвертируется в throughput → узкое место = congestion/thrash, а НЕ
   выбор op на HM-ничьих (tie-break'и срабатывают редко / не рулят пробками).

**Выводы (что вычёркиваем):** momentum/terminal_facing/leading_rotate/f_streak/gait op-shape
knobs на maze/room EPIBTX(4) SYNC — тупик, оставлены default-off. `terminal_facing` дал
room+/maze− split, но room-гейн в шуме. **Следующий рычаг бьёт в реальное узкое место:** И2 (DHM/
congestion: снять `stuck_random_only`/`dijkstra_random_only`, `congestion_lambda>0` — maze 96-97%
congestion-wait) и §6 анти-thrash (`reassign_pingpong_guard`, мелкий `switch_margin` — room reassign 59-67%).

## 2026-07-13 — fulfill-C: РАЗГАДКА eval-теста = Distance-based задачи; faithful-стенд; SYNC-override возвращён ✅

**Запрос юзера:** разобраться, почему плохи на eval fulfill-C (мы 9678 STEP / 11368 SYNC vs
конкурент 22235) и почему знак SYNC>STEP не воспроизводился локально; разработать улучшение.
Протокол стенда: 10k тиков, `--parallel 1 --threads 30`, EPIBTX(3), plan_budget 3000, real delay.

**Команды (последовательно, один build-dir):**
```
./scripts/run_remote.sh --scenario fulfill-C-D1H fulfill-C-D2H fulfill-C-7 \
    --planners "EPIBTX(3)" --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
    --steps 10000 --plan-budget-ms 3000 --parallel 1 --threads 30 --build-jobs 32
./scripts/run_remote.sh --scenario fulfill-C-D1H --planners "EPIBTX(3)" \
    --env-sweep LORR_SCHEDULER_BG_FRESH_WAIT_MS=0,1300 \
    --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP --steps 10000 --plan-budget-ms 3000 \
    --parallel 1 --threads 30 --build-jobs 32
./scripts/run_remote.sh --scenario fulfill-C-D1H --planners "EPIBTX(3)" \
    --env-sweep LORR_PREDICT_DELAY_PREFIX=-1 --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
    --steps 10000 --plan-budget-ms 3000 --parallel 1 --threads 30 --build-jobs 32
./scripts/run_remote.sh --scenario fulfill-C-D1H --planners "EPIBTX(3)" \
    --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0 --env-sweep LORR_PLANNER_MODE=STEP \
    --steps 10000 --plan-budget-ms 3000 --parallel 1 --threads 30 --build-jobs 32
```

**Матмодель (analyze_tasks_geometry.py):** мотор-бюджет C = 2500 действий/агента; наша
eval-эффективность A=21.8% ≈ C=21.5% (наш стек выдаёт одно и то же), конкурент C=49.4%
(= наша эффективность на почти-без-delay), его A=18.9% (хуже нас). Разрыв объясним только
структурой задач: официальный генератор (Benchmark-Archive 2024) имеет distance-bucketing
режим (веса бакетов 1/2^i) — реализована адаптация, клоны distB8 (сегмент 93 клетки vs
215 random) и distB20 (сегмент 37).

**finished_total @10k (STEP / SYNC, ratio):**
| клон | задачи+delay | STEP | SYNC | ratio |
|---|---|---:|---:|---:|
| C-7 (контроль) | random + 40% | 3206 | 3411 | 1.06 |
| **D1H** | distB8 + 40% | 7916-7933 | 8754-9052 | **1.13** |
| **D2H** | distB20 + 40% | 13498 | **16208** | **1.20** |

**Вердикты:**
1. ✅ **Eval-знак ВОСПРОИЗВЕДЁН впервые** (все прошлые оси — delay length/freq/dist,
   threads, throttle — давали 0.41-0.76). Знак растёт с концентрацией (1.06→1.20), eval
   1.17 внутри диапазона → **eval fulfill-C = Distance-based task distribution**. Механика:
   быстрый оборот errands ломает слепое 10-тиковое STEP-окно (re-target + пробки в
   кластерах), SYNC решает из факта каждый boundary.
2. ✅ **Улучшение вкоммичено:** per-map override `FULFILL_C = EPIBTX + SYNC_STEP`
   (test_config_override; env-пины сильнее). Ожидание на eval ≈ #72: 9678→11368 (+17.5%,
   +0.06 total). Стенд-подтверждение +13-20%.
3. ❌ **fresh-wait (S1) — НОЛЬ** (`LORR_SCHEDULER_BG_FRESH_WAIT_MS`, default-off оставлен):
   BACKGROUND-лаг назначений (~75 тиков/финиш) реален, но редок (0.9 финиша/агента@10k) →
   ~0.3% бюджета. Гипотеза «шедулер не справляется» по оси свежести опровергнута
   (Hungarian работает: free_agents 1287<2000; rebuild_dp 84ms<300ms cap).
4. ❌ **PREDICT_DELAY_PREFIX=-1 хуже дефолта -3 на +3.5%** — дефолт оправдан и на
   eval-подобном стенде.
5. ⚠ **DHM на distance-задачах даёт лишь +3.8%** (7627 без vs 7920 с) против +10-33% на
   random — идея «SYNC+DHM» (R1) имеет малый приз при высокой сложности (гонки
   recompute/solve между тредами), отложена.

Сырьё: bench_results/20260713_fulfillC_taskdist_stand/; полная хроника —
loop_ideas/fulfill_c_delay/2026-07-13_taskdist_stand.md; baselines —
baselines_modes_depth.md (секция 2026-07-13).

### Ре-прогон D2H на текущем main (2026-07-15, запрос юзера)

Повтор faithful-стенда D2H на коде `77517a2c` (main), тем же рецептом:
```
./scripts/run_remote.sh --scenarios fulfill-C-D2H --planners "EPIBTX(3)" \
    --guidances ENABLE --env-sweep LORR_PLANNER_MODE=SYNC_STEP,STEP \
    --delay enable --parallel 1 --threads 30 --build-jobs 32
```
Конфиг подтверждён по CSV: EPIBTX d3, GG ENABLE (программный v2), scheduler
TOPK_HUNGARIAN_GREEDY BACKGROUND, executor PRIORITY_TPG, real delay, 10k, budget 3000ms,
p1×t30. **`active_nearest_fraction=1.0`** — fulfill-C throttle НЕ применён (D2H детектится
как UNDEFINED test-type, не FULFILL_C; env-пины покрывают только planner/mode/depth). Рецепт
идентичен baseline 7cb734f7.

| planner_mode | finished @10k | throughput | vs 7cb734f7 |
|---|---:|---:|---|
| **SYNC_STEP** | **15591** | 1.5591 | 16208 → −3.8% (край шума fulfill 1-3%) |
| STEP | 11605 | 1.1605 | 13498 → −14.0% (вне шума) |
| SYNC/STEP | | **1.34** | 1.20 → сильнее |

**Вердикт (EPIBTX):** eval-сигнатура **SYNC>STEP воспроизведена и усилена** (1.20→1.34; eval 1.17
внутри). Абсолютный спад vs 5-недельного baseline — эволюция кода 7cb734f7→77517a2c (конфиг
идентичен, throttle не срабатывает в обоих), не ошибка прогона; наиболее релевантный
SYNC_STEP (сабмит-режим fulfill-C) — на грани шума. STEP на D2H — диагностика, не сабмит-путь.
Сырьё: `bench_results/20260715_fulfillC_D2H_epibtx_modes/`.

**Флагман PEPIBTX_LNS(3) на том же D2H-стенде (2026-07-15, запрос юзера):** та же команда,
`--planners "PEPIBTX_LNS(3)"`. MT-LNS без краша.

| planner_mode | PEPIBTX_LNS | plain EPIBTX(3) | Δ LNS |
|---|---:|---:|---:|
| **SYNC_STEP** | **15870** | 15591 | +1.8% (шум) |
| STEP | 13120 | 11605 | +13.1% (вне шума) |
| SYNC/STEP | **1.21** | 1.34 | |

**Вердикт (PEPIBTX_LNS):** SYNC>STEP держится и для флагмана (1.21 ≈ eval 1.17) → валидирует
per-map `FULFILL_C = PEPIBTX_LNS + SYNC_STEP`. LNS-выигрыш над plain **в STEP заметный (+13%)**
(async-воркер крутит MT-LNS на полном бюджете), **в SYNC — в шуме (+1.8%)** (~80ms main-thread,
LNS-луп почти не работает → портфель ≈ best-of-N + SYNC ≈ plain-SYNC; предсказано коммент
config.hpp:2867, заполняет его пробел «PEPIBTX_LNS-SYNC на C ещё НЕ мерян»). **Лучшая из 4 ячеек
(2 планера × 2 mode) — PEPIBTX_LNS + SYNC_STEP = 15870.** Сырьё:
`bench_results/20260715_fulfillC_D2H_pepibtx_lns_modes/`.

### Дополнение (2026-07-13, задача 29 LNS-плато хвосты): wake-queue + WAIT-anchor cluster — ⚠️ ШУМ

Ветка `planning-46/lns-plateau-tails` @ 4c7e698 (база main @ d09e963; ALNS-ядро
planning-33 уже в main). Два default-off флага поверх ALNS MT-LNS-фазы:
- `LORR_PEPIBTX_LNS_WAKE_QUEUE` (LNS-03) — после записавшей коммит цепочки будит
  depth-0 occupant'ов 4-связных соседей освобождённых клеток (в per-worker
  `follow_up`, разбирают операторы replace/gap). Атака `noop_share≈0.998`.
- `LORR_PEPIBTX_ALNS_CLUSTER_WAIT_ANCHOR` (LNS-05) — D4 `alns_run_cluster` якорит
  окно на WAIT-агенте вместо gap.

Стенд: флагман (PEPIBTX_LNS/TOPK_HUNGARIAN_GREEDY/PRIORITY_TPG/guidance ENABLE),
**форс `LORR_PLANNER_MODE=STEP`** (иначе fulfill идёт в SYNC_STEP, MT-LNS
starve'ится — задача 1), within-run A/B через `--env-sweep`, 10k тиков,
`--parallel 2 --threads 16`, per-scenario budget (A=5000ms, B=900ms). finished=`numTaskFinished`.

| карта | прогон | wake0 | wake1 | Δ wake | noop0→noop1 |
|-------|--------|------:|------:|-------:|-------------|
| fulfill-A | run1 (anchor=0) | 24531 | **25470** | +3.83% | 0.9687→0.9701 |
| fulfill-A | run1 (anchor=1) | 24790 | 25660 | +3.51% | 0.9662→0.9697 |
| fulfill-A | run2 (anchor=0) | 25196 | 25344 | +0.59% | 0.9672→0.9713 |
| fulfill-B | run2 (anchor=0) | 35414 | 35409 | −0.01% | 0.9938→0.9923 |

**Вердикт: не окупается вне шума (default-off сохранён).** fulfill-A wake на 2
прогонах +3.83% / +0.59% (avg +2.2%, разброс ШИРОКИЙ 0.6-3.8%) — перекрывает
fulfill run-to-run MT-шум (baseline между прогонами 24531→25196 = +2.7%). fulfill-B
flat (нет headroom: noop 0.994, budget 900ms). **Ключевая причина по данным:**
`noop_share` НЕ падает, а РАСТЁТ — механизм оказался «больше коммитов»
(`commits_ok_avg` +5..11%), а не «меньше пустых итераций». 4-связные соседи
освобождённой клетки — плохой прокси «кого будить»: настоящий бенефициар = агент,
чей ЛУЧШИЙ op проходил через freed cell (reverse-index), а не географический сосед.
WAIT-anchor cluster: fulfill-A ~+1% (1 прогон), fulfill-B flat — маргинал. Отложены
(ALNS-default): #4 chain-repair кластера уже в ALNS (`run_set_chain` multi-order
push-repair); #3 WAIT-gate и #5/#6 targeted-sweeps/power-order трогают не-ALNS
`run_cluster_chain` / construction / serial-LNS — не MT-фазу флагмана. Сырьё:
`bench_results/29_wake_plateau_20260713/`, разбор — `loop_ideas/night_2026-07-13_campaign/task29_lns_plateau_tails.md`.

## 2026-07-17 — TASK 60 (planning-52): редизайн приоритета + multi-component LNS-метрика — ✅ arrive λ=0.5 (fulfill-A +5.4%)

Умбрелла-задача 60 (флаг юзера): (A) качественная формула приоритета, (B) метрика LNS из
нескольких членов. Полный журнал день-в-день —
[`loop_ideas/task60_priority_objective/JOURNAL.md`](../../../loop_ideas/task60_priority_objective/JOURNAL.md);
baselines-строки — [`baselines_solvers.md`](baselines_solvers.md) (5 секций TASK 60). Ветка
`planning-52/priority-objective-redesign`.

**Ключевая архитектурная находка:** взаимные члены по статичному снапшоту `pos_to_robot_`
интегрируются в `get_smart_dist_IMPL` (post-scale, доли HM-клетки) → член становится частью
`smart_dist_dp` → точное телескопирование и видимость флагманскому MT-LNS БЕСПЛАТНО (нулевые
новые read-сайты). Прежние OBJ_FOLLOW/OBJ_ARRIVE жили в `update_score`, который MT-LNS
игнорирует, — потому convoy был «недопроверен».

Команды (все fulfill-A: `--parallel 2 --threads 16`, 10k, real delay, guidance CONFIG =
ENABLE + PriorityField PROGRAM; dense: `--parallel 16 --threads 1`):
```
./scripts/run_remote.sh --scenarios fulfill-A -p… --planners EPIBTX PEPIBTX_LNS --env-sweep LORR_EPIBTX_OBJECTIVE_POWER_MODE=0,1,2
…то же --env-sweep LORR_EPIBTX_MOBJ_FOLLOW_LAMBDA=0.25,1.0 | _YIELD_=0.25,1.0 | _ARRIVE_=0,1.0
…флагман --env-sweep LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0,0.5,1.0,2.0 | 0,0.4,0.5,0.6 | 0,0.7,0.8,0.9,1.0
./scripts/run_remote.sh --scenarios dense --parallel 16 --threads 1 --env-sweep LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0,0.5
./scripts/run_remote.sh --scenarios fulfill-B --parallel 2 --threads 16 --planners PEPIBTX_LNS --env-sweep LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0,0.5
```

**Сводка (fulfill-A, флагман PEPIBTX_LNS; базы дня avg 23410 ±1.4%):**

| ось | результат | вердикт |
|---|---|---|
| objective_power uniform / floor 0.2 (гипотеза 58) | −1.2% / −3.4% (EPIBTX −1.3/−4.6%) | ❌ rank-градиент в LNS-цели ПОЛЕЗЕН |
| mobj_follow (convoy, впервые в MT-LNS) | −2.7..−3.9% | ❌ бонус входа в занятое = плотные хвосты |
| mobj_yield (бонус уступки) | −4.3..−4.4% | ❌ размывает distance-градиент |
| **mobj_arrive λ=0.5** | **avg 24674 (3 замера, разброс 2.6%) = +5.4%** | ✅ плато 0.5-1.0, правее не лучше (λ=1.0 avg +3.2%, разброс 8.2%) |
| dense-гард λ=0.5 (Σ50) | +0.39% (MAZE +3.1%) | ✅ не ломает |
| fulfill-B гард λ=0.5 | −0.16% | ✅ паритет |

**Причина по данным:** LNS-цель `Σ diff·power` считает «метры прогресса», а метрика
соревнования — ЗАВЕРШЕНИЯ; arrive-бонус (+λ HM-клеток за op, реально доводящую до цели)
выравнивает repair с целевой метрикой. Congestion-shaping члены (follow/yield) на warehouse
вредны — двигают агентов ради взаимности, а не завершений. Дисперсия включённых ячеек
(λ≥0.4: изредка «не заходит», +0.1% чтения на 0.4/0.7) выше базовой — механизм стоит
изучить (метастабильность доводки).

**Шип (обновлено 2026-07-17):** сначала per-map FULFILL_A, затем — по запросу юзера «включить
везде» — доизмерены orz/bos/iron (env-свип 0 vs 0.5, флагман): orz −0.13%, bos +0.23%, iron
+0.10% — все паритет. Полное покрытие без регрессий → `mobj_arrive_lambda=0.5` шипнут
**ГЛОБАЛЬНЫМ дефолтом kDefaults**, per-map FULFILL_A override убран. Env
`LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0` — аварийный тумблер. Compile-smoke подтвердил: CONFIG-дамп
simple = 0.5, 0 sched-errors, Σ в шуме. fulfill-C — единственная неизмеренная (протокол:
локально не гоняем; warehouse-родня A/B → ожид. нейтрал+). Не меряно: mobj_headon/congestion,
order_stuck/order_field (Часть A, default-off, код готов).

---

## 2026-07-19 — LEAD_STEP(X) фикс STEP-freeze через качество предсказания (planning-54)

**Проблема:** STEP и LEAD_STEP на fulfill-B **стохастически замерзают ~50% прогонов** (finished
~1-2k вместо ~36k; `dead_tick_fraction` 0.667, motion 0.10). Корень (2 самоусиливающихся цикла):
async-worker набирает фоновое время ТОЛЬКО пока флот движется. Чуть встал → тики пустые → worker
голодает → executor блокируется ~250ms > move_tl → Simulator штампует dead-тик → флот стоит →
каскад. **Триггер** = warmup-divergence: predicted-план мимо факта у ~98% агентов (но малый — ~1
клетка). Здоровый прогон переживает спайк, замёрзший — стойлит и сваливается в «красный цикл».

**Divergence-инструментация** (per-boundary stepPlanner-событие в out.json, `executor_dispatch.cpp`):
`pred_pos_miss` (клетка≠predicted), `pred_dir_miss` (ориентация≠predicted), `pred_node_miss`
(вершина (клетка,ori)≠predicted = pos OR dir), `pred_manhattan_sum/max`, `predict_compared`.
Считаются в [PRED]-блоке: `step_async_last_predicted()` (S_L = что планер предсказал на launch) vs
actual в момент boundary (plan-use). STEP → предсказание на period; LEAD → на X (короче горизонт).
SYNC не эмитит (solve на факте → 0). Экстрактор: `scripts/extract_step_metrics.py`. Сырьё:
`loop_ideas/lead_step_flagship/runs/leadx_predictor/*.csv`.

**Команда:** `run_remote.sh --scenarios fulfill-B --env-sweep LORR_PLANNER_MODE=LEAD_STEP
--env-sweep LORR_STEP_LEAD_TICKS={1,2,3} --env-sweep LORR_PREDICT_DELAY_MODEL={SMART,PESSIMISTIC,
OPTIMISTIC} --steps 10000 --parallel 2 --threads 16` (sync-resolve OFF; fulfill-B ac=3, флагман
PEPIBTX_LNS). Steady-state метрики (skip warmup 20 boundary'ев):

| X | predictor | finished | pos% | dir% | node% | manhattan | block_ms |
|--:|---|--:|--:|--:|--:|--:|--:|
| 1 | SMART | 36015 | — | — | **0.5** | 0.00 | — |
| 1 | PESSIMISTIC | 35777 | — | — | **0.5** | 0.00 | — |
| **2** | **SMART** | **36719** | 1.1 | 0.1 | **1.2** | 0.011 | 71 |
| 2 | PESSIMISTIC | 36701 | 1.1 | 0.1 | 1.2 | 0.011 | 71 |
| 2 | OPTIMISTIC | 36705 | 1.6 | 0.1 | 1.7 | 0.016 | 70 |
| 3 (=STEP) | SMART | 36427 | 1.7 | 0.1 | 1.8 | 0.017 | 0 |
| 3 | PESSIMISTIC | 36443 / **1853**❄️ | 2.1 | 0.1 | 2.3 | 0.021 | 0 |
| 3 | OPTIMISTIC | **1373**❄️ | 8.7 | **30.8** | 39.5 | 0.087 | 149 |

**Выводы:**
1. **Меньше X → точнее предсказание** (короче горизонт): node_miss 0.5% (X=1) → 1.2% (X=2) → 1.8-2.3%
   (X=3). Прямая зависимость.
2. **X=2 надёжно здоров** (5/5 ячеек за 2 прогона), throughput 36.7k — **ВЫШЕ STEP ~36k**. **X=3 (STEP)
   = зона стохастического freeze** (замерзали PESS и OPT в разных прогонах).
3. **Предикторы: SMART ≈ PESSIMISTIC << OPTIMISTIC (худший).** OPTIMISTIC (delay снимается сразу →
   перепрыгивает агента) даёт больше divergence и мёрз на X=3. **Выбран SMART** — `predict_smart_delay_left`
   ([:4603](../../src/executor/executor_dispatch.cpp:4603)) оценивает остаток delay из бракета
   `[delay_min, delay_max]` + age (середина бракета − прошедшее), т.е. адаптивен; PESSIMISTIC=фикс `ac+1`,
   OPTIMISTIC=`0`.
4. **Сигнатура freeze: `dir_miss` взрывается 0.1%→30.8%** (в gridlock'е агенты крутятся на месте,
   упёрлись) — диагностический маркер; у живых divergence почти весь позиционный (pos>>dir).

**Вердикт:** фикс STEP-freeze **БЕЗ костыля** = **LEAD_STEP X=2 + SMART** (надёжно, throughput выше STEP).
Костыль-альтернатива sync-resolve (`LORR_STEP_SYNC_RESOLVE_DIV=30`, пересчёт на факте) тоже гасит, но
выбрасывает worker-план. **Осталось:** кросс-мап свип (fulfill-A/iron/orz/bos/rand) — подобрать X per-map,
затем дефолт. Развилка 2 (warm-start + LNS-подгонка) — todo/63. Разбор: `loop_ideas/lead_step_flagship/
campaign_results.md`.

### Кросс-мап свип X per-map (2026-07-20, planning-54) — флагман PEPIBTX_LNS + SMART, 2 сэмпла

Свип `LORR_STEP_LEAD_TICKS`=0..ac на **флагмане** (не plain!), SMART зафиксирован, 10k, real delay,
per-scenario budget, threading по карте, div-метрики (steady, skip 20 warmup). Endpoint X=ac ≡ STEP,
X=0 ≡ SYNC. Сырьё: `runs/<map>_<date>/`. **finished (avg 2 сэмпла) + node_miss@best + freeze-вердикт:**

| карта (ac, threading) | X=0 SYNC | X=1 | X=2 | X=3 | X=4 | X=5 STEP | best X | STEP-freeze? |
|---|--:|--:|--:|--:|--:|--:|--|--|
| fulfill-A (5, p2t16) | 8752 | 15654 | 15339 | 16556 | 24634 | **23912** | STEP (X4≈5) | нет (пик STEP) |
| fulfill-B (3, p2t16) | 33459 | 36015 | **36719** | 35868/1853❄️ | n/a | n/a | **X=2** | **ДА (X=3)** |
| rand-A (5, p16t1) | 3191 | 13848 | 12100 | 13342 | 19377 | **19048** | STEP (X4≈5) | нет |
| bos (3, p2t16) | 16552 | **16730** | 16672 | 16331/6369❄️ | n/a | n/a | **X=1** | **ДА (X=3)** |
| iron (3, p1t30) | 2135 | 2551 | **22314** | 6113❄️/21577✓ | n/a | n/a | **X=2** | **ДА ~50% стох** |

**Паттерн (3 карты из 5):** на **fulfill-B / bos / iron** STEP-эндпоинт (X=ac) **стохастически мёрзнет**
(dead-tick: node_miss 4→40%, block>move_tl), а **mid-X LEAD стабилен** и не ниже по throughput. Лучший
mid-X = минимальный X, где divergence ещё низкий И LNS-портфель успел построиться:
- **fulfill-B → X=2** (36.7k > STEP, node_miss 1.2%);
- **bos → X=1** (16.7k, node_miss 1.0%, throughput-плато на X≤2);
- **iron → X=2** (22.3k; X=0/1 structural-коллапс — iron требует forward-roll для de-congest, node_miss
  низкий но congested; X=3 freeze).

**НЕ-кандидаты:** **fulfill-A** и **rand-A** — STEP-эндпоинт (X=4≈5) пик, budget-bound, не мёрзнет →
остаются STEP. (rand X=0 SYNC=3.2k = SYNC·d4-коллапс config.hpp:3079, не freeze.) ⏳ orz / maze-A,B /
room-A,B — pending.

## 2026-07-20/21 — planning-55: полный mode/X-свип на deadline-модели + фикс LEAD-коллапса + World-MT ✅

**Кампания:** перемерить per-map оптимум оси SYNC_STEP / LEAD_STEP(X) / STEP после
deadline-модели (PR#47) и валидировать не-прогнанные оверрайды 87a08c00. Журнал с
командами, полными таблицами и механизмами — `loop_ideas/lead_step_flagship/
next_campaign_mode_x_sweep.md`; baselines — `baselines_modes_depth.md` §planning-55;
сырьё — `bench_results/modex_sweep_2026-07-20/` (корень репо).

**Матрица:** 10 карт × {SYNC, LEAD X∈адекватная сетка по ac, STEP}, флагман CONFIG,
10k тиков, real delay, threading по картам. Ключевые числа — в baselines-таблице.

**Итоги по картам (сабмит):** малые maze-A/B + room-A/B — SYNC подтверждён (maze-A +5%,
room-A +11.2%, room-B +6.8% над STEP; приор «SYNC-выигрыш = артефакт budget-модели»
ОПРОВЕРГНУТ); rand-A — LEAD X4 = точный паритет STEP (19274 vs 19274.3), оверрайд
валидирован; fulfill-A — STEP разгромно (24.7-25.1k vs LEAD-best 15.4k, SYNC 9.2k);
fulfill-B — STEP (36.4k); iron — STEP (22.3k; SYNC на deadline-модели 19.5k, не 2.1k
как на budget); bos — **откат LEAD X2 → STEP** (X2 коллапсил −34%); orz — **откат
LEAD X1 → STEP** (STEP=8270 здоров, X1=7360 −11%).

**Найден и вылечен баг deadline-модели: cold-start-замок LEAD X=period−1** (bos/fulfill-B/
orz X2 → dead=1/period, worker не запускался ни разу за прогон; fulfill-A X4 то же).
Механизм: sync-solve первого boundary > move_tl → Simulator глотает k тиков без вызова
executor'а → точечный launch-гейт `(t+X)%period==0` теряет launch-тик t≡1 → LEAD-only
sync-fallback на каждом следующем boundary снова его глотает → замок. Фикс: (1) оконный
**catch-up launch** (`LORR_STEP_LAUNCH_CATCHUP` default ON) — launch на первом живом тике
окна [boundary−X, boundary) с усечённой глубиной; (2) **sync-fallback default OFF**
(`LORR_STEP_LEAD_SYNC_FALLBACK`) — LEAD на miss едет по stale, как STEP. Валидация:
bos X2 10997→16549, fulfill-B X2 17986→36415, fulfill-A X2 dead 0.039→0.001; STEP без
регрессий (fulfill-A 25053 — лучший сэмпл).

**World-MT (запрос юзера):** параллелизация World-операций launch-тика
(`utils/parallel_for.hpp`, scope-гейт только main-launch — thread-identity защиты HM) +
flat epoch-структуры вместо unordered_map в оракуле и validate. fill_robots 8.2→2.1ms;
predict — см. финальный замер в журнале кампании.
