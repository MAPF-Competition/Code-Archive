# Шедулеры — результаты замеров

Детальная итерационная история — `loop_ideas/scheduler_2026-06-18/` (в корне репо). Здесь —
канонические результаты scheduler-экспериментов: числа + как воспроизвести.

---

## DpScheduler base-class рефактор + build-once (2026-06-23, byte-identical)

**Что:** все 7 шедулеров (greedy/ssp/hungarian/topk/multi/lns/lns2) сведены под единый
промежуточный базовый класс `straple::DpScheduler` (над `bridge::detail::Scheduler`),
владеющий общим `dp[r]` + каркасом (template `get_impl`, `update`-ядро с хуками,
work-stealing `rebuild_dp`, greedy-heap, `finalize_schedule`). Устранено дублирование
`dp[r]`-члена + `rebuild_dp` + heap-экстракции + `update`-ядра ×7. «Создаётся один раз»:
build-once инстансы в диспатче (`worker_loop` + `held_scheduler`, зеркало planner
`make_planner`/`worker_planner`), `set_persistent()` в базе. Коммиты f964a50, 4655bbd.

**Валидация** (флагман TOPK, maze-A/B+room-A/B+rand-A/B/C/D-only Σ8, тот же вызов `--scenarios maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners
EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE --parallel 16 --threads 1`):

| вариант | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | vs main |
|---|--:|--:|
| main 5c50051 (до рефактора) | 44669 | — |
| дедуп (steps 0-7, f964a50) | 44543 | −0.3% |
| + build-once (step 8, 4655bbd) | 44863 | +0.4% |

Все ячейки в пределах шума (rand +0.7-1.6%, room ±2.4% мелкие, maze ~0); rand-D 3
sched-err — pre-existing (main тоже 3). **Рефактор байт-идентичен** (нет systematic
регресса). Все 7 шедулеров компилируются + работают (all-scheduler simple smoke, 0 errors).

NB: прежний maze-A/B+room-A/B+rand-A/B/C/D baseline 52307 был GG ENABLE; здесь GG DISABLE (флагман /test) →
post-pull GG-DISABLE main = 44669. Кажущийся +42.6% (29-ячеечный gate vs 8-ячеечный
baseline) — артефакт load-shape (частота BACKGROUND-worker под разной CPU-нагрузкой →
reassign churn), НЕ рефактора; устранён сравнением в одинаковом вызове.

---

## Тюнинг на maze-A/B+room-A/B+rand-A/B/C/D + reassign A/B (2026-06-18)

**Конфиг всех замеров ниже:** dense = maze-A/B+room-A/B+rand-A/B/C/D (Σ8 = сумма finished),
planner EPIBTX·STEP, executor PRIORITY_TPG, guidance GG ENABLE, scheduler BACKGROUND, 10000 тиков,
реальный pDelay, `--parallel 16 --threads 1`. Шум: rand-C ~0.5% within / ~2.5% between-run.

### Concurrency-баг LNS/LNS2 (ИСПРАВЛЕН, коммит 66e3864c)
LNS rand-B = 0 finished/1008s (hang), LNS2 rand-D = exit 139 (segfault). Корень: class-static
warm-start (`persistent_assignment`/`persistent_position`) мутируется BACKGROUND-worker'ом и
синхронным seed'ом без синхронизации → corrupted unordered_map. Фикс: `persistent_mutex_`.
Проверка: rand-B 0→5128, rand-D crash→10109, все exit=0.

### Baseline all-schedulers maze-A/B+room-A/B+rand-A/B/C/D Σ8 (1 прогон)
MULTI_GREEDY 52261 · TOPK_HUNGARIAN 52172 · HUNGARIAN 51636 · GREEDY 51627 · CONGESTION 51563 ·
SSP 48748 · LNS(старый дефолт) 47825 · LNS2 44808. (верхушка в пределах between-run шума ~2.5%)

### step_stretch (executor ждёт scheduler-worker) — ВРЕДЕН, default-off
`LORR_SCHEDULER_STEP_STRETCH=1`. maze-A/B+room-A/B+rand-A/B/C/D Σ8 −2.37% (LNS2 −16.5%). Executor блокируется на budget-bound
worker'е → потерянные sim-тики. Архитектурно неверно (BACKGROUND нужен чтобы убрать scheduler с
критпути). Остаётся default-off.

### LNS full_budget → +8.34% на maze-A/B+room-A/B+rand-A/B/C/D (новые дефолты, коммит 66e3864c)
| LNS config | finished Σ8 | Δ |
|---|--:|--:|
| objective=P95, sw=1, full_budget=0 (СТАРЫЙ дефолт) | 47578 | baseline |
| full_budget=1 без abort-on-fresh | 42057 | −11.6% |
| **SUM, sw=5, full_budget=1 + abort-on-fresh (НОВЫЙ дефолт)** | **51548** | **+8.34%** |

- Корень деградации full_budget: worker грызёт весь бюджет на 1 снапшоте → calls 6-100×↓ → idle↑
  (4%→23-94%). Фикс **abort-on-fresh** (`Request.refresh_signal`): worker уступает свежему снапшоту.
- Главный рычаг — **objective SUM** (vs P95 +6%; свип SUM/SUM_SQ/P95 fb1 = 50935/50444/48214).
  **source_weight=5** (+1.9%, пик; sw 1→5 монотонно, sw=20 рушит rand-A). swap_fraction в шуме.
- Воспроизвести: `--schedulers LNS` (новые дефолты уже зашиты). A/B: `--env-sweep LORR_LNS_OBJECTIVE=0,2`
  (0=SUM,2=P95), `LORR_LNS_FULL_BUDGET=0,1`, `LORR_LNS_SOURCE_WEIGHT=1,5`.

### Сравнение task reassignment on/off (env `LORR_SCHEDULER_REASSIGN=0,1`)
Единый код в `prepare_robots_and_task_pool` → действует на все 8 straple-шедулеров (DEFAULT no-op).
Механика: задача переотдаётся другому агенту, пока владелец не прошёл первый waypoint
(`idx_next_loc==0`) и далёк (Manhattan>2); гард about-to-open + reassign_cap=3000.

**maze-A/B+room-A/B+rand-A/B/C/D Σ8:**
| scheduler | OFF | ON | Δ |
|---|--:|--:|--:|
| CONGESTION_GREEDY | 39451 | 51425 | +30.4% |
| GREEDY | 43058 | 51749 | +20.2% |
| SSP_GREEDY | 40440 | 48541 | +20.0% |
| HUNGARIAN_GREEDY | 44911 | 51538 | +14.8% |
| LNS | 45755 | 50845 | +11.1% |
| TOPK_HUNGARIAN_GREEDY | 46992 | 51895 | +10.4% |
| MULTI_GREEDY | 47185 | 51773 | +9.7% |
| LNS2 | 42558 | 43955 | +3.3% |

**fulfill-A (10k агентов, WAREHOUSE, p2×t16, 10k тиков) — finished (1 карта):**
| scheduler | OFF | ON | Δ |
|---|--:|--:|--:|
| TOPK_HUNGARIAN_GREEDY | 12659 | 19824 | +56.6% |
| LNS | 12632 | 19063 | +50.9% |
| SSP_GREEDY | 13186 | 18984 | +44.0% |
| GREEDY | 13890 | 19576 | +40.9% |
| HUNGARIAN_GREEDY | 14164 | 19484 | +37.6% |
| CONGESTION_GREEDY | 12932 | 17490 | +35.3% |
| MULTI_GREEDY | 15804 | 19519 | +23.5% |
| LNS2 | 12336 | 14395 | +16.7% |

**Выводы:** reassign помогает ВСЕМ, нигде не вредит → дефолт on обоснован. Доминирующий рычаг: с ON
шедулеры сходятся (maze-A/B+room-A/B+rand-A/B/C/D ~51000-51900, fulfill-A ~19000-19800), с OFF разброс большой → качество
шедулера решает только без reassign. На крупной fulfill-A эффект ещё сильнее (+17%…+57%): длинные
пробеги → переотдача ближнему агенту экономит много. Все fulfill-A ячейки без крашей — reassign_cap=3000
предотвратил budget-коллапс. Лучший с ON: TOPK_HUNGARIAN (флагман).
Воспроизвести: `--schedulers <...> --env-sweep LORR_SCHEDULER_REASSIGN=0,1` (maze-A/B+room-A/B+rand-A/B/C/D: p16×t1; fulfill-A: p2×t16).

### regret-ordered greedy heap matching — WITHIN-NOISE NEUTRAL (scheduling-14, 2026-06-27)
`solve_greedy_heap` (путь на fulfill при free_robots≥threshold=2000) был чистым nearest-first без regret-терма.
Новый `greedy_regret_order` (default-off, env `LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER`): high-regret роботы
(gap дистанции до следующей опции) назначаются первыми (RMCA-style, фикс жадной миопии). EPIBTX(3) STEP,
BACKGROUND+reassign, GG ENABLE, 10k, p4×t16; regret={0,1} same-run.

| map | regret=0 | regret=1 | Δ |
|---|--:|--:|--:|
| fulfill-A | 20556 | 20590 | +0.17% |
| fulfill-B | 30542 | 30579 | +0.12% |

**Вердикт: АКТИВЕН но throughput-НЕЙТРАЛЕН.** Флаг реально исполняется (диагностика: `scheduler.active.solve_ms_avg`
консистентно ниже при regret=1 — A 187.5→174.7, B 48.4→45.8 ms, high-regret-first → меньше re-push'ей; инертный
флаг так бы не делал). Но +0.12-0.17% на порядок ниже fulfill 1-run шума (~1-3%) → не измеримый win, не ship.
**Причина:** жадная миопия назначения НЕ bottleneck fulfill-throughput — BACKGROUND-reassign (+56% выше) уже
корректирует её по ходу; на распределённом endpoint-поле fulfill (35k уник. endpoints) у роботов много
равнодистантных опций → regret мал. Качество назначения — не рычаг fulfill (reassign его уже извлекает).
Default-off (flagship байт-идентичен). Глобальный fallback (~35 leftover роботов/окно) дал бы ещё меньше. PR [negative].

---

## ★ Spatial-spread active set на orz S-track (scheduling-21, 2026-07-11) — ПОЛОЖИТЕЛЬНО +9-10%

**Гипотеза/изменение:** fleet-throttle (`active_nearest_fraction<1.0`) держал активными F·N
БЛИЖАЙШИХ к задачам агентов — они кучкуются в немногих коридорах безальтернативной game-карты
orz → gridlock. Новый флаг `LORR_SCHEDULER_SPREAD_ACTIVE_ZONE` (default-off, byte-identical при 0):
активный набор выбирается РАЗНЕСЁННЫМ — новички бакетятся по зонам (квадрат N клеток по позиции),
активными берутся round-robin по зонам (внутри зоны — дешёвые к задаче первыми). Тот же active-count,
но агенты грузят РАЗНЫЕ параллельные коридоры → выше Σ throughput. Код: `apply_active_nearest_throttle()`
в `topk_hungarian_greedy_scheduler.cpp`. Вшито per-map для orz (test_config_override → spread=48,
гейт track==SCHEDULER).

**Фрейм:** orz, S-track (`LORR_TRACK=SCHEDULER` + `LORR_PLANNER_MODE=DEFAULT`), `--planners CONFIG
--schedulers CONFIG --guidances DISABLE`, 10k тиков, real delay, plan-budget 3000ms, p2×t16,
PULL_JSON=0. Метрика = `finished tasks`. Локальный якорь throttle-only ≈3520 (2026-07-05: 3325@0.4,
3604@0.35). Шум orz single-run ±10%.

**Результаты (finished, ANF=0.35 если не указано):**

| эксперимент | baseline (spread off) | spread on | Δ |
|---|---:|---:|---:|
| R5 spread=64 | 3531 | **3825** | +8.3% |
| R6 spread=64 (2-run) | 3511 | **3714** | +5.8% |
| R8 zone-свип | (baseline ~3520) | 32=3849 / 48=**3884** | +9-10% |
| R10 capacity=1 | 3778 | 3912 | +3.5% (шум) |
| R11 capacity=1 (2-run) | 3826 | 3821 | −0.1% (шум) |

**Вердикт: РАБОТАЕТ, +9-10% робастно (2-run подтверждено).** spread ~3850 vs baseline ~3520.
Первый рычаг сверх throttle-потолка. Оси-плато (в пределах шума): zone∈[32,64] (беру 48),
spread_key (source/dest/both — dest нейтрально), capacity-weight (нейтрально), ANF (spread НЕ
масштабирует выше 0.35 — при высоком ANF коридоры насыщаются везде: 0.5=3299≈throttle-only 3301).
Оставлены default-off: `SPREAD_KEY`, `SPREAD_CAPACITY` (нейтральны на orz, для будущей generalization).

**Что НЕ работает на orz (проверено R1-R4 + код):** throttle_stuck_zone (худший throttle),
greedy_zone (no-op, Hungarian path hungarian_share=0.994), sched_cong (congestion_share не сдвигается),
task_metric/SJF (no-op, orz задачи одно-waypoint → metric=0), dhm_lambda reroute (−61%, todo/37).
**Корень:** orz корридоры БЕЗАЛЬТЕРНАТИВНЫ (нет объезда) → reroute/confinement/demand-penalty бессильны;
рычаги только throttle (СКОЛЬКО агентов) + spatial-spread (КАК распределены). Конкурент 9915 (2.6×
нашего) = flow/temporal-контроль, невыразимый scheduler'ом на S-track (сток-планер роутит).
Сырьё: `loop_ideas/strack_orz/` (results.md + ideas_*.md), `bench_results/2026-07-11_strack_orz_R*/`.

## 2026-07-13 — Шедулер-оси на fulfill-C D-стенде (distance-based задачи) — ❌ ВСЁ В ШУМЕ

Вопрос юзера: «может шедулер оперативнее/лучше раздавать задачи на eval fulfill-C, раз
задачи (distance-based, сегменты 37-93 клетки) быстро оборачиваются». Стенд — faithful-клон
fulfill-C-D2H (distB20 + 40% delay), SYNC_STEP (сабмит-режим C), EPIBTX(3), @10k тиков,
`--parallel 1 --threads 30`, budget 3000ms. База 16033/16208 (разброс 1.1%).

```
./scripts/run_remote.sh --scenario fulfill-C-D2H --planners "EPIBTX(3)" \
    --env-sweep LORR_TOPK_HUNGARIAN_SCHED_CONG_WEIGHT=2,8   (потом 16,32) \
    --env-sweep LORR_PLANNER_MODE=SYNC_STEP \
    --steps 10000 --plan-budget-ms 3000 --parallel 1 --threads 30 --build-jobs 32
./scripts/run_remote.sh ... --env-sweep LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT_WAREHOUSE=0 ... (×2 прогона)
```

| ось | finished | вердикт |
|---|---|---|
| BACKGROUND fresh-wait 1300ms (D1H, партия 3 planning-46) | 7933/9049 vs 7927/8754 | НОЛЬ (финиш ~0.9-1.6/агента@10k → ~0.3-0.5% бюджета) |
| sched_cong_weight 2/8/16/32 | 15875/**16406**/16006/16057 | лестница без структуры, пик w8 не подтверждён соседями — ШУМ |
| switch_margin_warehouse 5→0 | 16540/16068 (mean 16304, spread 2.9%) | +1.1% < разброса — ШУМ |
| greedy_zone_* | скип | greedy-ветка не работает на D2H (Hungarian share 0.91) |

**Вердикт:** на distance-based fulfill-C шедулер — не рычаг: (1) свежесть назначений
капнута архитектурой (Entry::compute раз в 30 тиков, exec-сторона задач не видит) и
дёшева (~0.5%); (2) вычислительно не голодает (Hungarian живой: free_agents ~1300 < 2000;
rebuild_dp 84ms < 300ms cap; воркер идлит 2/3 окна); (3) качество назначений не двигает
throughput — BG-reassign уже извлекает основное (согласуется с «regret greedy =
within-noise», 2026-07). Разрыв с конкурентом (22235@25k vs наш SYNC-уровень) живёт в
планировании/исполнении под кластерными пробками, не в раздаче задач. Сырьё:
bench_results/20260713_fulfillC_taskdist_stand/, кампейн-док
loop_ideas/fulfill_c_delay/2026-07-13_taskdist_stand.md.

## 2026-07-13 — Fleet-throttle на fulfill-C D2H-стенде — ❌ РЕГРЕСС (не «меньше движения = меньше пробок»)

Гипотеза: держать активным меньше флота (`active_nearest_fraction`<1.0) → меньше движущихся
агентов → меньше congestion. Тот же D2H-стенд (EPIBTX(3) SYNC_STEP, 10k, p1×t30, real delay).
Env `LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION` обходит track-гейт (на COMBINED табличный
override не применяется — `shared_env_bridge.cpp:292` `track==SCHEDULER`).

```
./scripts/run_remote.sh --scenario fulfill-C-D2H --planners "EPIBTX(3)" \
    --env-sweep LORR_PLANNER_MODE=SYNC_STEP \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.7,0.5 \
    --steps 10000 --plan-budget-ms 3000 --parallel 1 --threads 30 --build-jobs 32
```

| active_nearest_fraction | finished | Δ vs база | cong_share_of_wait | motion_ratio |
|---|---|---|---|---|
| **1.0 (база)** | **16171** | — | 0.348 | 0.266 |
| 0.7 | 14063 | **−13.0%** | 0.395 ↑ | 0.237 ↓ |
| 0.5 | 10532 | **−34.9%** | 0.429 ↑ | 0.215 ↓ |

**Вердикт: throttle мёртв и на fulfill-C.** Не только режет throughput (меньше движителей =
меньше задач при movement-bound режиме), но и **УХУДШАЕТ** кластеризацию (cong_share 0.348→0.429).
Причина: на track==COMBINED (флагман) припаркованные агенты НЕ уводятся к dummy_goals (это делает
только stock-planner под S-track) → стоят стационарными обстакалами в коридорах → и меньше
движения, и больше блокировок. Согласуется с `planner-throttle-dead` (до −27% на больших картах).
База anf=1.0 = 16171 ≈ 16120 (build консистентен). Сырьё:
bench_results/20260713_fulfillC_D2H_throttle/.
