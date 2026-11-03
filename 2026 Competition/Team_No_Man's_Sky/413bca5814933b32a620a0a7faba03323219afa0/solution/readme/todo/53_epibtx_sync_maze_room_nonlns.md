# 53. EPIBTX(4) SYNC на maze-A/B, room-A/B — не-LNS рычаги (+ A/B variant-датасет)

**Статус:** в работе (спланировано + база и 2 замера сделаны ЛОКАЛЬНО). Родня:
[47](47_reassign_task_switch_penalty.md) (switch-margin), [52](52_competitor_score_gap.md)
(maze-A/B/room-B — целевые closed-карты), [41](41_pertick_dense_analysis.md) (depth=4),
[48](48_priority_field_eval_check.md) (maze priority field).

**Цель:** поднять finished на четырёх eval-задачах **maze-A, maze-B, room-A, room-B** для
планировщика **plain EPIBTX** — БЕЗ LNS-операций (задача 52 явно называет maze-B −0.035,
room-B −0.067, maze-A «добить 197→199»). База зафиксирована: **EPIBTX depth 4, SYNC_STEP**.

> ⚠ **Всё ниже мерилось ЛОКАЛЬНО через `benchmark.py`** (по явному запросу юзера; проект
> обычно гоняется только через `run_remote.sh`). Локальный мак ≠ eval-стенд — переносы на
> сабмит проверять на сервере. Плюс: база **SYNC_STEP** противоречит текущему compile-дефолту
> (flip 2026-07-12 увёл maze/room-A/B в STEP), и тест на PLAIN EPIBTX ≠ флагман PEPIBTX_LNS.
>
> 🚨 **ГОРИЗОНТ (2026-07-13, planning-47): всё task-53 мерилось на 10000 тиков — НЕВЕРНЫЙ горизонт.**
> Eval скорит на табличных горизонтах: maze-A **5000**, maze-B **4000**, room-A **3000**, room-B
> **10000** (`test_system.md`). На 10000 finished завышен ×1.6-4 vs eval. Сабмит #71 = **plain
> EPIBTX, SYNC_STEP (override maze/room), depth 3** (config.hpp:3031). Добавлен флаг **`--eval-ticks`**
> — гнать на eval-горизонте. Верификация (EPIBTX/SYNC/d3 + eval-ticks vs eval): room-A **781 vs 803
> (−3%)** ✅, maze-A 216 vs 197 (+10%), room-B 818 vs 919 (−11%), **maze-B 375 vs 233 (+61%)** ❌.
> **Delay-калибровка** (`--delay-scale K`, `bench_results/task53_delaycal_20260713/`): maze-A
> калибруется на eval при **pDelay≈0.006 (K=20, vs JSON 0.0003)** → eval-delay реально выше плейсхолдера;
> НО maze-B при том же K ещё +43% (для 233 нужен ~K70, что увёл бы maze-A в −24%) → **единого delay нет,
> maze-B gap НЕ delay** (скрытые eval-инстансы либо code-vs-submit дрейф — отдельная причина). eval-match
> для maze: `--eval-ticks` + опц. `--delay-scale 20`; maze-B не воспроизводится. **ВЕСЬ дальнейший ресёрч
> на maze/room — С `--eval-ticks`; iter-1 негатив (op-shape) переизмерить.** Сырьё: `bench_results/task53_evalticks_20260713/`.

---

## 1. Инструментарий: A/B variant-датасет (ГОТОВ)

Генератор [`scripts/generate_ab_variants.py`](../../scripts/generate_ab_variants.py) — на каждый
эталон 4 варианта. **Ключевой инвариант:** `infer_test_type` ([info.cpp:344](../src/environment/info.cpp))
классифицирует тест по `(map, teamSize, action_cost)`, НЕ по имени файла. Поэтому варианты
сохраняют карту + N + agentCounter + delayConfig + старты агентов → наследуют тот же per-test
конфиг (MAZE_A/B, ROOM_A/B), меняется **только taskFile**:

| suffix | распределение | стрессит | avg errand | пул |
|---|---|---|---|---|
| `-1` | uniform 2-errand, seed a | канонический поток, свежий рандом | 2.0 | maze 2000 / room 3000 |
| `-2` | uniform 2-errand, seed b | ось шума (seed-variance) | 2.0 | 2000 / 3000 |
| `-3` | short-haul: delivery в BFS-дист ≤ R (8 maze / 14 room) | короткая длина пути, high turnover | 2.0 | 2000 / 3000 |
| `-4` | multi-stop: 3..5 errand'ов | длинные цепочки, длинный горизонт | ~4.0 | 2000 / 3000 |

Задачи циклятся `task_id % pool` ([TaskManager.cpp:192](../../src/TaskManager.cpp)) → пул не
«пересыхает»; пулы > ожидаемого finished, чтобы поток не повторялся в прогоне (кроме short-haul
room-A-3/room-B-3, где поток крутится ~2-6×). Заведены в benchmark.py: группа **`ab`** = 20
сценариев (4 эталона + 16 вариантов), + `maze-ab`, `room-ab`. Варианты изолированы от групп
`maze`/`room`/`dense` (`_AB_VARIANT_KEYS`). Анализаторы:
[`scripts/analyze_ab_step_sync.py`](../../scripts/analyze_ab_step_sync.py),
[`analyze_switch_margin.py`](../../scripts/analyze_switch_margin.py).

Базовые различия эталонов: A vs B на одной карте = разный **action_cost** (скорость робота).
maze-A ac10/5000t/3000budg, maze-B ac5/4000t/500budg; room-A ac3/3000t/600budg (poisson delay
pDelay0.01), room-B ac10/10000t/3000budg.

---

## 2. ГЛАВНЫЙ замер: STEP vs SYNC × depth {3,4,5} (ГОТОВ)

Команда (100% exit0, 120 ячеек): `benchmark.py --scenario-group ab --planners "EPIBTX(3)"
"EPIBTX(4)" "EPIBTX(5)" --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP --parallel 10 --threads 1`.
Сырьё: [`bench_results/ab_epibtx_step_vs_sync/`](../../bench_results/ab_epibtx_step_vs_sync/README.md).

**SYNC_STEP > STEP на всех 4 картах.** Per-(scenario,depth) победы: **SYNC 38 / STEP 15 / tie 7**
из 60. Средняя дельта SYNC−STEP: **d3 +5.2%, d4 +3.3%, d5 +1.1%**.
Нормир. эффективность (finished/best-в-сценарии): **d4·SYNC 0.974 ≈ d3·SYNC 0.970** ≫
d4·STEP 0.946 > d5·SYNC 0.945 > d5·STEP 0.934 > **d3·STEP 0.926**. → **лучшая единая политика
= depth 4 (или 3) + SYNC_STEP**; текущий compile-дефолт (d3·STEP на этих картах) — почти худший угол.

- **depth 5 не окупается**: solve ×5 (room-A d5 avg 5.1ms vs d3 1.0ms) при том же budget
  (budget_remaining ~284/600ms — НЕ упор в бюджет), finished ≤ d3/d4. Чисто алгоритмический минус.
- **maze-B эталон — STEP-коллапс на d3**: STEP 639 vs SYNC 889 (+39%).
- ⚠ Вывод на PLAIN EPIBTX; перенос на STEP-флагман PEPIBTX_LNS требует отдельного mode-свипа.

**Полная таблица finished** (d4, mode-победитель жирным) — см. `bench_results/ab_epibtx_step_vs_sync/`.
15/20 сценариев: лучший конфиг — SYNC.

---

## 3. Диагностика базы EPIBTX(4) SYNC (ГОТОВ — где бьётся)

| карта | motion% | congestion-wait% | planned_wait% | rot_oh | reassign% | боль |
|---|---|---|---|---|---|---|
| maze-A/B | 68-73 | **~97** | 9-12 | 0.3 | 46-66 | почти все wait = пробки/паровозики |
| room-A | **32-35** | 53 | **28-30** | **0.7** | 65-68 | планер сдаётся в WAIT, много крутит |
| room-B | 43-46 | 45 | 18-21 | 0.4 | 54-64 | то же, слабее |

room — где EPIBTX бьётся сильнее (едет треть времени). maze — упор в congestion.

---

## 4. REFRAME (код-карта 3 агентов, 2026-07-13): congestion-машинерия OFF на maze/room

Cost-функция `get_smart_dist_IMPL` ([epibtx_score.cpp](../src/planner/epibtx/epibtx_score.cpp))
на maze/room сводится к `HM(конец_опа→цель) + depth` + priority-вес `robot_power^3`
([epibtx.cpp:946](../src/planner/epibtx/epibtx.cpp), активен на maze/room). **Все congestion-термы
выключены по типу карты:**
- `dijkstra_lambda=6.0` НО `dijkstra_random_only=true` → DHM не считается (config.hpp:3140/3148);
- `stuck_lambda=3.0` НО `stuck_random_only=true` → stuck-penalty не читается (:3104/3108);
- `congestion_lambda=0` (нет map-гейта, :3083), anticipatory=0 (:3174);
- `dist_compress_random_only=true` — **включать НЕЛЬЗЯ**: на maze/room −30..−47% (:3060, landmine).

→ 97% congestion-wait эмерджентны из PIBT-push, **congestion-aware терма в стоимости нет**. Это
главная незанятая не-LNS поляна. GG активен через HM (weighted Dijkstra) на обеих картах.

---

## 5. Ранжированные не-LNS идеи

### Tier 1 — env-sweep, без пересборки, бьёт в измеренную боль

**И1. Анти-wait / анти-spin op-shape knobs** — ❌ **ПРОТЕСТИРОВАНО 2026-07-13 (planning-47), НЕГАТИВ.**
Свип `momentum_bonus=0.5` / `terminal_facing_bonus=0.5` / `leading_rotate_penalty=1` / `f_streak_bonus`
(screen 16 комбо + confirm {0,2,4,8}) на СЕРВЕРЕ, EPIBTX(4) SYNC / группа `ab`. Ни один knob не даёт
плюса вне шума (between-run Σ20 3.3%, short-haul -3 ±15-20%). `f_streak=4` дал +4.7% на 4 эталонах в
1 прогоне → при перезамере −3.8% (room-B ref +3.7→−16.6) — удачный розыгрыш. Механика срабатывает
(room-A rot_oh 0.63→0.53), но НЕ конвертируется в throughput → узкое место = congestion/thrash, не
op-choice на HM-ничьих. Разбор: `loop_ideas/ab_epibtx_sync/iter1_antiwait_antispin.md`, results.md
(2026-07-13), сырьё `bench_results/task53_iter1_antiwait_antispin_20260713/`. **Не повторять; все knobs
оставлены default-off.** (Не проверены: `gait_tiebreak`, `obj_arrive_bonus`, `idle_tail_penalty` — но
ожидание то же, механизм тот же — tie-break на ничьих.)

**И2. Включить DHM/congestion на maze/room = «сделать DHM».** Λ уже настроены, снять гейт:
`LORR_EPIBTX_STUCK_RANDOM_ONLY=0` (λ=3 готов), `LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY=0` (λ=6),
`LORR_EPIBTX_CONGESTION_LAMBDA>0` (нет гейта). Цель — 97% congestion-wait на maze. Риск средний:
гейт стоял true, т.к. penalty вредил orz; maze/room **не тестировали**. DHM-recompute MT (budget
40ms, every 5) → на single-thread покрытие тонкое, но graceful HM-fallback.

**И3. Свип `robot_power_exponent` {2,3,4,5}** — активен на maze/room, рулит резкостью приоритета
far-агентов в push → влияет на разбор пробок. Дешёвый env-sweep.

### Tier 2 — больше работы

**И4. GG (улучшить GG).** maze: программный `set_maze()` (80/20 flipped snake,
[graph_guidance.cpp:1170](../src/environment/graph_guidance.cpp)), исторически **+36% valid** на d3
(readme/guidance/results.md:100), НО **нет env-knob'ов** — тюнинг = править `set_maze()`
(SOFT_PENALTY=80/SOFT_OK=20) или подложить `guidance_graphs/maze-32-32-2.txt`. room: GG грузится из
`guidance_graphs/room-64-64-16.txt` (перекрывает set_room), эффект **не измерен** (старый ablation
невалиден из-за бага DISABLE) → ШАГ 0 = честно померить GG on/off на room. Дешевле файлов:
топологические passes (`LORR_GG_CONTRAFLOW_BUMP`, `_ONEWAY_ENABLE`, `_BRIDGE_BUMP`,
[shared_env_bridge.cpp:663](../src/bridge/shared_env_bridge.cpp)), все off.

**И5. `block_penalty_lambda>0`** (:726-791) — обход стоящих блокеров вбок (узкие maze-коридоры).
`admission_lambda` — осторожно: добавляет WAIT, бьёт против planned_wait на room.

---

## 6. Scheduler anti-thrash — ОТКРЫТАЯ ветка (ТЕСТИРОВАТЬ, не закрыто)

Гипотеза задачи [47](47_reassign_task_switch_penalty.md): reassignment 40-68% на maze/room →
committed-путь выбрасывается → развороты/петли. Механически подтверждено, но throughput пока не
двинулся — **это НЕ закрыто, протестирована лишь малая часть пространства.**

**Что уже прогнано (1 из 4 механизмов, грубые значения):** свип
`LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT={0,5,10,20,40}` на EPIBTX(4) SYNC / группа ab, 2 прогона
([`bench_results/ab_switch_margin{,_r2}/`](../../bench_results/ab_switch_margin/),
`scripts/analyze_switch_margin.py`): reassign режется **51%→21%**, но finished ~плоско — per-scenario
mean Δ m5 −0.66% / m10 +0.76% / m20 −0.15% / m40 −0.39% (в пределах шума), по Σ семейств лёгкий минус
(maze −3..−9%, room −0.5..−1.9%; maze-B-3 −22% @m20). ⚠ **но:** (а) грубая сетка — гипотеза 47 была
про **мелкие 1-5%**, ниже 5 не мерил; (б) только switch-margin, три других механизма НЕ трогал;
(в) maze base шумит ±22% between-run → сигнал ~1% там не разрешить.

**Что ещё надо протестировать (env-sweep поверх EPIBTX(4) SYNC / группа `ab`, без пересборки, 2 прогона):**

- **A1. Мелкий switch-margin** — `LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT={0,1,2,3,5,8}` (гипотеза
  47 = 1-5%; грубый свип 5-40 пропустил низ). Сменить задачу только если HM-выигрыш ≥N%.
- **A2. min-hold-ticks** (ДРУГОЙ механизм — время, не дистанция) —
  `LORR_SCHEDULER_REASSIGN_MIN_HOLD_TICKS={0,3,5,10,20,40}` (деф 0, config.hpp:3573). Не переназначать
  задачу моложе N тиков (cooldown). ⚠ тики масштабируются с action_cost (maze-A ac10: 10 тиков=1 действие;
  room-A ac3≈3) — интерпретировать с поправкой.
- **A3. ping-pong guard** — `LORR_SCHEDULER_REASSIGN_PINGPONG_GUARD={false,true}` (деф false, :560).
  Не возвращать агента на непосредственно-предыдущую задачу (гасит A→B→A). Самый дешёвый.
- **A4. Частотный лимит** — `LORR_SCHEDULER_REASSIGN_MAX_SWITCHES_PER_WINDOW={0,2,3,5,8}` (деф 0, :3577)
  при окне `LORR_SCHEDULER_REASSIGN_SWITCH_WINDOW_TICKS=50` (свипнуть и окно {30,50,100}). Ограничить
  частоту смен, не блокируя первую.
- **A5. about-to-open guard** — `LORR_SCHEDULER_BG_REASSIGN_GUARD={3,6,10,15}` (деф 6 — ЕДИНСТВЕННЫЙ
  живой анти-churn на maze/room сейчас). Прошлые данные: guard↑ = finished↓, но на THIS base (EPIBTX4
  SYNC) перепроверить. Низкий приоритет.
- **A6. Комбо** — после A1-A4 взять лучшее значение каждого и прогнать попарно (напр. мелкий margin +
  min-hold, или margin + ping-pong): 2-осевой env-sweep. Механизмы РАЗНЫЕ (дистанция/время/анти-осцилляция),
  могут складываться.
- **A7. На фоне planner-фикса** — после того как Tier-1 knobs (И1 анти-wait / И2 DHM) дадут плюс,
  ПЕРЕпрогнать лучший анти-thrash поверх: когда планер перестаёт плодить congestion, характер churn
  меняется — прошлый «нейтрал» может ожить (или наоборот).

**Методология (важно — иначе утонем в шуме):** судить по **Σ по семействам + стабильным вариантам
(-1/-2/-3/-4, крупные пулы)**, НЕ по эталонам maze A/B (N=50, ±22% between-run). room (N=200) надёжнее
maze. 2 прогона, сообщать разброс; финального кандидата — 2 прогона + явный вердикт «вне шума / нет».
Метрики-компаньоны: `scheduler.reassignment_rate` (должен падать) + `finished` (главное) +
`scheduler.reassign.*` (thrash-серии, задача 47).

---

## 7. Что НЕ делать (измеренные негативы)

- **dist_compress на maze/room** = −30..−47% (config.hpp:3060). Landmine.
- **active_nearest_fraction** — гейчен на `track==SCHEDULER`, на Combined-флагмане НЕ применяется
  (ANF=1.0 no-op, [shared_env_bridge.cpp:292](../src/bridge/shared_env_bridge.cpp)); S-track
  замеры крошечные и mixed (maze-A/room-A даже −). Низкий приоритет.
- **maze priority field** (30 клеток ×10) — на plain EPIBTX −3%/шум (задача 48).
- **stability_bonus (cost-discount анти-churn)** — REFUTED (bench6: подавление churn монотонно теряет
  throughput). Это НЕ про порог-на-APPLY механизмы A1-A6 выше (другой класс, ещё открыты).

---

## 8. Следующие шаги

1. **Батч анти-wait (И1)** — env-sweep `momentum/terminal_facing/leading_rotate/gait` (по одному +
   магнитуды) поверх EPIBTX(4) SYNC на группе `ab`, сравнить per-scenario vs база d4·SYNC. Самый
   чистый, бьёт в room (максимальная просадка). 2 прогона, сообщить разброс.
2. **Анти-thrash A1-A4** (§6) — мелкий margin / min-hold / ping-pong / freq-limit, каждый отдельно,
   затем A6 комбо. Судить по Σ семейств + вариантам, не по шумным maze-эталонам.
3. **Батч DHM-гейты (И2)** — `stuck_random_only=0`, `dijkstra_random_only=0`, `congestion_lambda>0`.
4. **robot_power_exponent (И3)** свип.
5. GG (И4): сначала room GG on/off (валидный замер), потом тюнинг файла / топ-passes.
6. A7 — лучший анти-thrash ПОВЕРХ planner-фикса (И1/И2), если те дадут плюс.
7. Что подтвердится вне шума локально — валидировать на сервере (перенос local→eval не гарантирован).

## Артефакты / якоря

- Идеи-разбор: [`loop_ideas/ab_epibtx_sync/iter1_ideas.md`](../../loop_ideas/ab_epibtx_sync/iter1_ideas.md).
- Сырьё CSV в репо НЕ хранится (bench_results gitignored) — воспроизводится командами выше
  (`--csv bench_results/ab_*/results.csv`), разбор скриптами `analyze_ab_step_sync.py` /
  `analyze_switch_margin.py`. Итоговые цифры транскрибированы в этой задаче и baselines_modes_depth.md.
- База конфига: `LORR_PLANNER=EPIBTX LORR_EPIBT_DEPTH=4 LORR_PLANNER_MODE=SYNC_STEP`, scheduler/
  executor/guidance = kDefaults. Cost-функция: `epibtx_score.cpp::get_smart_dist_IMPL`.
- Baselines (флагман, для сверки): maze-A ~407, maze-B ~931, room-A ~1365, room-B ~815.
