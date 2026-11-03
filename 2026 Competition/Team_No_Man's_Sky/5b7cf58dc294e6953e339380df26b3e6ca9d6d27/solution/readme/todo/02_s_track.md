# S-track: закрыть gap −1.05 vs соперник (orz + warehouse) — НОВЫЙ ПРИОРИТЕТ

**Факт (2026-06-11).** Последний коммит на **Scheduling Track** (#35 `961157b`, наш scheduler
TOPK_HUN BG+reassign на форсированном DEFAULT planner/executor) набрал **Total 5.295**. Соперник
на S-track — **6.345** (90013 tasks). Gap **−1.05**. Даже cherry-pick наших лучших S-track сабмитов
по картам (best-of-each = max #14/#35) = **5.499**, всё равно gap **−0.846**.

> Score'ы сравнимы напрямую — один `max_global` (сверено: соперник orz 8892/0.740 → max≈12016 ≈ наш
> pinned 12015; bos 7457/0.785 → 9499 ≈ 9501). На S-track сервер форсит `planner=DEFAULT`,
> `executor=DEFAULT`, `guidance=DISABLE` → **различает команды только scheduler**. Воспроизведение
> локально: `run_remote.sh ... --planners DEFAULT --schedulers <NAME> --executors DEFAULT --guidances DISABLE`.

| Map | #35 BG+reassign (последний) | #14 plain TOPK_HUN (наш best) | Соперник | gap (наш best → соперник) |
|---|---:|---:|---:|---:|
| **orz**       | 3202 / 0.267 | 2825 / 0.235 | 8892 / **0.740** | **−0.473** ◄ 56% всего gap |
| **fulfill-A** | 7182 / 0.370 | 8370 / 0.432 | 12107 / **0.625** | **−0.193** |
| **fulfill-C** | 3675 / 0.211 | 4642 / 0.266 | 6305 / **0.362** | **−0.096** |
| **fulfill-B** | 15858 / 0.235 | 21563 / 0.320 | 26874 / **0.398** | **−0.078** |
| room-B        | 571 / 0.599 | 538 / 0.565 | 629 / **0.660** | −0.061 |
| rand-A        | 7140 / 0.699 | 6817 / 0.667 | 7522 / **0.736** | −0.037 |
| iron          | 17049 / 0.241 | 17171 / 0.243 | 19639 / **0.278** | −0.035 |
| bos           | 7883 / **0.830** | 7599 / 0.800 | 7457 / 0.785 | **+0.045** ✅ |
| room-A        | 330 / **0.392** | 315 / 0.375 | 287 / 0.341 | **+0.051** ✅ |
| maze-A        | 141 / **0.762** | 137 / 0.741 | 136 / 0.735 | +0.027 ✅ |
| maze-B        | 166 / 0.689 | 161 / 0.668 | 165 / 0.685 | +0.004 ✅ |
| **Total**     | 63197 / **5.295** | 70138 / **5.310** | 90013 / **6.345** | best-of-each −0.846 |

**Где режемся (по убыванию вклада в gap): `orz −0.47`, `fulfill-A −0.19`, `fulfill-C/B −0.17`.**
orz+fulfill = ~85% всего отставания. Где выигрываем: bos, room-A, maze-A (мелочь, +0.13 суммарно).

### Корневая причина (verified по коду, 2026-06-11)

1. **На больших картах флагман TOPK_HUN — это голый greedy heap, не Hungarian.** `solve()`
   ([`topk_hungarian_greedy_scheduler.cpp:744`](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp:744))
   гейтит Hungarian за `n < threshold`, `threshold=2000` ([`config.hpp:1371`](../../src/utils/config.hpp:1371)).
   Hungarian реально включается лишь на **5 малых** картах (rand-A 1500, room-A/B 200, maze-A/B 50).
   На **6 больших** (bos 2000 — не `<2000`, orz 4000, fulfill-A/C 10000, fulfill-B 5000, iron 10000) —
   всегда `solve_greedy_heap` ([:683](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp:683)),
   т.е. edge-first жадность с `source_weight=5`. Именно эти большие карты (orz+fulfill) — наши дыры.
2. **Cost-метрика congestion-blind.** `get_dist = sw·hm(robot→wp0) + Σ hm(wp_{i-1}→wp_i)`
   ([:100-128](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp:100)) — каждый (r,t)
   оценивается изолированно, без терма пересечения/загрузки. На orz-коридорах и warehouse-аислах
   greedy сгоняет агентов к целям за одними и теми же чокпойнтами.
3. **DEFAULT planner НЕ может это починить.** Он берёт `goal_locations.front()` как фиксированную цель
   и только congestion-routes (Frank-Wolfe + PIBT) — пере-выбрать **цель** не может. → плохое
   назначение производит заторы, которые роутер не разрулит за бюджет. Это и есть парадокс orz: наш
   EPIBTX-флагман на full-track держит orz LH (12015/1.000), потому что **сам** перевыводит цели
   совместно с движением; форсированный DEFAULT planner — заложник destination-выбора scheduler'а.
4. **BG+reassign (kDefaults) РЕГРЕССИРУЕТ на S-track.** `mode=BACKGROUND`+`enable_reassign=true`
   ([`config.hpp:1314,1424`](../../src/utils/config.hpp:1314)) churn'ит цели каждое окно → window-based
   DEFAULT PIBT не успевает (платит за каждый goal-flap), warehouse проседает: #35 fulfill-A 0.370 <
   #14 0.432. Прорыв BG+reassign (+18/28/63%) был замерян с **EPIBTX planner** — это синергия
   EPIBTX+BG, не scheduler сам по себе ([submission.md](../problem/submission.md) §#35). **На S-track
   наш лучший = plain TOPK_HUN sync reassign-off (#14 = 5.310).**

### Что улучшать (приоритеты)

1. **[blocker, дёшево] S-track build = plain TOPK_HUN, sync, reassign-off** — kDefaults сейчас
   BACKGROUND+reassign (combined-track). Для S-track форсить `LORR_SCHEDULER_MODE=DEFAULT
   LORR_SCHEDULER_REASSIGN=0` → возвращает 5.295→5.310 (не закрывает gap, но снимает self-inflicted потерю).
2. **[главный апсайд] congestion-aware cost для greedy-regime больших карт.** Бьёт И orz, И warehouse:
   - либо доделать и засабмитить уже реализованный **`CONGESTION_GREEDY`**
     ([`congestion_greedy_scheduler.cpp:151`](../../src/scheduler/greedy/congestion_greedy_scheduler.cpp:151),
     `zone_load`-штраф; никогда не тестился на S-track) — `zone_size 16→4`, заменить straight-line
     `path_zones_between` на HM-gradient walk вдоль реального маршрута, взвесить pickup/dropoff-зоны;
   - либо влить `congestion_weight·zone_load` терм прямо в `get_dist` флагмана (default 0, reversible) —
     сохранить глобальный matching на малых N + получить разведение трафика на больших.
3. **[средне] Hungarian реально не работает на orz/fulfill/iron** (threshold=2000): поднять threshold
   или zone-decomposed Hungarian для N≥threshold. Риск: anytime-truncation сводит на нет, JV O(n³).
4. **[дёшево, A/B] `source_weight=5→1`** для greedy-regime (sw=1 исторически лучше на orz, как у DEFAULT scheduler).
5. **[ресерч] regret-ordered greedy (RMCA-style)** — наиболее вероятная гипотеза, что делает соперник
   (2024 winner GRAND), ~60-80 строк. + **diff против публичных S-track репо** победителей 2023/24/25
   (WPPL/Pikachu/DiligentPanda) — флагалось как TODO, не делалось.

> ⚠ **Coverage-дыра в бенче:** группа `maze-A/B+room-A/B+rand-A/B/C/D` пересекает 11 eval-карт лишь на 5/11 — у iron/orz/bos/
> fulfill-A/B/C **нет scheduler-bench данных**. Любую S-track идею мерить с `planner=DEFAULT` именно на
> orz+fulfill (capped per-map score), а не на rand-heavy maze-A/B+room-A/B+rand-A/B/C/D — wins флагман-планера НЕ переносятся.

**Детальный ресерч (code-verified, 2026-06-11):** [`loop_ideas/scheduler_strack/`](../../../loop_ideas/scheduler_strack/)
— `01_scheduler_inventory.md` (все 9 schedulers + machinery), `02_orz_gap.md`, `03_warehouse_gap.md`,
`04_strack_history.md` (формат S-track + журнал что пробовали→результат).
