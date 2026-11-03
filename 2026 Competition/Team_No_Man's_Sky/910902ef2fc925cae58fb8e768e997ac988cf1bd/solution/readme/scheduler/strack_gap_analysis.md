# S-track scheduler gap — 3-way reference analysis (2026-06-28)

> ⚠ **Цифры противника устарели.** Свежий снапшот (2026-07-02: gap −1.296, fulfill-блок
> обогнал orz по вкладу, iron снова цель, поправки по коду про Hungarian-ветку в
> steady-state) — [`strack_gap_2026-07-02.md`](strack_gap_2026-07-02.md).

Консолидированный разбор отставания нашего шедулера на **Scheduling-track** с тремя
опорными точками на одном `max_global` (свежие данные с eval-сервера, 2026-06-28):
**полностью stock entry** vs **наш scheduler (#14)** vs **сильнейший конкурент**.

> Источник истины — код шедулеров (`solution/src/scheduler/`), а не этот файл.
> Цифры ниже — с eval-сервера. Code-verified механика — в
> [`../../../loop_ideas/scheduler_strack/02_orz_gap.md`](../../../loop_ideas/scheduler_strack/02_orz_gap.md).

---

## 1. Что такое S-track (важно для всех выводов)

На Scheduling-track сервер **форсит stock `MAPFPlanner` / `Executor` / `Entry`**
(`default_planner/`, `src/Executor.cpp`) → различает команды **ТОЛЬКО наш
scheduler**. `guidance=DISABLE`, planner-mode эффективно `DEFAULT` (stock planner
не умеет STEP).

Локальное воспроизведение:
```
run_remote.sh --scenario <map> --planners DEFAULT --schedulers <NAME> \
              --executors DEFAULT --guidances DISABLE
```

Следствие: все наши combined-track достижения (EPIBTX-планер, orz LH 12015 и т.п.)
**на S-track недостижимы** — там работает stock planner. Значим только assignment.

---

## 2. Три опорные точки (eval, один max_global, 2026-06-28)

| Map | Default (всё stock) | Наш #14 (TOPK_HUN) | Конкурент | Δscore наш−stock | Δscore наш−опп |
|---|---|---|---|---:|---:|
| bos        | 6535 / 0.533 | 7599 / 0.620 | 7378 / 0.602 | **+0.087** ✅ | **+0.018** ✅ |
| fulfill-A  | 11060 / 0.478 | 8370 / 0.362 | 12093 / 0.522 | **−0.116** 🔴 | −0.160 |
| fulfill-B  | 18871 / 0.259 | 21563 / 0.296 | 28070 / 0.386 | +0.037 ✅ | −0.090 |
| fulfill-C  | 5584 / 0.320 | 4642 / 0.266 | 6248 / 0.358 | **−0.054** 🔴 | −0.092 |
| iron       | 15490 / 0.169 | 17171 / 0.188 | 14692 / 0.161 | +0.019 ✅ | **+0.027** ✅ |
| maze-A     | 83 / 0.421 | 137 / 0.695 | 114 / 0.579 | +0.274 ✅ | **+0.116** ✅ |
| maze-B     | 143 / 0.567 | 161 / 0.639 | 212 / 0.841 | +0.072 ✅ | −0.202 |
| **orz**    | 2947 / 0.245 | 2825 / 0.235 | 8586 / **0.715** | **−0.010** 🟡 | **−0.480** 🔴 |
| rand-A     | 5609 / 0.304 | 6817 / 0.370 | 7720 / 0.419 | +0.066 ✅ | −0.049 |
| room-A     | 287 / 0.301 | 315 / 0.331 | 434 / 0.456 | +0.030 ✅ | −0.125 |
| room-B     | 358 / 0.367 | 538 / 0.552 | 607 / 0.623 | +0.185 ✅ | −0.071 |
| **Total**  | 66967 / **3.967** | 70138 / **4.554** | 86154 / **5.661** | **+0.587** | **−1.107** |

`max_global` (из наш_tasks/наш_score) — доминирован combined-track лидерами, поэтому
S-track score'ы зажаты: bos≈12256, fulfill-A≈23150, fulfill-B≈72848, fulfill-C≈17451,
iron≈91335, maze-A≈197, maze-B≈252, **orz≈12021** (наш же EPIBTX LH), rand-A≈18424,
room-A≈952, room-B≈975.

---

## 3. Декомпозиция gap (что закрывать), по убыванию вклада

**Наш−конкурент (−1.107 суммарно):**

1. **orz −0.480** — слон в комнате (≈43% всего gap). ×3 по задачам.
2. maze-B −0.202
3. fulfill-A −0.160
4. room-A −0.125
5. fulfill-C −0.092
6. fulfill-B −0.090
7. room-B −0.071
8. rand-A −0.049
- Выигрываем: maze-A +0.116, iron +0.027, bos +0.018.

**Наш−stock (+0.587 — мы в плюсе к стоку, НО есть регрессы):**

- 🔴 **fulfill-A −0.116** и **fulfill-C −0.054** — мы **ПРОИГРЫВАЕМ стоку**.
  Self-inflicted: на N≥threshold TOPK_HUN = edge-first greedy с `sw=5`, и это хуже
  стокового agent-first `sw=1` на складах. **Возврат этих ~+0.17 — самое дешёвое и
  высокоувернное.**
- 🟡 orz −0.010 — практически ничья со стоком (оба «слепые»).

---

## 4. Корневой механизм (verified по коду)

1. **На больших картах флагман TOPK_HUN — это голый greedy heap, не Hungarian.**
   `TopkHungarianGreedyScheduler::solve()` гейтит Hungarian за `n < threshold`,
   `threshold=2000` (`config.hpp`, `.topk_hungarian_greedy.threshold`). Hungarian
   реально работает лишь на **5 малых** картах (rand-A 1500, room-A/B 200, maze-A/B 50).
   На **6 больших** (bos 2000, orz 4000, fulfill-B 5000, fulfill-A/C 10000, iron 10000) —
   всегда `solve_greedy_heap` = edge-first жадность с `source_weight=5`.

2. **Cost-метрика congestion-blind.**
   `get_dist = sw·dist(robot→wp0) + Σ dist(wp_{i-1}→wp_i)` (static HM). Каждая пара
   (r,t) оценивается изолированно — нет терма пересечения путей / загрузки коридора.

3. **Stock planner НЕ может это починить.** Берёт `goal_locations.front()` как
   фиксированную цель и только congestion-routes (Frank-Wolfe + PIBT) — пере-выбрать
   **цель** не может. Плохое (сгруппированное за чокпойнтами) назначение производит
   заторы, которые роутер не разрулит за бюджет. Это и есть парадокс orz.

4. **`source_weight=5`** переутяжеляет «кто ближе к pickup» vs «кто завершит задачу
   раньше». На больших картах первый сегмент ×5 доминирует над `task_metric` →
   greedy сгоняет агентов к стартам ближайших задач, игнорируя загрузку.

---

## 5. Ключевые выводы

- **orz: и сток (2947), и мы (2825) дают ~2900; конкурент — 8586 (×3).** Мы НЕ
  регрессировали относительно стока — мы оба congestion-blind. Конкурент делает
  принципиально другое (congestion/flow-aware назначение). Это главный приз и
  одновременно самый трудный (наивный zone-штраф `CongestionGreedyScheduler` был
  удалён 2026-06-19 как кривой — зоны по прямой линии игнорировали стены).
- **Мы проигрываем стоку на fulfill-A/C** — дешёвый возврат ~+0.17 (greedy-regime
  `sw`, reassign-churn, edge-first vs agent-first).
- **Net мы лучше стока (+0.587)** — флагман не «плохой», он недотюнен под
  greedy-regime больших карт и слеп к congestion.

---

## 6. Приоритеты улучшений (гипотезы)

1. **[дёшево, высокая уверенность] greedy-regime `source_weight`** — отдельный `sw`
   для ветки `solve_greedy_heap` (N≥threshold), default 5, large-regime → 1 (как у
   стока). Малые карты (Hungarian) не задеты. Целит fulfill-A/C регресс.
2. **[главный приз] congestion-aware cost для greedy-regime больших карт** — бьёт И
   orz, И warehouse. Варианты: scheduler-DHM (movement-heatmap-взвешенный Дейкстра,
   уже есть, гейчен RANDOM-only), либо congestion-терм прямо в `get_dist` (default 0,
   reversible), либо flow/zone-balanced assignment.
3. **[ресёрч] regret-ordered greedy (RMCA-style)** — флаг `greedy_regret_order` уже
   есть, не мерян на S-track. Вероятный приём конкурента.
4. **[средне] Hungarian реально не работает на orz/fulfill/iron** — поднять
   threshold (риск: JV O(n³) + anytime-truncation) или zone-decomposed Hungarian.
5. **[research] reassign/churn на S-track** — kDefaults BACKGROUND+reassign
   регрессирует warehouse под stock planner; для S-track форсить plain sync reassign-off.

---

## 7. Источники / связанные доки

- Code-verified механика orz: [`loop_ideas/scheduler_strack/02_orz_gap.md`](../../../loop_ideas/scheduler_strack/02_orz_gap.md)
- Warehouse gap: [`loop_ideas/scheduler_strack/03_warehouse_gap.md`](../../../loop_ideas/scheduler_strack/03_warehouse_gap.md)
- S-track формат + журнал: [`loop_ideas/scheduler_strack/04_strack_history.md`](../../../loop_ideas/scheduler_strack/04_strack_history.md)
- Inventory всех шедулеров: [`loop_ideas/scheduler_strack/01_scheduler_inventory.md`](../../../loop_ideas/scheduler_strack/01_scheduler_inventory.md)
- План закрытия gap: [`../todo/02_s_track.md`](../todo/02_s_track.md)
- Обзор семейства: [`schedulers.md`](schedulers.md), тюнинг: [`improve.md`](improve.md)
- greedy vs default по картам: [`greedy_vs_default_scheduler.md`](greedy_vs_default_scheduler.md)
- большие карты / congestion: [`large_map_congestion_dispersion.md`](large_map_congestion_dispersion.md)
- Итоговые ранжированные идеи (этот ресёрч): [`strack_improvement_ideas.md`](strack_improvement_ideas.md)
