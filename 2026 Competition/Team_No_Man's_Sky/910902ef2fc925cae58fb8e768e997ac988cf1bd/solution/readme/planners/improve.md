# Planner improvements — обзор направлений

Документ верхнего уровня по семействам planner'ов. Detailed идеи и
brainstorm'ы — в подкаталогах:

- `epibt/improve_epibt.md` _(удалён)_ — 67 идей по EPIBT-ядру
  (scoring, collision detection, perf, MAPF-литература). Топ-10 ★ priority в
  Summary-таблице.
- **MSEPIBTX (sliding-window)** — hot-path A/B/C/D/E (катег. 1, 1.5-2× speedup),
  MSEPIBTX_LNS (катег. 2, +3-7% finished tasks), robustness (катег. 4).
  Категория 3 (warm-start) и идея M (tail-extension) ❌ REJECTED. Детальный
  brainstorm удалён вместе с MSEPIBTX-эпохой; конспект — ниже в этом файле.
- **EPIBTX_TICK** — детальный алгоритм per-tick reservations (paravoz-fix);
  конспект — ниже в этом файле.

---

## ★ EPIBTX_TICK / EPIBTX_TICK_MICRO — реализованы, не сабмичены

**Статус:** реализованы как отдельные `PlannerType` в
[`solution/src/environment/info.hpp:88-95`](../src/environment/info.hpp:88).
Файлы — [`solution/src/planner/epibtx_tick/epibtx_tick.{cpp,hpp}`](../src/planner/epibtx_tick/epibtx_tick.cpp),
[`solution/src/planner/epibtx_tick/epibtx_tick_micro.{cpp,hpp}`](../src/planner/epibtx_tick/epibtx_tick_micro.cpp).
Алгоритм описан ниже в этой секции.

**Что меняется vs EPIBTX:**

EPIBTX резервирует `used_pos[node][depth]` / `used_edge[edge][depth]` — один
«action-cost-тиковый» слот на действие. Это блокирует поточное движение
(паровозик) через bottleneck cell: если робот A делает FW через X на
depth=0 (физически в X на тиках 0..Δ-2, выезжает на Δ-1), а робот B сзади
хочет FW в X тоже на depth=0 (физически зайдёт ровно на Δ-1) — EPIBTX
отказывает, хотя физического конфликта нет.

EPIBTX_TICK заменяет per-depth слоты на **per-tick**:
```
used_pos[node][tick ∈ 0..H-1],   H = D × action_cost
used_edge[edge][tick ∈ 0..H-1]
```
Каждое действие занимает переменное число тиков и резервирует именно их.

### Bench standalone (vs EPIBTX, GREEDY scheduler)

| map | EPIBTX | EPIBTX_TICK | Δ |
|--|--:|--:|--:|
| rand-A | baseline | +10% | ★ |
| rand-B | baseline | +12% | |
| rand-C | baseline | +23..+41% | ★★ |
| rand-D | baseline | +17% | |

Паровозики реально работают на dense rand сценариях.

### Как micro planner — основная фишка

`EPIBTX_TICK_MICRO` ([info.hpp:93-95](../src/environment/info.hpp:93)) =
EPIBTX_TICK + inheritance (как `EPIBTX_MICRO` для EPIBTX): per-tick
reservation + warm-start desires из прошлого тика через
`try_apply_inherited()`. Per-tick replan не теряет paravoz-координацию
между тиками — inheritance переносит её.

**Эмпирически (по словам автора):** EPIBTX_TICK_MICRO как micro_planner
показывает хорошие результаты — paravoz сохраняется через replan'ы, что
даёт прирост над plain EPIBTX_MICRO. (⚠️ нужны актуальные 3-run bench
числа для подтверждения; самые свежие данные в standalone — выше, в micro
mode были parity на старых runах до per-tick доводки.)

### Что нужно доработать

1. ★ **Расширить per-tick model на MSEPIBTX-семейство.** Сейчас MSEPIBTX
   использует EPIBTX-style per-action reservation на min_plan_steps окне.
   Перенос per-tick на MSEPIBTX даст паровозики и в submission flagship
   (#9..#12 — все на MSEPIBTX). Самый высокий ROI.
2. **3-run median bench EPIBTX_TICK_MICRO** на стандартном setup
   (16 maps × MSEPIBTX(3)+GG bench конфиг или E-track conditions) —
   зафиксировать число vs EPIBTX_MICRO / MSEPIBTX_MICRO_LNS.
3. **Тонкая настройка `try_apply_inherited` для EPIBTX_TICK_MICRO** —
   сейчас наследует те же `desired_op` что у EPIBTX_MICRO, но в per-tick
   реальная occupation cells меняется иначе; возможно нужен strict
   threshold для inheritance score, чтобы не накладывать stale
   reservations на новый tick.
4. **Submit на сервер** в виде combined-track flagship'а
   (`MSEPIBTX(3)+GG+EPIBTX_TICK_MICRO`) — никогда не сабмичен.

### Точки в коде

- [`solution/src/planner/epibtx_tick/epibtx_tick.{cpp,hpp}`](../src/planner/epibtx_tick/epibtx_tick.cpp)
  — standalone planner.
- [`solution/src/planner/epibtx_tick/epibtx_tick_micro.{cpp,hpp}`](../src/planner/epibtx_tick/epibtx_tick_micro.cpp)
  — micro-вариант с inheritance.
- [`solution/readme/problem/ticks_and_collisions.md`](../problem/ticks_and_collisions.md)
  — низкоуровневая семантика тиков (нужна для понимания почему paravoz
  физически безопасен).

---

## Прочие planner-направления (краткая навигация)

- **`MSEPIBTX_LNS`** (idea F MSEPIBTX-брейнсторма) — destroy/repair
  над window-сегментом, ожидаемый +3-7% finished tasks. Не реализован.
- **MSEPIBTX hot-path** (идеи A/B/C/D/E MSEPIBTX-брейнсторма) —
  cache 6-edge-id, incremental robot_desires, skip disable, goal-stationary,
  symmetry-group reduction. 1.5-2× speedup solve.
- **EPIBT топ-10 ★ идей** (`epibt/improve_epibt.md`) — Soft-overlap mutex
  (4.2), CAT (10.1), corridor edges (4.1), pre-validation (14.1),
  chirality tie-break (16.1), time-aggregated HM lifting (17.3),
  carry-over (8.1), alternating bargaining (19.1), Pareto filter (19.2).
- **Cleanup PMSEPIBTX_LNS variants** — 9 вариантов реализованы, в submission
  только `PMSEPIBTX_LNS` (#12). Прогнать sweep, оставить 2-3 ключевых,
  удалить мёртвые.

---

## Связанные документы

- [`../todo.md`](../todo.md) — матрица по 11 эваль-картам, gap до лидеров.
- [`../problem/submission.md`](../problem/submission.md) — журнал всех
  сабмитов и max_global.
- [`../problem/timing_and_tracks.md`](../problem/timing_and_tracks.md) —
  S/E/Combined треки, unmodifiable файлы, цепочка вызовов на E-track.
