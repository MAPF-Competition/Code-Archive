# TrafficFlow guide для EPIBTX — механизм, баги, фиксы, результаты

> Исследование 2026-06-03: использовать traffic-flow (как у DEFAULT-планера) в EPIBTX.
> Статус: **env-gated экспериментальная фича (`LORR_EPIBTX_TFLOW_GUIDE`), DEFAULT OFF**
> (`.tflow_guide = false` в `kDefaults`); НЕ доказанный win с EPIBTX.
> mode-4 даёт +3.4/3.7% на warehouse; path-following (mode-1) чинит fulfill-B (+4.7%) но ломает
> iron (compute-overhead). НЕ submission-ready как universal.

## 1. Что такое TrafficFlow (движок)

`solution/src/planner/traffic_flow/traffic_flow.{cpp,hpp}`, singleton `get_traffic_flow()`:
- **flow-поле**: `traffic_[cell]` (сколько guide-путей через клетку) + `traffic_in_[cell*4+dir]` (направленный, для counter-flow).
- **per-agent guide-пути** `paths_[r]` + `tail_to_goal_[r]` + `last_targets_[r]`/`last_starts_[r]`.
- **`compute(start_cells, target_cells, prefix, iter_mult, cw, ecw, deadline)`**: Phase 1 AON
  (для каждого агента congestion-aware A* start→goal, накопить в traffic_) + Phase 2 Frank-Wolfe
  (round-robin best-response рероутинг). **INCREMENTAL** (dirty только при смене цели; drift НЕ dirty).
- **A* стоимость** (`compute_one_path`): additive `cw·traffic_[next]` ИЛИ multiplicative counter-flow
  `(flow[cur][dir]+1)·flow[next][opp] + vertex/2` (DEFAULT-формула, env `LORR_MSEPIBTX_TFLOW_MULTIPLICATIVE_COST`).
- **query API**: `traffic_at(cell)`, `get_dist_via_path(r, end, target)` (ribbon-дистанция), `get_alignment_score`.

## 2. Как EPIBTX это потребляет (get_smart_dist_IMPL, env `LORR_EPIBTX_TFLOW_GUIDE_MODE`)

Триггер: в async-STEP-worker'е (`async_step_planner.cpp` worker_loop) compute() раз в boundary
перед `EPIBTX::solve` (single-thread → read-only из solve, race-free). env `LORR_EPIBTX_TFLOW_GUIDE`
(в `kDefaults` `.tflow_guide = false`, DEFAULT OFF), `_LAMBDA`, `_MODE`,
без map-type диспатча (universal тумблер).

| mode | формула в get_smart_dist_IMPL | использует |
|---|---|---|
| 0 ADDITIVE | `dist += λ·(via − HM)` | guide-путь (ribbon) как штраф, HM backbone |
| 1 REPLACE | `base = via` (path-following, как DEFAULT get_dist_2_path) | guide-путь как первичная эвристика |
| 2 ALIGNMENT | `dist −= λ·alignment_score` | guide-путь (слабый bounded bonus) |
| 3 LOCAL | `dist += λ·traffic_at(end_cell)` | только flow-поле (не путь) |
| 4 LOCAL-norm | `dist += λ·traffic_at(end_cell)·min(1, 5000/fleet)` | flow-поле + density-норм |

## 3. Ключевое отличие от DEFAULT-планера

- **DEFAULT** = весь планер: flow + PIBT **СЛЕДУЕТ** по guide-ribbon (`get_dist_2_path` заменяет эвристику).
- **EPIBTX**: координирует своим способом (multi-action ops + reservation). mode-1 = пытается следовать
  пути (replace), mode-3/4 = только congestion-bias (путь не используется).
- **EPIBTX АРХИТЕКТУРНО плохо СЛЕДУЕТ пути** (goal-directed, не route-directed) — отсюда баги ниже.

## 4. Найденные баги и фиксы (path-following, mode-1)

### Баг 1 — prefix-trap (ИСПРАВЛЕН: prefix=600)
`get_dist_via_path` = `min_i[HM(end→p[i]) + path-остаток + tail]`, путь обрезан `prefix=50`. За концом
50-префикса ход к цели УВЕЛИЧИВАЕТ via (уход от p[last]) → **агенты застревают в 50 клетках от старта**
(motion=0.33, dead=0, но fulfill-B=10, fulfill-A=52). Симптом: двигаются, но не доходят.
**Фикс: `LORR_MSEPIBTX_TFLOW_PREFIX=600`** (полный путь до цели → via goal-ward) → fulfill-B 10→**17934**.

### Баг 2 — stale-goal paths (ИСПРАВЛЕН: target-check в get_dist_via_path)
На high-throughput картах (iron 10k, частая смена задач) compute() не успевает перестроить пути:
`[TFLOW] dirty: 9934 rebuilt: 17 (TIMED OUT)` → 9934 агента следуют guide-путям к **СТАРЫМ целям**
→ планировщик ставит WAIT почти всем (`planned_wait 0.978`, recursion 9.2 vs baseline 3453) →
**iron коллапс 684**. `get_dist_via_path` игнорировал текущий target, брал `tail_to_goal_[r]` от старой цели.
**Фикс** (`traffic_flow.cpp` get_dist_via_path): `if (last_targets_[r] != target_pos) return kInvalidDist;`
→ устаревший путь → fallback на HM (текущая цель). → iron 684→**3178**, recursion 9.2→333.5.

### Остаточная проблема — compute-overhead (НЕ метрика, инженерная)
iron 3178 всё ещё **−54% от baseline 6839**: prefix=600 на 10k агентов запускается каждый boundary
(~2× wall), **съедает бюджет солвера** (recursion 333 << 3211, planned_wait 0.818). Нужен дешевле
compute (меньше prefix / tighter deadline / recompute_every реже / async-thread).

## 5. Результаты (@10000 ticks, delay enable)

### EPIBTX baseline vs EPIBTX+TrafficFlow
| семейство | EPIBTX baseline | mode-4 (λ=2, congestion) | mode-1 (path-follow, no-GG, prefix600, +оба фикса) |
|---|---:|---:|---:|
| fulfill-A | 10826 | **11193 (+3.4%)** | (no-GG baseline 9417; path-follow не дозамерен) |
| fulfill-B | 19467 | **20188 (+3.7%)** | no-GG 17092 → **17889 (+4.7%)** |
| maze-A/B+room-A/B+rand-A/B/C/D (Σ) | 33972 | λ=2 коллапс room/maze; λ=0.5 −4.8% | — |
| tunnel (Σ) | 3932 | 3612 (−8%, tunnel-24 коллапс) | — |
| simple (Σ) | 771 | 788 (+2.2% шум) | — |
| **iron** | 6839 | — | коллапс 684 → фикс **3178** (всё ещё −54%, compute-overhead) |

### DEFAULT-планер (нативный стек) для сравнения
| @10k | DEFAULT | EPIBTX | победитель |
|---|---:|---:|---|
| fulfill-A | 3159 | 10826 | EPIBTX **3.4×** |
| fulfill-B | 7076 | 19467 | EPIBTX **2.75×** |
| maze-A/B+room-A/B+rand-A/B/C/D (Σ) | 23405 | 33972 | EPIBTX +45% |
| tunnel (Σ) | 2590 | 3932 | EPIBTX +52% |
| simple (Σ) | **1045** | 771 | **DEFAULT +35%** ⚠ (мелкая координация, PIBT лучше) |
| iron | 6313 | 6839 | EPIBTX |

**DEFAULT слабее EPIBTX везде кроме simple. Eval (30k): DEFAULT fulfill-A 10959 < наш 13613.**
DEFAULT не потолок; его traffic-flow модест (num_steps≈4, спинит budget, ~single-thread).

## 6. Вердикт

- **mode-4 (congestion field, λ=2)** — реальный warehouse-выигрыш **+3.4% A / +3.7% B**, но режимный:
  λ=2 коллапсит constrained (room/tunnel-24/maze), λ=0.5 мягче (maze-A/B+room-A/B+rand-A/B/C/D −4.8%). Как universal-флагман
  маргинален (map-dispatch запрещён). Env-gated; в `kDefaults` `.tflow_guide = false`, DEFAULT OFF
  (TrafficFlow с EPIBTX не доказан как win).
- **mode-1 (path-following)** — 2 metric-бага найдены+исправлены (prefix-trap, stale-goal). Работает на
  fulfill-B (+4.7% no-GG). НО iron −54% (compute-overhead prefix600 на 10k). **НЕ submission-ready.**
- **Корень слабости**: EPIBTX goal-directed, плохо следует маршруту (в отличие от PIBT). Полный
  path-following routing (как DEFAULT) ему архитектурно тяжёл.
- **Сильнейший warehouse-рычаг остаётся LNS** (`LORR_ASYNC_STEP_LNS=1`: +21.8% B / +8.85% A) —
  в ~5× больше mode-4, уже реализован.

## 7. Env-справка
- `LORR_EPIBTX_TFLOW_GUIDE=1` (в `kDefaults` `.tflow_guide = false`, DEFAULT OFF), `_MODE={0..4}`, `_LAMBDA`.
- `LORR_MSEPIBTX_TFLOW_PREFIX=600` (фикс prefix-trap; default 50 = баг для длинных путей),
  `_MULTIPLICATIVE_COST=1` (DEFAULT counter-flow), `_RECOMPUTE_EVERY`, `_DEADLINE_MS`.
- Path-following требует: mode=1, prefix≥длина пути, multiplicative, и stale-goal фикс (вшит).

## 8. Точки в коде
- движок: [`traffic_flow.cpp`](../../../src/planner/traffic_flow/traffic_flow.cpp) (`compute`, `compute_one_path`, `get_dist_via_path`+stale-fix, `traffic_at`).
- потребление: [`epibtx.cpp get_smart_dist_IMPL`](../../../src/planner/epibtx/epibtx.cpp).
- триггер: [`async_step_planner.cpp worker_loop`](../../../src/executor/async_step_planner.cpp).
- DEFAULT reference: [`default_planner/flow.cpp`](../../../../default_planner/flow.cpp), `pibt.cpp get_gp_h/get_dist_2_path`.
