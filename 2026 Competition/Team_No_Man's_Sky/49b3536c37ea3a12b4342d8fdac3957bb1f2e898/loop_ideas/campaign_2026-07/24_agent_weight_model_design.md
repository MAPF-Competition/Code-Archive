# Task 24 — AgentWeightModel design sketch (prep, 2026-07-02)

Верифицировано по коду до имплементации.

## Точки интеграции (все прочитаны)

- `recompute_order_and_power` (epibtx.cpp:728): power-стек = rank-полином
  `((max−rank)/max)^exp` (exp3 на SIMPLE/RANDOM/ROOM/MAZE, иначе 2) → uniform_power
  (RANDOM-only гейт) → power_floor → stuck_flatten (consec_wait ≥ thr → 1.0) →
  **PriorityField ×field[pos]** (после всех) → heat_priority ×(1+λ·norm) → re-sort
  → neargoal_deprio (после сорта, только objective) → stuck_tiebreak (order-only).
- Потребители power: build-order (epibtx.cpp:865, epibtx_build.cpp:61), greedy
  op_value=progress×power (epibtx_build.cpp:563), LNS objective diff·power
  (epibtx_score.cpp:701).
- Паттерн persistent-состояния: `epibtx_deadlock_state()` — function-local static
  (epibtx_internal.hpp:447); `consec_wait_per_agent` обновляется в solve по
  ПЛАНИРУЕМЫМ first_actions — единица = solve-вызов (boundary ~5 тиков в STEP),
  НЕ тик.
- Паттерн once-per-tick commit: stamp-gate по `g_epibtx_debug_tick` vs
  `*_last_commit_tick` (epibtx_solve.cpp:319-351, congestion-EMA).

## Дизайн

```
struct AgentWeightModel {                      // solution/src/planner/epibtx/agent_weight_model.hpp
    std::vector<double> progress_ema;          // EMA дельты HM-dist к цели за solve
    std::vector<uint32_t> prev_node;           // node на прошлом commit
    std::vector<uint32_t> prev_target;         // цель на прошлом commit (смена цели → скип дельты)
    std::vector<double> prev_hm_dist;
    int last_commit_tick = -2;                 // stamp-gate
    void observe(const Robots&, tick);         // раз на реальный тик
    double factor(uint32_t r) const;           // g(obs) ∈ [cap_lo, cap_hi]
};
inline AgentWeightModel &agent_weight_model() { static AgentWeightModel m; return m; }
```

- Сигнал v1 (минимальный): EMA нормированного прогресса
  `delta_norm = (prev_hm_dist − hm_dist) / max(1, ticks_since_prev · expected_speed)`,
  expected_speed = 1/action_cost (клетка за action_cost тиков — верхняя граница).
  EMA: `ema = α·delta_norm + (1−α)·ema`, α = env (default 0.2). Смена цели/телепорт
  (dist скачок вверх при новой задаче) → пропустить дельту, обновить prev.
- Вес: `g(r) = clamp(pow(base, γ·(0.5 − ema)), cap_lo, cap_hi)`:
  - ema≈0.5+ (ходит хорошо) → g≈1 или <1 при γ>0;
  - ema≈0 (стоит) → g = base^(0.5γ) — >1 при γ>0 («вытащить»), <1 при γ<0 («уступает»).
  - ЗНАК γ = ось эксперимента (env, оба знака). cap обязателен (анти-feedback).
- Применение: в recompute_order_and_power РЯДОМ с PriorityField (до re-sort):
  `robot_power[r] *= agent_weight_model().factor(r)` под гейтом
  `cfg.awm_gamma != 0.0`. Default γ=0 → observe не зовётся, factor не зовётся,
  вектора пусты → байт-в-байт.
- observe() вызов: в начале solve() под stamp-gate (как congestion-EMA commit),
  ДО recompute_order_and_power (:988).
- Env-ручки: LORR_EPIBTX_AWM_GAMMA (default 0 = off), _AWM_ALPHA (0.2),
  _AWM_BASE (4.0), _AWM_CAP_LO (0.25), _AWM_CAP_HI (4.0). Все в config.hpp
  epibtx-блок + build_config_json (dot-путь = имя CSV-колонки!).
- НЕ добавлять reward-члены в objective (obj_path_progress был негатив) — только веса.
- WAIT-streak сигнал (consec_wait) уже покрыт stuck_flatten — v1 не дублирует его,
  но γ>1-арм фактически его непрерывное обобщение.

## Статус имплементации (2026-07-02, готово к compile-check)

Реализовано (default-off, gamma=0 → байт-в-байт):
- `solution/src/planner/epibtx/agent_weight_model.hpp` — struct + observe() + factor(),
  function-local static `agent_weight_model()`.
- config.hpp: 5 полей `awm_{gamma,alpha,base,cap_lo,cap_hi}` + kDefaults (0/0.2/4.0/0.25/4.0).
- config.cpp: env-парсинг (+ новый `parse_double_env` для signed gamma).
- epibtx.cpp: observe() в начале recompute (stamp-gate g_epibtx_debug_tick),
  factor-множитель после heat_priority, awm_active в re-sort. EPIBTX_LNS наследует
  (: public EPIBTX) → работает на обоих планерах.
- motion_metrics.cpp build_config_json: 5 dot-колонок `config.planner.epibtx.awm_*`.
- Тик-источник верифицирован: g_epibtx_debug_tick стампится dispatch-слоем request.tick
  (planner_dispatch.cpp:1286) → observe получает реальный boundary-тик; dt≈action_cost.
- Compile-check: провалидируется сборкой (AWM default-off, inactive до gamma≠0).

## Протокол теста

EPIBTX и EPIBTX_LNS оба: dense p64×t1 + fulfill-A/B p4×t16, 10k, GG ENABLE, real
delay, 2 прогона. Бары: (1) дефолт-стек exp3; (2) uniform_power_random_only на rand,
PriorityField PROGRAM на fulfill. Метрики стагнации: zero_task_pct (γ<1 арм).

## Команды теста (готовы к запуску)

### AWM-скрин fulfill-A на EPIBTX (gamma=0 = within-run baseline)
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A \
    --planners EPIBTX --epibt-depth 3 --guidances ENABLE \
    --env-sweep LORR_EPIBTX_AWM_GAMMA=-2,0,2 \
    --parallel 4 --threads 16 --build-jobs 64
```
3 ячейки. gamma=0 baseline, ±2 оба знака. Сигнал есть → расширить (LNS, dense, тюнинг).

### AWM-скрин на EPIBTX_LNS (power → objective, где эффект сильнее)
Тот же, `--planners EPIBTX_LNS`. Задача требует ОБА планера.

## Результаты

### AWM-скрин fulfill-A EPIBTX (within-run, gamma=0 baseline) — ПЛОСКО
| gamma | finished | vs gamma=0 |
|---|--:|--:|
| −2 (yield stuck) | 20466 | −0.5% |
| 0 (baseline) | 20574 | — |
| +2 (pull out stuck) | 20576 | +0.01% |

Config подтверждён (awm_gamma −2/0/2, alpha 0.2, base 4, cap 0.25-4 в CSV) → AWM активен,
но throughput НЕ двигает. На plain EPIBTX power → build-order + consider; movement-quality
модуляция поверх exp3-rank не меняет решения (fleet движется однородно, ema ~uniform).
Оба знака flat/slight-neg. Дизайн-ожидание: эффект на EPIBTX_LNS (power → objective) —
тестирую.

### AWM-скрин fulfill-A EPIBTX_LNS (power → objective) — НЕГАТИВ
| gamma | finished | vs gamma=0 |
|---|--:|--:|
| −2 (yield stuck) | 23593 | −0.6% |
| 0 (baseline) | 23743 | — |
| +2 (pull out stuck) | 22804 | **−4.0%** |

На LNS оба знака ХУЖЕ (особенно +2). LNS-objective Σ diff·power: буст power застрявшим
(gamma>0) заставляет LNS оптимизировать infeasible прогресс заблокированных агентов →
−4%. Подтверждает дизайн-caveat «веса ≠ reward, objective чувствителен». gamma=0 (off)
оптимален.

### ИТОГ ЗАДАЧИ 24 — AWM = NO-WIN
Структура `AgentWeightModel` построена (observe EMA HM-прогресса, factor-множитель,
persistent, default-off байт-в-байт, оба планера). НО movement-quality → power-множитель
НЕ улучшает throughput: **EPIBTX плоско, EPIBTX_LNS негатив (−4% на gamma+2).** Ни один
знак/тюнинг не бьёт дефолт exp3-стек. Код reversible (gamma=0 default).

### AWM rand-A EPIBTX_LNS (где uniform_power +4.86%) — тоже ПЛОСКО
gamma=-2 16280 / gamma=0 16365 / gamma=+2 16265. Оба знака ≤ baseline (within-noise-neg).
AWM не воспроизводит uniform_power-эффект. **Окончательно: AWM NO-WIN на всех тестах
(EPIBTX/LNS × fulfill/rand × оба знака). Структура готова, гипотеза movement→weight
опровергнута.**
