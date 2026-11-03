# Iter7 — тест-матрица для 17 executor-рычагов (готовые команды)

> Запускать КОГДА юзер разрешит сервер. Все в E-track-фрейме. baseline = всё OFF = #42.
> Threading fulfill = p2×t16 (p4 давал OOM на ENABLE-ветке). 10k тиков, real pDelay.
> Метрика = numTaskFinished. Порог >2.5% single-run ИЛИ 2-run среднее. rand-A — регресс-чек.

## Общий E-track-фрейм (подставлять `<SWEEP>`)
```
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B \
    --planners DEFAULT --schedulers DEFAULT --guidances DISABLE \
    --executors PRIORITY_TPG \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_MODE=DEFAULT \
    <SWEEP> \
    --steps 10000 --parallel 2 --threads 16 --build-jobs 64
```

## Фаза 1 — single-lever sweeps (изолировать эффект)
Каждая строка = один `--env-sweep` на место `<SWEEP>`. 0 всегда первым (= baseline в той же команде).

| рычаг | `<SWEEP>` |
|---|---|
| #1 flow-gate | `--env-sweep LORR_PRIORITY_TPG_FLOW_GATE=0,30,60,100` |
| #2 conditional-flow | `--env-sweep LORR_PRIORITY_TPG_COND_FLOW=0,50,100` |
| #3 predict-horizon | `--env-sweep LORR_EXECUTOR_PREDICT_HORIZON=0,2,3,5` |
| #4 conservative-append | `--env-sweep LORR_EXECUTOR_CONSERVATIVE_APPEND=0,2,3` |
| #5 blocked-cap | `--env-sweep LORR_PRIORITY_TPG_BLOCKED_CAP=0,30,50` |
| #6 orient-bonus | `--env-sweep LORR_PRIORITY_TPG_ORIENT_BONUS=0,5,20` |
| #7 cond-delay | `--env-sweep LORR_PRIORITY_TPG_COND_DELAY=0,1` |
| #8 trim-keep-one | `--env-sweep LORR_EXECUTOR_TRIM_MODE=0,4` |
| #9 early-abort | `--env-sweep LORR_EXECUTOR_MCP_EARLY_ABORT=0,1` |
| #10 predict-blocked-real | `--env-sweep LORR_EXECUTOR_PREDICT_BLOCKED_REAL=0,20,50` |
| #11 adaptive-passes | `--env-sweep LORR_PRIORITY_TPG_ADAPTIVE_PASSES=0,2` |
| #12 swap-degree | `--env-sweep LORR_PRIORITY_TPG_SWAP_DEGREE=0,2` |
| #13 near-goal-bonus | `--env-sweep LORR_PRIORITY_TPG_NEAR_GOAL_BONUS=0,500` |
| #14 re-promote | `--env-sweep LORR_PRIORITY_TPG_REPROMOTE=0,1` |
| #15 congestion-window | `--env-sweep LORR_PRIORITY_TPG_CONGESTION_WINDOW=0,2` |
| #16 density-soften | `--env-sweep LORR_PRIORITY_TPG_DENSITY_SOFTEN=0,50` |
| #17 momentum-bonus | `--env-sweep LORR_PRIORITY_TPG_MOMENTUM_BONUS=0,300` |
| #18 jam-avoidance | `--env-sweep LORR_PRIORITY_TPG_JAM_AVOID=0,500,1000` |
| #19 dead-end | `--env-sweep LORR_PRIORITY_TPG_DEADEND=0,500,1000` |
| #20 lookahead-occ | `--env-sweep LORR_PRIORITY_TPG_LOOKAHEAD_PEN=0,100,300` (×agents_ahead) |

> ⚠ **MAGNITUDE-ПРИНЦИП (семантическая верификация, КРИТИЧНО):** priority — это
> `p = −100·dist + бонусы − штрафы`. Штраф/бонус **< ~300 НЕЗАМЕТЕН** (тонет в dist_term:
> разрыв в 3 клетки = 300). Поэтому priority-term рычаги (#5/6/13/17/18/19/20) свипать
> БОЛЬШИМИ значениями (сотни-тысячи), НЕ единицами — иначе run впустую (эффект в шуме).
> blocked-cap (#5) — исключение (это cap счётчика, не добавка). cond-delay (#7) — bool.

**Совет по эффективности:** TFOG медленный (~15мин/ячейка). Батчить мелкие single-value рычаги
несколькими `--env-sweep` в ОДНОМ прогоне (декартово произведение растёт — следить за числом ячеек),
ИЛИ гнать priority-term рычаги (#5/6/13/17) на мелких картах (rand p64×t1) параллельно для скорости.
rand-A регресс-чек ОБЯЗАТЕЛЕН на любом победителе из фазы 1.

## Фаза 2 — пресеты (синергия лучших; только если фаза 1 дала сигнал)
Подставлять несколько `--env-sweep ...=0,val` (даст 0/0 baseline + комбо в одном прогоне) ИЛИ
фиксированные значения для чистого комбо:
- **P1 warehouse-flow:** `LORR_PRIORITY_TPG_FLOW_GATE=60 LORR_PRIORITY_TPG_COND_FLOW=50` (+опц. `ADAPTIVE_PASSES=2 CONGESTION_WINDOW=2`)
- **P2 plan-quality:** `LORR_EXECUTOR_PREDICT_HORIZON=2 LORR_EXECUTOR_PREDICT_BLOCKED_REAL=20`
- **P5 structured-global:** `LORR_PRIORITY_TPG_DENSITY_SOFTEN=50 LORR_PRIORITY_TPG_SWAP_DEGREE=2` (+карты orz/bos)

## Applicability-gotchas (семантическая верификация — читать перед свипом)
- **#16 density-soften — порог по ПЛОТНОСТИ (промилле = n·1000/map_cells):** fulfill-A=143‰ (срабатывает
  при default thresh=100), **fulfill-B=71‰ → НЕ срабатывает (no-op!)**. Чтобы тестить на fulfill-B —
  `LORR_PRIORITY_TPG_DENSITY_THRESH=60`. ⚠ rand-A=366‰ → density-soften ТАМ сработает и ослабит near-goal
  ВСЕМ → **ожидаемый rand-A регресс by design** (нет map-gate). Если выигрывает на warehouse — нужен
  `*_RANDOM_ONLY`-гейт перед submit (паттерн проекта).
- **#2 conditional-flow — НЕТ degree-gate:** на open (rand/room) next_loc обычно свободен → ослабляет
  near-goal широко → **rand-A регресс-риск**. ОБЯЗАТЕЛЬНО regress-чек на rand-A.
- **#18/#19/#20** — см. magnitude-принцип выше: свипать сотнями-тысячами, не единицами.
- **#11 adaptive-passes + #14 re-promote** — синергия: re-promote выигрывает только на 2-м+ проходе,
  так что тестировать ВМЕСТЕ с adaptive-passes (≥3 passes), иначе re-promote почти no-op при max_passes=2.

## Регресс-чек (отдельный прогон, мелкие карты)
Победителей фазы 1/2 прогнать на rand-A (и room/maze) p64×t1, чтобы не сломать open-edge:
```
./scripts/run_remote.sh --scenarios rand-A room-A maze-A \
    --planners DEFAULT --schedulers DEFAULT --guidances DISABLE --executors PRIORITY_TPG \
    --env-sweep LORR_PLANNER_MODE=DEFAULT --env-sweep LORR_SCHEDULER_MODE=DEFAULT \
    --env-sweep <ПОБЕДИТЕЛЬ>=0,<val> --steps 10000 --parallel 64 --threads 1 --build-jobs 64
```

## После теста
- Победители (вне шума на fulfill БЕЗ rand-регресса) → сменить компилируемый дефолт в config.hpp,
  PR, eval-подтверждение. Каждый рычаг — отдельная ветка/PR (правило «одна ветка = один ресёрч»).
- Негативы → записать в results.md (что не сработало + причина), оставить флаг default-off.
