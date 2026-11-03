# 50. fulfill-C delay-стресс: SYNC_STEP vs STEP по лестнице delay

> Заведено 2026-07-11. Приоритет P1. Родня: [08](08_reclaim_orz_bos.md) (вернуть
> SYNC_STEP-конфиги), [41](41_pertick_dense_analysis.md) (per-tick/SYNC анализ),
> [47](47_reassign_task_switch_penalty.md). Память: `fulfill-c-delay-proxy`,
> `fulfill-c-horizon-trap`, `pertick-replan-fulfill-negative`.

## Зачем

**fulfill-C — наш главный разрыв на лидерборде** (score ≈0.517; конкурент ≈19272
против наших ≈9768, ~2×). Из того, что мы отправляли в тест-систему, известно:
**SYNC_STEP на fulfill-C даёт больше скора (~0.7), чем STEP.** Хотим понять
ПОЧЕМУ и превратить это в надёжный рычаг.

### Гипотеза (что реально отличает eval fulfill-C)

Локальные fulfill-A/C — наши реконструкции. Известно точно (test_system.md):
**точная карта** (`warehouse_long_corridor_large`), N=10000, action_cost (A=5/C=10),
sim_ticks (A=30k/C=25k), budget (A=5000/C=3000ms), numTasksReveal=1.5. **Скрыты**
(shared_environment.md §3) delay-ЧИСЛА (pDelay, min/maxDelay, seed, ratios).
Рабочая гипотеза: **eval delay-числа ВЫШЕ** нашего мягкого fulfill-C-guess
(pDelay=0.003, 2-8 тиков), ближе к верху диапазонов (pDelay до 0.02, магнитуда
до 200).

**Механизм провала (delay × action_cost=10):** STEP предсказывает мир на
action_cost=10 тиков вперёд и слепо доверяет плану весь интервал
(`LORR_ASYNC_STEP_RESYNC=0` default, коррекция расфазированных OFF —
`executor_dispatch.cpp:3353`). delay-событие внутри окна → агент не там, где
предсказано → ActionModel W'ит весь «паровозик» до конца окна (delay форсит W,
держит ребро: `Simulator.cpp:177`, `ActionModel.cpp:461-470`). При ac=5 (A) окно
вдвое короче → вдвое меньше экспозиция. **SYNC_STEP** ресинкает поближе к
per-tick → delay-десинк корректируется быстрее → «паровозик» не стоит всё окно.
Это объясняет, почему SYNC_STEP выигрывает именно на C и именно под delay.

## Что уже сделано (2026-07-11)

Добавлены 2 delay-стресс клона fulfill-C (та же карта/старты/поток задач,
agentCounter=10, sim_ticks=25000, budget=3000ms — отличается ТОЛЬКО `delayConfig`),
форма распределений (poisson/gaussian, gaussMeanRatio=0.5, gaussStdRatio=0.22,
seed=0) та же, растёт только интенсивность:

| сценарий | pDelay | minDelay–maxDelay | ~% времени агент в delay | файл |
|---|---:|---:|---:|---|
| fulfill-C (база) | 0.003 | 2–8 | ~1.5% | `example_problems/warehouse.domain/fulfill-C.json` |
| **fulfill-C-1** (промежуток) | 0.01 | 50–100 | ~43% | `.../fulfill-C-1.json` |
| **fulfill-C-2** (максимум) | 0.02 | 100–200 | ~75% | `.../fulfill-C-2.json` |

`~%` = duration/(duration + 1/pDelay), грубая оценка steady-state.
Вписаны в `scripts/benchmark.py` TEST_SYSTEM_PARAMS (sim_ticks=25000,
plan_budget_ms=3000), НЕ в `_TEST_SYSTEM_GROUP_KEYS` (не eval-задачи).
⚠ Лестница нелинейна (C→C-1 прыжок 1.5%→43%): если C-1 уже в режиме коллапса —
добавить более мягкую ступень (напр. pDelay=0.005, 8–30).

## Эксперимент (когда сервер освободится — сейчас занят)

**EPIBTX(3), SYNC_STEP vs STEP, на fulfill-C / fulfill-C-1 / fulfill-C-2.**
Чистая изоляция на EPIBTX(3) (не флагман PEPIBTX_LNS) — совпадает с исторической
SYNC_STEP-эпохой (#40-44). fulfill = крупная карта → `--parallel 4 --threads 16`.
Два прогона серийно (один build-каталог, mode — runtime-env):

```bash
# STEP
LORR_PLANNER=EPIBTX LORR_EPIBT_DEPTH=3 LORR_PLANNER_MODE=STEP \
  ./scripts/run_remote.sh --scenarios fulfill-C fulfill-C-1 fulfill-C-2 \
  --parallel 4 --threads 16 --build-jobs 64

# SYNC_STEP
LORR_PLANNER=EPIBTX LORR_EPIBT_DEPTH=3 LORR_PLANNER_MODE=SYNC_STEP \
  ./scripts/run_remote.sh --scenarios fulfill-C fulfill-C-1 fulfill-C-2 \
  --parallel 4 --threads 16 --build-jobs 64
```

### Что смотреть (метрики уже есть в benchmark.py)

- `numTaskFinished` (главная) по 3×2 ячейкам.
- `executor.active.agents_in_delay_max` / `_avg` — подтвердить рост delay-шторма
  C→C-1→C-2.
- `motion.congestion_share_of_wait` — «доля W из-за алгоритма = пробки/паровозики».

### Ожидание / критерий

Если гипотеза верна: с ростом delay (C→C-1→C-2) **STEP коллапсирует быстрее, а
преимущество SYNC_STEP растёт** (Δ = SYNC−STEP расширяется), и `congestion_share
_of_wait` под STEP взрывается сильнее, чем под SYNC. Тогда:
- разрыв eval fulfill-C **локализован в delay-robustness** — подтверждаем, что
  eval-delay выше нашего guess;
- **рычаг** = SYNC_STEP (или как минимум `LORR_ASYNC_STEP_RESYNC=1`) на fulfill-C
  → кандидат в сабмит, ожидаемо тянет score 0.517 → ~0.7 (как в истории).

Если Δ(SYNC−STEP) НЕ растёт с delay — delay не главная ось; вернуться к горизонту
(25k throughput-коллапс, `fulfill-c-horizon-trap`) и task-distribution.

## Дальше (после подтверждения)

1. Догнать вторую ось: `LORR_ASYNC_STEP_RESYNC=1` на STEP (дешевле полного SYNC —
   дропает stale-горизонт только расфазированным) vs SYNC_STEP.
2. Динамический anticipatory/contra congestion-λ (`dynamic_graph_guidance`,
   сейчас 0) — «разведи агентов от предсказанной встречки», ортогонально SYNC.
3. Проверить те же ступени на флагмане PEPIBTX_LNS (не только EPIBTX(3)).
4. Перегенерить distance-based задачи / errands K=5 (`generate_test_system_inputs.py`) —
   вторая скрытая ось.
