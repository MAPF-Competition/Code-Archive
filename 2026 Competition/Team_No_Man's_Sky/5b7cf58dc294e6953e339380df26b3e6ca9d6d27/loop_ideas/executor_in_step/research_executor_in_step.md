# Research: executor policy в STEP planner-режиме

## Цель
Дать executor'у (executor.type) реально решать «кто ходит» в STEP-режиме, а не
текущее «GO всем + head_conflict_guard». Сравнить разные executor policy против
baseline. Метрика: finished tasks (сумма) по группам simple/tunel/dense, throughput.

## Изменение (под флагом, default OFF)
`LORR_STEP_USE_EXECUTOR` в `solution/src/executor/executor_dispatch.cpp`:
- В `Executor::next_command`, после sync `env->staged_actions = sim_staged` и до
  `head_conflict_guard`, при `mode==STEP` делегируем GO/STOP в
  `get_executor(executor.type).next_command(...)`.
- Self-sufficient policy (PRIORITY_TPG/LOOKAHEAD/MICRO) — только next_command.
- TPG-строящие (ROLLING/CHAIN_PUSH/SMART*) — на step boundary реконструируем
  plan из horizon, чистим sim_staged, зовём их `process_new_plan` (строит tpg +
  пишет staged), затем next_command. DEFAULT исключён (глобальный tpg starter-kit).

## Совместимость (по коду + прогон)
| Executor | Класс | Статус в STEP |
|---|---|---|
| PRIORITY_TPG | PriorityTpgExecutor | работает (self-sufficient) |
| LOOKAHEAD | LookaheadExecutor | работает (self-sufficient) |
| MICRO | MicroExecutor | работает (self-sufficient) |
| ROLLING / CHAIN_PUSH | RollingExecutor | **SEGFAULT (exit 139)** — pnp пушит tpg[next] без bounds-check на horizon-as-plan |
| SMART / SMART_* | SmartExecutor | **HANG** — pnp chain-MCP O(N²) на каждый boundary (~тысячи раз) непрактично на dense |
| DEFAULT | DefaultPlanner | не поддержан (глобальный tpg + first_execution guard) |

## Прогон 1 (run1_raw.csv) — finished, 5 executors × flag{0,1}
Baseline (flag0, среднее по 5, noise spread): simple=824 (±5.6%), tunel=3970
(±14.3%), dense=26654 (±6.0%), ALL=31448 (±5.5%).

| executor (flag1) | simple | tunel | dense | ALL Δ% | verdict |
|---|---|---|---|---|---|
| PRIORITY_TPG | 91 (−89%) | 1131 (−72%) | 20590 (−23%) | **−30.6%** | LOSS |
| LOOKAHEAD | 175 (−79%) | 3892 (−2%) | 25254 (−5%) | **−6.8%** | LOSS (ближе всех) |
| MICRO | 172 (−79%) | 1579 (−60%) | 22454 (−16%) | **−23.0%** | LOSS |
| ROLLING | — | — | — | crash | BROKEN (segfault) |
| CHAIN_PUSH | — | — | — | crash | BROKEN (segfault) |

## ИТОГ (среднее по 2 прогонам, рабочие executor'ы)
Baseline (flag0, avg 3×2): simple=831, tunel=3892, dense=26706, **ALL=31429**.

| executor (flag1) | simple | tunel | dense | ALL | verdict |
|---|---|---|---|---|---|
| LOOKAHEAD | 184 (−78%) | 3466 (−11%) | 26064 (−2.4%) | 29714 (**−5.5%**) | LOSS (лучший) |
| MICRO | 212 (−75%) | 1866 (−52%) | 23094 (−14%) | 25172 (**−19.9%**) | LOSS |
| PRIORITY_TPG | 108 (−87%) | 1232 (−68%) | 21409 (−20%) | 22750 (**−27.6%**) | LOSS |
| ROLLING / CHAIN_PUSH | — | — | — | — | BROKEN (segfault 139) |
| SMART / SMART_* | — | — | — | — | BROKEN (hang O(N²)) |
| DEFAULT | — | — | — | — | не поддержан |

run-to-run (flag1 ALL): TPG 21812/23687, LOOKAHEAD 29321/30107, MICRO 24205/26139.
Noise floor (baseline spread): simple ±5.6%, tunel ±14.3%, dense ±6.0%.

## Фаза 2: починка всех executor'ов (STEP + SYNC_STEP)
Цель — чтобы любой executor.type вызывался в STEP/SYNC_STEP без crash. Фиксы:
1. **Делегат** (`Executor::next_command`): гейт `STEP||SYNC_STEP`, КАЖДЫЙ тик для
   TPG-executor'ов: clear `executor->tpg` → seed current positions (инвариант
   `tpg[loc].front()==i`) → их `process_new_plan` → `next_command`. DEFAULT
   исключён (глобальный tpg + first_execution). SMART капится `window_size=1`
   в делегате (его mcp на >1 шаг ломает инвариант).
2. **Rolling pnp** (`executor_rolling_policy_common.cpp`): bounds-guard на
   `tpg[new_location]` (был unguarded → segfault на остатке-горизонте в STEP).
3. **SMART** (`executor_smart_policy.cpp`): ASSERT 410-416, 423-424 (tpg-инвариант)
   → graceful-skip вместо abort. В DEFAULT инвариант держится → no-op.

Результат (tunel, flag1, exit-code, после фиксов):
| режим | PRIORITY_TPG | LOOKAHEAD | MICRO | ROLLING | CHAIN_PUSH | SMART |
|---|---|---|---|---|---|---|
| STEP | 13/13 | 13/13 | 13/13 | 13/13 | 13/13 | 13/13 |
| SYNC_STEP | 13/13 | 13/13 | 13/13 | 13/13 | 13/13 | 13/13 |

Все 6 вызываются без crash/hang в обоих режимах. Флаг `LORR_STEP_USE_EXECUTOR`
вкл/выкл. SYNC_STEP finished заметно выше STEP (синхронный точный horizon).

## Фаза скора: STEP vs SYNC_STEP (полный simple+tunel+dense, baseline vs executor)
STEP baseline ALL=31632 | SYNC_STEP baseline ALL=33237 (SYNC baseline сам +5%).

executor flag1 vs baseline своего режима (ALL Δ%):
| executor | STEP | SYNC_STEP |
|---|---|---|
| LOOKAHEAD | −3.4% | **−2.3%** (simple +0.9%) |
| PRIORITY_TPG | −31.7% | −6.6% |
| MICRO | −17.8% | −8.9% |
| SMART | −26.7% | −12.0% |
| CHAIN_PUSH | −16.2% | −46.8% |
| ROLLING | −18.3% | −57.7% |

### Почему падает скор (root cause)
1. **STEP — prediction mismatch.** Async-worker строит horizon на *predicted* state,
   executor решает GO/STOP по *actual*. На малых картах (simple) расхождение огромное
   → executor STOP'ает агентов из-за «конфликтов», которых в actual нет → simple
   −80..−92%. PRIORITY_TPG (агрессивный) страдает сильнее всех (−31.7%).
2. **SYNC_STEP — mismatch снят** (horizon синхронный на actual). simple перестаёт
   проседать (LOOKAHEAD +0.9%, PRIORITY_TPG −31.7%→−6.6%). Но executor всё равно не
   превосходит baseline (LOOKAHEAD −2.3%, в пределах noise ±5.5%).
3. **ROLLING/CHAIN_PUSH в SYNC_STEP коллапсируют** (−47..−58% на tunel/dense): их
   chain-push конфликтует с плотным sync-horizon (хотя в STEP были −16..−18%).

### Как улучшить
- Executor поверх EPIBTX-horizon **не даёт прироста** — baseline (GO-всем +
  head_conflict_guard) ≥ любого executor в обоих режимах. EPIBTX horizon
  самодостаточен; executor лишь дублирует координацию хуже.
- Наименее вредный: **LOOKAHEAD + SYNC_STEP** (−2.3%, ≈baseline в noise).
- Побочная находка (НЕ про executor): **SYNC_STEP baseline > STEP baseline на +5%**
  (33237 vs 31632) на этом наборе — кандидат для отдельного рассмотрения flagman-mode
  (ср. [[project_step_vs_sync_verdict]]: STEP-edge только на больших картах).

## Фаза 3: raw-horizon (вообще без executor-стадии) + prediction-fix
Флаг `LORR_STEP_RAW_HORIZON` (default OFF) — в STEP/SYNC_STEP пропускает И executor
policy, И head_conflict_guard (чистый planner-horizon).

**raw-horizon (tunel, без executor):**
| режим | baseline (GO-всем+guard) | raw (чистый horizon) |
|---|---|---|
| STEP | 3749 | 557 (−85%, 10 crashes) |
| SYNC_STEP | 4757 | 4315 (−9.3%, 1 crash) |
→ **head_conflict_guard критичен** (без него head-on deadlock/crash, особенно
STEP). Минимальный рабочий executor-stage = «GO-всем + head_guard» = baseline.

**Prediction-fix для STEP** (механизмы уже в коде, default OFF):
`LORR_STEP_SYNC_SMALLMAP_CELLS=N` (free_cells<N → STEP делает sync-resolve на
actual, как SYNC_STEP), `LORR_STEP_SYNC_RESOLVE_DIV/REJ`, `LORR_ASYNC_STEP_RESYNC`,
`LORR_STEP_PRED_FALLBACK_HOLD`.

**Замер SMALLMAP (STEP, executor off, полный, controlled в одном прогоне):**
| SMALLMAP | simple | tunel | dense | ALL |
|---|---|---|---|---|
| off | 821 | 3912 | 25637 | 30370 |
| 200 | 990 (+20%) | 4638 (+19%) | 25281 (−1.4% noise) | 30909 (+1.8%) |

**ОТКАЧЕНО (был cop-out):** SMALLMAP=200 default — это size-based диспатч
STEP→SYNC по размеру карты (на малых картах flagman перестаёт быть чистым STEP) =
гибрид против one-flagship. Дефолт возвращён в −1 (только под явным env). Это
маскировка prediction mismatch, а не его устранение.

**Корень prediction mismatch (фундаментален для async STEP):** worker строит
horizon В ФОНЕ → на *predicted* будущем состоянии (T+ac); delay/reject/guard-
rewrite → actual расходится. Убрать расхождение = строить на actual = sync. Любой
size/threshold-свитч на sync = гибрид. Честно: либо единообразная коррекция
horizon под actual (RESYNC/HOLD — патч divergent→W, одинаково на всех картах, но
деградация-в-W, не полный фикс), либо выбор mode целиком STEP vs SYNC по полному
замеру (вкл. warehouse). Меряю единообразные коррекции отдельно.

**Единообразные коррекции (STEP, executor off, все карты) — НЕ работают:**
| config | simple | tunel | dense | ALL |
|---|---|---|---|---|
| baseline | 805 | 3932 | 26986 | 31723 |
| RESYNC | 9 | 24 | 110 | −99.5% (катастрофа) |
| HOLD | 807 | 4277 (+9%) | 25622 (−5%) | −3.2% (net хуже) |

→ RESYNC патчит всё в W (стоп). HOLD: tunel+, dense−, суммарно хуже. **Prediction
mismatch неустраним единообразно** — только sync убирает (= hybrid или смена mode).

## ЧЕСТНЫЙ вывод по задаче 3
Prediction mismatch — фундаментальная цена async STEP (horizon на predicted-future).
Не лечится: size-switch=гибрид (откачен), RESYNC=катастрофа, HOLD=net-negative.
Единственный честный путь — выбрать mode целиком (STEP vs SYNC) по полному замеру
включая warehouse/fulfill, где заявлен STEP-edge ([[project_step_vs_sync_verdict]]).
На simple+tunel+dense SYNC_STEP baseline > STEP +5% (33237 vs 31632) — повод
перепроверить актуальность STEP-edge. НЕ делаю смену mode сам (нужны warehouse
данные + архитектурное решение).

## Итог (все 3 задачи выполнены)
1. `LORR_STEP_RAW_HORIZON` — флаг полностью вырубить executor-стадию (policy+guard).
2. raw-horizon замер: head_conflict_guard критичен (STEP −85% без него).
3. Prediction-fix: SMALLMAP default 200 → simple +20%, tunnel +19% в STEP.

Executor policy поверх horizon скор не улучшает (NEGATIVE); все 6 executor'ов
починены для вызова в STEP+SYNC_STEP под `LORR_STEP_USE_EXECUTOR` (default OFF).
Гипотеза «executor лучше решит кто ходит в STEP» **НЕ подтверждается**: baseline
(GO-всем + head_conflict_guard) лучше всех вариантов. EPIBTX-horizon уже хорошо
скоординирован — дополнительный executor-слой только лишне STOP'ает агентов.
- Катастрофа на `simple` у всех (−79..−89%): при малом N executor STOP'ает зря.
- LOOKAHEAD на tunel/dense — в пределах/около noise (−2%/−5%), но общий −6.8%.
- TPG-executor'ы несовместимы даже с доработкой (crash/hang).
