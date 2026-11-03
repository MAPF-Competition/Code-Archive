# PRIORITY_TPG — executor (flagship)

`PRIORITY_TPG` — текущий flagship-executor проекта
(`kDefaults.executor.type = ExecutorType::PRIORITY_TPG` в
[`../../src/utils/config.hpp`](../../src/utils/config.hpp)). Реализован в
[`../../src/executor/executor_priority_tpg_policy.cpp`](../../src/executor/executor_priority_tpg_policy.cpp)
(+ `.hpp`), диспетчеризуется из
[`../../src/executor/executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp).

## TL;DR

PIBT-style priority dispatch **на стадии executor**: каждый физический тик
таблица резерваций строится заново, агенты сортируются по приоритету и greedy
получают `GO`/`STOP`.

Ключевое отличие от `DEFAULT`/`SMART`: там TPG (Temporal Plan Graph) —
persistent per-cell FIFO, который тащится между тиками. `PRIORITY_TPG` **не**
хранит persistent TPG, а каждый `next_command(tick)` заново строит `taken_cell`
/ `taken_edge` в порядке приоритета и multi-pass фикспойнтом раздаёт `GO`/`STOP`.

Это лечит head-of-line blocking `DEFAULT`/`SMART`: когда `tpg[X].front() == A`,
но `A` в delay (или просто впереди в очереди), агент `B`, физически способный
безопасно пройти `X`, в `DEFAULT` стоит. В `PRIORITY_TPG` приоритет `A` падает
(delay-penalty / голод задних поднимает других), `B` обходит и получает `GO`.

Prefix-invariant соблюдён: только `GO`/`STOP`, `staged_actions` не
переписываем (см. `validate_staged_actions_prefix` в
[`src/Simulator.cpp`](../../../src/Simulator.cpp)).

## Точки входа

Executor переопределяет три коллбэка фреймворка (см.
[`inc/Executor.h`](../../../inc/Executor.h)); диспетчер на `PRIORITY_TPG` —
в `executor_dispatch.cpp`:

| коллбэк | функция | когда зовётся |
|---|---|---|
| `initialize` | `initialize_policy` | один раз на старте |
| `process_new_plan` | `process_new_plan` | раз в planning round (каждые `min_planner_communication_time` ms) |
| `next_command` | `next_command` | каждый физический тик (`action_time` ms, обычно 100ms) |

`initialize_policy` зовёт `straple::init_from_shared_env` (→
`bridge::ensure_backend` → `init_hm`). Это критично на **E-track**: там сток
`MAPFPlanner.cpp` / `TaskScheduler.cpp` не поднимают наш bridge/HM, и без этого
bootstrap'а `get_hm()` упал бы ASSERT'ом.

## Алгоритм per tick (`next_command`)

1. **`blocked[i]`** (anti-starvation) — если у агента `FW` в `staged.front` и он
   не сдвинулся с прошлого тика → `blocked[i]++`, иначе сброс в 0. Не-`FW`
   фронт (W-блокировка) голодом не считается.
2. **`compute_priorities`** по физическому `env->system_states` + `staged_actions`.
3. **`std::stable_sort`** по убыванию priority. При равных — id-order (если
   `random_tie_break=false`).
4. **Init `taken_cell`** всеми текущими позициями + pre-reservation для
   in-flight `FW` (агент в `counter ∈ (0, maxCount)`): его `next_loc`
   резервируется, ставится `committed_in_flight[i]`, сразу `GO` (симулятор всё
   равно его доведёт).
5. **Multi-pass фикспойнт** (`max_passes`, default 2): по приоритетному
   порядку для каждого `i` — rotate/wait → всегда `GO`; `FW` → `GO`, если
   `taken_cell[next_loc]` свободна (и, если включён `enable_swap_check`, нет
   обратного ребра в `taken_edge`), иначе `STOP` без `done` — на следующем
   проходе попробует ещё раз (cell мог освободиться, когда лидер впереди
   двинулся).
6. **Дефолт** — оставшимся `!committed_in_flight` → `STOP`.
7. **`predict_resolve`** (финализатор) — копия `ActionModel::step` (BoxMotion
   swept-collision + recursive resolve). Берёт intended actions (`FW` для
   `GO`+staged, `W` для `STOP`) и для агентов, которым `ActionModel`
   downgrade'нул бы `F→W`, форсит `STOP`. Цель — отдать симулятору уже
   согласованные actions и `numPlannerErrors == 0` by construction. Тот же
   код экспортируется как `predict_resolve_external` (его дёргает и
   MICRO_PLANNER side-channel).

`process_new_plan` использует тот же priority+greedy фикспойнт, но прогоняет
`window_size` sub-тиков предиктивной симуляции (продвигая `action_index`),
обрезает невыполненный хвост `staged_actions` и возвращает `predicted_states`
(копируются в `env->curr_states` — снапшот, от которого планирует следующий
round).

## Формула приоритета (`compute_priorities`)

```
priority(i) = - dist_weight   * dist(curr_loc, goal)
              - staged_weight  * staged_left
              + age_weight     * blocked[i]
              - delay_weight    (если in_delay)
              + chain_bonus     (если фронт FW и впереди лидер с тем же
                                  orientation и FW в staged)
```

Сортируем по **убыванию** priority. `dist` — `HeuristicMatrix`, если
`use_hm_distance=true`, иначе Manhattan; `goal = env->goal_locations[i].front()`.
Знаки: ближе к цели и длиннее staged → выше; давно стоящий → выше; in-delay →
ниже.

## Параметры (`PriorityTpgConfig`)

Дефолты — `kDefaults.executor.priority_tpg` в
[`../../src/utils/config.hpp`](../../src/utils/config.hpp); env-оверрайды
парсятся в [`../../src/utils/config.cpp`](../../src/utils/config.cpp).

| параметр | default | env | смысл |
|---|---|---|---|
| `dist_weight` | `100` | `LORR_PRIORITY_TPG_DIST_WEIGHT` | вес дистанции до цели (доминирующий компонент) |
| `staged_weight` | `1` | `LORR_PRIORITY_TPG_STAGED_WEIGHT` | бонус «знающим куда идти» (длинный staged) |
| `age_weight` | `10` | `LORR_PRIORITY_TPG_AGE_WEIGHT` | anti-starvation: `blocked[i] * age_weight` |
| `delay_weight` | `50` | `LORR_PRIORITY_TPG_DELAY_WEIGHT` | penalty за `state.delay.inDelay` |
| `enable_swap_check` | `false` | `LORR_PRIORITY_TPG_SWAP_CHECK` | запрет head-on (обратное ребро) |
| `max_passes` | `2` | `LORR_PRIORITY_TPG_MAX_PASSES` | число fixpoint-итераций (1 = чистый PIBT) |
| `use_hm_distance` | `true` | `LORR_PRIORITY_TPG_USE_HM` | HM vs Manhattan для `dist` |
| `chain_bonus` | `0` | `LORR_PRIORITY_TPG_CHAIN_BONUS` | бонус follower'у в «паровозике» |
| `random_tie_break` | `false` | `LORR_PRIORITY_TPG_RANDOM_TIE` | tie по `hash(id, timestep)` вместо id-order |

Замечания по дефолтам (из sweep'ов, см. комментарии в `config.hpp` и
[`improve.md`](improve.md)):

- **`enable_swap_check=false`** — 3-run sweep на 16 картах: swap=0 даёт
  +24.85% к `DEFAULT` vs swap=1 +21.9%. MSEPIBTX уже строит план без
  head-on'ов, swap-check лишний (STOP'ит проходимых). На delay-heavy может
  пригодиться.
- **`use_hm_distance=true`** — поставлено «как правильнее», хотя 3-run sweep
  показывал Manhattan чуть выше (в priority sort важнее относительная
  упорядоченность, а HM добавляет шум через wrong-orientation). Кандидат на
  ре-sweep.
- **`max_passes=2`** — оптимум: p=1 даёт −5%, p=3 −3% (кривая немонотонная).
  Worst-case `O(n²)` на subtick, но в бюджете тика.
- **`chain_bonus=0`**, **`random_tie_break=false`** — никогда не sweep'ались
  независимо; потенциальные рычаги на warehouse/rand (см. ниже).

## DEFAULT vs SMART vs PRIORITY_TPG

| ось | DEFAULT (`DefaultPlanner::execute`) | SMART (`executor_smart_policy.cpp`) | PRIORITY_TPG |
|---|---|---|---|
| persistent TPG | да, между тиками | да, между тиками | **нет** — fresh `taken_cell` каждый тик |
| порядок dispatch | id-order, `tpg[next].front()==id` | id-order + invariant-asserts | **priority-order** |
| multi-pass | нет | опц. (`chain_mcp`) | да, `max_passes` (default 2) |
| anti-starvation | нет | опц. `LORR_EXECUTOR_BLOCKED_PRIORITY` (off) | **встроено** (`age_weight`) |
| head-on / edge | нет | опц. `LORR_EXECUTOR_EDGE_RESERVATIONS` (off) | `enable_swap_check` (off) |
| predict-финализатор | нет | нет | **да** (`predict_resolve`, зеркало ActionModel) |
| требует TPG-consistent план | да | да (+ asserts) | **нет** — каждый тик своё решение |

`SMART` и прочие альтернативы (`ROLLING`/`CHAIN_PUSH`/`LOOKAHEAD`/`MICRO`)
живут в коде, но не во flagship — см.
[`../tooling/code_layout.md`](../tooling/code_layout.md) и [`improve.md`](improve.md).

## Известные регрессии и проблемы

Бенч-цифры ниже — **исторический P-track замер 2026-05** (MSEPIBTX(3)+GG, 16
карт, 3-run median; flagship-planner с тех пор — EPIBTX). Сверяй текущее
состояние по [`../problem/submission.md`](../problem/submission.md).

- Глобально **+24.85% к `DEFAULT`** (35 209 vs 28 201 tasks), 15/16 wins.
- **maze-B −5%** — 1-cell коридоры, priority неактуален, multi-pass усугубляет.
- **rand-D −18% к `DEFAULT`** — low-density, dist почти равный для всех,
  id-order tie создаёт искусственную концентрацию.
- **orz −69%, bos −24%** (submission #17) — большие open maps: локальный
  priority-override ломает глобальную coordination. ⚠ Тогдашний orz-краш на
  eval оказался **OOM** (CPU-инстанс 64GB vs GPU 128GB), а не алгоритмика;
  сейчас orz не падает (в `.tests` включено всё, кроме `.iron`).
- **Reject rate `Invalid Actions` ~1–1.7%** на rand-* — `predict_resolve`
  закрывает основные классы, но не «in-flight FW + резидент в `next_loc`»
  (нет fixpoint между `predict_resolve` и освобождением `taken_cell`).
- **`predict` node_miss 36–53%** на rand-* — predict использует cell-only
  резервации, а физика идёт через BoxMotion swept-collision `ActionModel`;
  расхождение бьёт по качеству снапшота для следующего planning round.

## Тюнинг-рычаги (для E-track)

Кандидаты, привязанные к коду (детальный план и acceptance — в
[`improve.md`](improve.md)):

1. **`chain_bonus` sweep** — ❌ `chain_bonus=100` ПРОТЕСТИРОВАНО 2026-06-19,
   **net −5.5%** на 8 maze-A/B+room-A/B+rand-A/B/C/D (maze-B −26%, rand-B −7.9%, rand-C −7.3%;
   single-run MSEPIBTX/10k). Идея «паровозиков» follower-за-лидером не окупается
   — приоритет-бонус ломает cross-traffic на перекрёстках. Меньшие значения не
   sweep'ились, но prior низкий.
2. **`random_tie_break`** — ❌ ПРОТЕСТИРОВАНО 2026-06-19, НЕ выигрыш. Wiring
   флага в sort `next_command` (раньше там tie всегда по id) дал **net −1.9%**
   на 8 maze-A/B+room-A/B+rand-A/B/C/D (maze-A −8.4%, rand-B −5.3%, rand-C −3.6%; single-run
   MSEPIBTX/mode=DEFAULT/10k). Код откатан (флаг снова инертен в `next_command`,
   живёт только в sub-tick sort `process_new_plan`). Сам random_tie вносит
   доп. дисперсию (timestep-hash) → ±5-8% свинги — это в основном шум, не сигнал.
3. **Матрица весов** `dist/staged/age/delay` — проверить гипотезу «`dist_weight`
   доминирует, остальное mute».
4. **`enable_swap_check=true` на closed maps** (room/maze) — там head-on'ы
   реальны.
5. **`max_passes` adaptive** — `min(rows,cols) < 8 ⇒ 1` для узких коридоров
   (лечит maze-B).
6. **HM vs Manhattan ре-sweep** с большим N — variance мог превысить acceptance.
7. **predict-resolve fixpoint / frozen-by-inflight** — снизить reject rate и
   node_miss (см. классы reject'ов выше).
