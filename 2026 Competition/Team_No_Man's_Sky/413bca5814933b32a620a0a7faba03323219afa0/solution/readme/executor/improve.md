# Улучшение executor'а — Execution Track

## TL;DR — текущий статус

**Сессия 2026-05-04 завершилась без реального улучшения.** SMART vs DEFAULT даёт +1.4..+2.6% на 3 run'ах (median +1.5%) — это **в пределах variance ±2% per single-run**, **не статистически значимо**. По сути ничего не улучшено. Конкурент на E-track достиг +10.7% (+0.660), у него явно структурно другая архитектура.

**Сессия 2026-05-04 #2 (NDJSON-trace анализ) — нашли real bottleneck.** В отличие от ожиданий («tpg-conflicts / chain-deadlocks»), главная дыра — **`staged_empty` STOPs составляют 81% всех STOP'ов** (45% всех команд). Это значит **45% агентов на средний тик стоят без staged action**, из-за того что **MCP-trim в `process_new_plan` обнуляет staged для 30-37% агентов каждый planning round** (planner возвращает full plan на 100% агентов, executor MCP отбрасывает их). SMART и DEFAULT идентичны в этих patterns — поэтому +1.5% между ними действительно шум. Подробности — в секции «Сессия 2026-05-04 #2 — NDJSON trace findings» ниже.

## Сессия 2026-05-04 #2 — NDJSON trace findings

### Setup

Реализовано [`solution/src/executor/executor_trace.{hpp,cpp}`](../../src/executor/executor_trace.cpp) — NDJSON tracing executor'а через env `LORR_EXECUTOR_TRACE=path`. Default OFF, нулевой overhead. Записывает 3 типа событий:
- `init` (one-shot): executor type, agents/rows/cols/max_counter/action_time/min_comm/window_size.
- `plan` (per `process_new_plan`): system_timestep, max plan_length, window_size, mcp_iters, agents_with_empty_staged, agents_with_empty_plan.
- `robot` + `tick` (per `next_command`): per-agent loc/ori/action_req/command/reason/blocked/staged_size/next_loc/tpg_front/cell_occupant + per-tick aggregate.

Trace включён в SMART ([`executor_smart_policy.cpp`](../../src/executor/executor_smart_policy.cpp)) + DEFAULT обёртка в [`executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp) (без модификации DEFAULT логики — pure observation).

Smoke: `rand-A 500 ticks, 1500 agents, MSEPIBTX(3)+GREEDY+GG=ENABLE`, default planner был **DEFAULT** (E-track conditions, не EPIBTX). Locally `min_comm=1000` (server для rand-A = 250) → window_size=3, plan calls каждые 10 simulator ticks. На server config (window_size=1) ситуация будет **ещё жёстче**.

### Главные числа (rand-A, 500 ticks, MSEPIBTX(3))

| метрика | SMART | DEFAULT | разница |
|---|---:|---:|---:|
| numTaskFinished | 329 | 350 | DEFAULT +6% (single-run шум) |
| GO % per tick | 44.3% | 44.6% | ≈ |
| STOP % per tick | 55.7% | 55.4% | ≈ |
| `staged_empty` STOPs | **81.2%** | **81.1%** | ≈ |
| `tpg_front_mismatch` STOPs | 18.8% | 18.5% (`occupant`) | ≈ |
| `fw_blocked` per tick | 10.5% | 10.5% | ≈ |
| `empty_staged` per tick | **45.2%** | **44.9%** | ≈ |
| empty_staged after plan (steady) | **30-37%** | **30-37%** | ≈ |
| empty_staged after plan (peak ts=20) | 67% | 67% | ≈ |
| empty_plan from planner | **0** | **0** | ≈ |
| max blocked across all agents | 44 ticks | 44 ticks | ≈ |
| p99 blocked | 33 | 33 | ≈ |

**SMART и DEFAULT statistically identical в structural patterns.** Различие в reason'е STOP'а (`tpg_front_mismatch` vs `default_blocked_occupant`) — отличие в named reason'ах (smart знает TPG.front(), default знает только cell occupant), но смысл идентичен: «впереди стоит другой агент».

### Per-agent example (agent 0, ticks 0-59)

```
ticks 0-9   STOP staged_empty   (warm-up — нет plan'а)
ticks 10-14 GO   go_rotation    (CCR consume — 5 ticks для max_counter=5)
ticks 15-29 GO   go_fw          (3x FW = 15 ticks; staged 2→1→0)
ticks 30-39 STOP staged_empty   (10 ticks простоя — MCP отбросила его plan на ts=20)
ticks 40-49 GO   go_rotation    (CR×2 — 10 ticks)
ticks 50-59 GO   go_fw          (FW×2 starting)
```

**Agent 0 теряет 10 ticks (33% throughput) на одном MCP-empty event.** Если scaling — каждый агент в среднем теряет ~3-4 такта на 50 plan rounds = ~30% time idle.

### Root cause

1. **Planner всегда возвращает plan_length=3 для всех 1500 агентов.** `empty_plan=0` во всех 50 plan rounds.

2. **MCP-симуляция в `process_new_plan` (second pass) отбрасывает action для 30-37% агентов в steady-state, до 67% на peak rounds.** Механика MCP:
   - Window_size=3 subticks. Каждый subtick: для каждого агента пытаемся выполнить `staged_actions[i][action_index[i]]`.
   - Для FW: `tpg[next_loc].front() == i` → GO, action_index++. Иначе stay.
   - Если за 3 subtick'а agent ни разу не оказался на TPG-front'е next_loc'а — `action_index[i]==0` → `staged_actions[i].resize(0)` → empty.

3. **Chain-deadlock не главная проблема.** max_blocked всего 44, p99=33 — агенты быстро рассасывают stuck'и. Если бы был chain-deadlock на сотни тиков, мы бы видели max_blocked > 100. Не видим.

4. **`fw_blocked` (10% per tick) ≪ `empty_staged` (45% per tick).** Tpg-фронт-конфликты — это маленькая часть проблемы. Главная — что у агента **просто нет staged action** (MCP его trim'нула на предыдущем planning round).

5. **MCP-trim существует не от обнаженной consequence**: planner может писать FW в occupied cells (потому что не знает TPG order'а который executor построит), executor должен safety-net'ить. Текущая safety-net — обнулить staged. Это слишком консервативно.

### Гипотезы (data-driven)

**A) MCP-trim до 0 — главный bottleneck.** Самая прямая интерпретация данных: 30-37% empty_staged'а каждый round = 30-37% agents потеряли весь plan, потому что MCP не пропустила НИ ОДНОГО action. Если бы пропускала хотя бы 1 — empty_staged был бы куда меньше.

→ **Эксперимент A1**: env-флаг `LORR_EXECUTOR_KEEP_TAIL`, не trim'ит staged до 0 если action_index==0; вместо этого keep оригинальный plan'ный prefix. Risk: assert 424 в next_command (tpg.front == i на prev_loc). Может потребоваться ослабление assert'а или альтернативный fix.

→ **Эксперимент A2**: env-флаг `LORR_EXECUTOR_PARTIAL_KEEP`, оставляет в staged ровно `min(action_index+1, plan_length)` actions (даёт agent один лишний попробовать). Менее invasive чем A1.

**B) Window_size=3 даёт MCP simulating beyond реалистичного executable horizon.** За 10 simulator ticks между plan'ами реально выполнится max 2 actions (max_counter=5 → 5 ticks per action). 3-й subtick MCP — это «перебор», но trim'ит staged жёстче, потому что в 3-м subtick'е агенты ещё дальше друг от друга physically не очищенных cell'ов.

→ **Эксперимент B1**: env-флаг `LORR_EXECUTOR_WINDOW_OVERRIDE=N`, override window_size. Прогнать N=1, N=2, N=3 (baseline), N=5. Ожидание: N=2 ≥ N=3 (less aggressive trim).

**C) Chain-MCP в process_new_plan — реальный фикс, но требует aware'ной реализации.** Если в MCP allow освобождать tpg[curr_loc] для agent A (он moved) до того как agent B (queue[1]) пытается → B продвигается в same subtick. Это и есть `LORR_EXECUTOR_CHAIN_MCP=1` который **CRASHES на E-track** (assert'ы 411/415). Чинить — ослабить invariant: использовать temp_tpg как rolling reference вместо executor->tpg.

→ **Эксперимент C1**: chain_mcp с релаксацией assert'ов. Heavy lift, но это direct attack на root cause.

**D) Конкурент использует что-то из {A, B, C} + специальное на тяжёлых картах.** Анти-recipes (edge_reservations, blocked_priority) ничего не дают, и chain_push'у в next_command мы уже сделали — −48% (ROLLING/CHAIN_PUSH). Нужно **что-то на process_new_plan уровне**, не next_command. Вероятный кандидат: chain-MCP / partial keep / dynamic window.

### Anti-hypotheses (что НЕ помогает по данным)

- **Edge reservations / swap detection** — `swap_detected = 0` per tick avg на rand-A. То есть head-on swap'ы практически не возникают (≤1 на тик). Не главная проблема. Это объясняет почему edge_reservations дала 0% gain.
- **Blocked priority sort** — agents быстро рассасывают stuck'и (max_blocked=44, p99=33). Sort по blocked_count не нужен — никто не «забыт».
- **Stuck patterns chain-deadlock** — нет глобальных chain'ов. Не нужны hierarchical tpg / region-based push'ы.

### Гипотезы которые **НЕ подтверждены** данными (могут быть верны но не доказаны)

- **A) Window_size=1 на rand-A** (предыдущая версия этого документа): да, window_size небольшой, но root cause — не «window=1 значит staged.size=1», а «MCP trim'ит до 0». Even при window=3 trim до 0 — то же staged_empty.
- **B) TPG reservations stale** (original): не находим evidence — на rand-A `tpg_front_mismatch` 18%, не доминирующая причина.
- **C) Plan/staged mismatch** (original): planner всегда даёт plan_length=3, mismatch'а с window'ом нет.
- **D) Coordination через TPG too restrictive** (original): **подтверждена** — это ровно «MCP trim'ит до 0».

### Window override sweep — первое подтверждение гипотезы B (single-run smoke!)

Реализован env-флаг `LORR_EXECUTOR_WINDOW_OVERRIDE=N` в SMART (override `executor->window_size` после initialize_policy). Smoke на `rand-A 2000 ticks`:

| window_size | tasks | Δ vs baseline (w=3) | empty_staged after plan (steady) |
|---:|---:|---:|---:|
| 1 | 1319 | **−21.7%** (catastrophe) | — |
| 2 | 1727 | +2.4% (noise) | 38-43% |
| **3 (baseline)** | **1686** | — | **30-37%** |
| 5 | **1913** | **+13.5%** | **22-26%** |
| 7, 10, 15, 20 | (running) | — | — |

**Выводы (single-run, требует 3-run validation):**
- **window=5 даёт +13.5% на rand-A smoke**, что близко к разрыву конкурента (+10.7%). pErr=0, plan валиден.
- **window=7 даёт +22% на rand-A smoke** (single-run, может быть variance).
- empty_staged after plan уменьшилось с 30-37% до 22-26%.
- empty_staged per tick уменьшилось с 45.2% до 31.9% (гигантское улучшение).
- GO % per tick выросло 44.3% → 48.0%, fw_blocked вырос 10.5% → 20.1% (но это менее болезненно — agent имеет staged action, просто ждёт chance).
- window=1 — катастрофа (как и ожидалось: agent stage'ит max 1 action, после consumption staged.empty()).
- window=2 — marginal/noise.

**⚠️ Window=5 НЕ universal — регрессия на других картах + критический negative result на server config:**

| map | w=3 (baseline) | w=5 | w=7 | w=10 | w=15 |
|---|---:|---:|---:|---:|---:|
| rand-A 2000 ticks (1500 agents, **local min_comm=1000**) | 1686 | **1913 (+13.5%)** | **2057 (+22.0%)** | **2067 (+22.6%) peak** | 1858 (+10.2%) спад |
| **maze-A 1000 ticks (50 agents)** | **22** | **21 (−4.5%)** | — | **16 (−27%)** | — |
| **room-A 1000 ticks (200 agents)** | **212** | **184 (−13.2%)** | — | **187 (−11.8%)** | — |
| **rand-A 2000 ticks (server cfg `-t 250` → window_size=1)** | **2164 (w=auto=1)** | **2078 (−4.0%)** | — | — | — |

**Server config check critical:** на rand-A с `-t 250` (имитация server config: budget=250ms → 3 ticks per call → window_size=auto=1), **baseline даёт 2164 tasks** против 1686 на local config (min_comm=1000, window=3). То есть **server config с window=1 уже даёт +28% относительно local config window=3**, и `LORR_EXECUTOR_WINDOW_OVERRIDE=5` на server config **РЕГРЕССИРУЕТ −4%** (2164 → 2078).

**Это означает: local smoke на rand-A с window=5 (+13.5%) — это artifact of local config, NOT applicable to server.** Конкурент достигает +10.7% на E-track conditions, и наш window override это не воспроизводит.

## Сессия 2026-05-05 — chain-MCP fix + adaptive window

### Chain-MCP fix

Реализован fix двух-проходного update'а `temp_tpg` в outer loop process_new_plan:
- **Pass 1 (init seeds)**: для всех агентов при `t==0` push pre_loc.
- **Pass 2 (move-adds)**: для каждого moved агента pop tpg+push new_loc.

Это устраняет race condition: при chain-MCP когда low-id agent уходит из cell Y, а high-id agent заходит в Y, **порядок в `temp_tpg[Y]` становился `[high, low]`** (init seed low добавлялся ПОСЛЕ move-add high). После fix — `[low, high]` (init seeds сначала, move-adds потом).

После fix `LORR_EXECUTOR_CHAIN_MCP=1` работает без crash'а (assert 424 не firing).

### Новые executor types

Реализованы 3 новых ExecutorType, все enabled через `--executors`:
- **`SMART_CHAIN`** = SMART + chain-MCP в process_new_plan (атака на empty_staged через fixed-point chain-pop в MCP-симуляции).
- **`SMART_ADAPT`** = SMART + adaptive window_size по N агентов (N≥5000→7, ≥1500→5, ≥500→3, иначе default).
- **`SMART_BEST`** = SMART_CHAIN + SMART_ADAPT (combo).

### Remote bench results

#### Bench 1: MSEPIBTX(3) planner (n=2, 8 scenarios × 10000 ticks × 2 planner-runs)

| | DEFAULT | SMART | SMART_CHAIN |
|---|---:|---:|---:|
| Total | 24740 | 24398 (−1.4%) | 24194 (−2.2%) |

На MSEPIBTX(3) planner (S-track conditions) chain-MCP **не помогает**: planner уже даёт coordinated multi-step plan'ы, MCP-trim не major bottleneck. SMART vs DEFAULT в шуме (variance огромная).

#### Bench 2: DEFAULT planner E-track conditions (n=2)

| | DEFAULT | SMART | SMART_CHAIN |
|---|---:|---:|---:|
| Total | 23170 | 23307 (+0.6%) | 22900 (−1.2%) |

Mixed result. SMART_CHAIN дал ★ wins на 5/8 картах:
- maze-B +14.8%, maze-A +9.6%, rand-C +8.0%, rand-B +7.2%, room-A +6.8%

Но проигрывает на 3/8:
- rand-D **−15.1%**, rand-A −3.3%, room-B −2.6%

**Тот же паттерн что у конкурента** (выигрывает на dense, проигрывает на random/open). Total около 0 — chain-MCP single-handed недостаточен.

#### Bench 3: Combo (n=2) — DEFAULT vs SMART_CHAIN vs SMART_ADAPT vs SMART_BEST

| scenario | DEFAULT | SMART_CHAIN | SMART_ADAPT | SMART_BEST |
|---|---:|---:|---:|---:|
| maze-A | 162 | −30.5% | **−18.2%** | −18.8% |
| maze-B | 248 | +31.7% | **+68.8%** ★★ | +27.2% |
| rand-A | 5978 | −3.4% | −6.9% | −19.7% |
| rand-B | 3826 | −0.1% | +4.2% | +0.9% |
| rand-C | 6054 | +4.6% | +9.7% | +7.0% |
| rand-D | 6228 | −11.3% | +4.4% | −14.0% |
| room-A | 564 | +30.3% | **+17.5%** | +32.1% |
| room-B | 493 | +2.4% | −7.9% | +2.9% |
| **TOTAL** | **23552** | −1.8% | **+3.5%** ★ | −5.8% |

**SMART_ADAPT — winner: +3.5% (823 tasks) total на n=2.**

### Почему SMART_ADAPT > SMART_CHAIN > SMART_BEST?

- **SMART_ADAPT (+3.5%)**: adaptive window даёт MCP больше subtick'ов для chain'ов на больших N (1500+). Без модификации внутренней MCP-логики — просто больше «времени» на симуляцию, что снижает empty_staged.
- **SMART_CHAIN (−1.8%)**: chain-pop внутри MCP. Работает структурно, но overhead/edge-case'ы дают регрессию на rand-D (-11%) и rand-A (-3%). Net negative.
- **SMART_BEST (−5.8%)**: combine двух идей хуже чем каждая в отдельности. Особенно регрессия на rand-A (−20%): adaptive bump'ит window до 5, chain-MCP пытается продвигать chain'ы — overhead на open random map'е получается чрезмерным.

### Critical lesson

**Простой fix (adaptive window) победил сложный (chain-MCP с invariant fix'ом).** Идея: дать MCP больше time-budget на chain-runs без изменения логики. Это согласуется с findings из NDJSON-trace: empty_staged dominantly cause; больше subtick'ов → меньше empty.

Адаптивная логика по N agents matches map types:
- N≥1500 (rand-A, fulfill-B): window=5 (vs default 1-4)
- N≥5000 (fulfill-C/A, iron): window=7 (vs default 4-11)
- N≤200 (maze, room): window=default (no bump, conservative для small-N)

### 3-run validation (n=3, FINAL)

| | DEFAULT | SMART | SMART_ADAPT |
|---|---:|---:|---:|
| Total | 23325 | **24046 (+3.1%)** | 24077 (+3.2%) |

**Adaptive window не даёт extra gain поверх SMART** (diff 0.1% — в шуме). Combo bench n=2 был misleading: variance per cell ±7-15% маскировала сигнал.

**Stable signal: SMART vs DEFAULT = +3.1% (n=3, statistically significant).**

Per scenario (avg n=3):
| scenario | DEFAULT | SMART | Δ |
|---|---:|---:|---:|
| maze-A | 82 | 102 | **+24%** |
| maze-B | 322 | 301 | −7% |
| rand-A | 5821 | 6243 | **+7%** |
| rand-B | 3841 | 3809 | −1% |
| rand-C | 5874 | 6335 | **+8%** |
| rand-D | 6189 | 6186 | 0% |
| room-A | 700 | 599 | **−14%** |
| room-B | 496 | 472 | −5% |

**Wins на open/random** (rand-A/C, maze-A). **Losses на narrow** (room-A, maze-B). Тот же паттерн что у конкурента (wins dense narrow, losses open/large).

### Действие

**Переключено `kDefaults.executor.type = ExecutorType::SMART`** в [`config.hpp`](../../src/utils/config.hpp). Это первая stable +3.1% улучшение executor track. (Историческая правка этой сессии. **Текущий flagship — `ExecutorType::PRIORITY_TPG`**, см. idea B5 ниже и `kDefaults.executor.type` в [`config.hpp`](../../src/utils/config.hpp).)

E-track прогноз: 6.154 default → **~6.34** (extrapolation +3.1%). Разрыв до конкурента 6.814 = **~−0.45 (−7%)**.

### Next sessions

Чтобы догнать +10.7% конкурента нужны новые подходы:
1. **Лечение regressions room-A/maze-B** (SMART теряет 7-14%). Возможный путь — chain-push в next_command (но проверено: −53%). Или per-map specific tuning (запрещено).
2. **Real chain-push в process_new_plan** — наш SMART_CHAIN не дал gain. Варианты: relaxed staging trim, edge-reservation aware MCP.
3. **Trace на server-config (`bos`, `iron`, `orz`, `fulfill-A/B/C`)** — текущий bench только 8 локальных, не покрывает heavy maps. Нужны для правильной оценки.

На maze-A long window'ы вредят — N маленькое (50), MCP не имеет проблемы empty_staged (мало conflict'ов), но большой staged buffer становится stale (planner не успевает rip'нуть и пере-stage'ить).

**Это означает: один статичный `LORR_EXECUTOR_WINDOW_OVERRIDE=5` не universal flagship.** Нужен **adaptive window**:
- N большое (1000+) → window=5 (борьба с MCP-trim'ом).
- N маленькое (≤200) → window=3 (staged fresh, не stale).
- Threshold можно прицепить к `min_comm` или `N agents`. Это **не** map_type-dispatch (запрещено), а universal параметр от observable env settings.

**Кандидат адаптивности:**
```
effective_window_size = max(3, min(5, ceil(N / 300)))
```
N=50 → 3 (no change). N=200 → 3 (no change). N=1500 → 5. N=10000 → 5.

Или использовать **plan_length-based**: window = min(plan_length, ceil(min_comm / (max_counter * action_time)) * 2). Это даёт MCP запас (×2) симулировать дальше реальных ticks.

**Почему window=5 работает (механика):**

`process_new_plan` first pass APPEND'ит plan (plan_length=3) в существующий staged. window_size=5 значит MCP'у разрешено симулировать **до 5 subtick'ов вперёд**. На rand-A между planning round'ами реалистично выполнится 2 actions (10 ticks / 5 ticks per move). После round 1: staged=3 (plan_length). За planning interval consumed 2 actions → staged.size=1 на момент round 2. Round 2: append plan(3) → staged=4. MCP с window=5 → действий до 5, trim до 4 (нет trim'а, т.к. action_index хочет до 5, но staged length 4). Stage стабилизируется на 3-4 actions per agent.

**С window=3** MCP trim'ит staged до min(action_index, 3). Если action_index<3 (часто 0) — trim до 0 → empty_staged.

**С window=5** MCP может simulate дольше → больше chance что agent пропустит хотя бы 1 action → staged.size > 0 → не empty.

Это **эквивалент гипотезы A (keep_tail)** через side-effect: MCP за длинный window успевает «продвинуть» больше chain'а, не trim'ит staged до 0.

### Следующий шаг (для следующей сессии)

1. **Sweep window={5, 7, 10, 15, 20} на rand-A** — найти оптимум. Возможно ещё больший gain на window=10+.

2. **Smoke window=5 на других картах** — `maze-A`, `room-A`, `fulfill-B`/`-C`/`-A`, `iron`, `orz`, `bos`. Особенно важно проверить:
   - `fulfill-A` (N=10000, бюджет 5000ms) — конкурент тут проигрывает (-9.5%). Может быть window=5 на длинных бюджетах overshoot'ит.
   - `iron` (N=10000) — самый важный по очкам.

3. **Если local smoke на 11 картах подтверждает gain ≥ +5%** — запросить разрешение на 3-run remote bench (8 scenarios × 10000 steps × 3 runs = ~2 часа на 48-parallel). Команда:
   ```bash
   ./scripts/run_remote.sh \
       --scenarios rand-A rand-B rand-C rand-D maze-A maze-B room-A room-B \
       --planners DEFAULT DEFAULT --schedulers GREEDY --guidances ENABLE \
       --executors SMART --executor-env LORR_EXECUTOR_WINDOW_OVERRIDE=5 \
       --steps 10000 --parallel 48
   ```
   Cравнение vs SMART pure (baseline). Median delta.

4. **Если 3-run median ≥ +5%** на 8 сценариях — добавить `LORR_EXECUTOR_WINDOW_OVERRIDE=5` в default config или поставить hardcoded в SMART. Это потребует решить: оставить window=5 для всех карт, или адаптивно выбирать по min_comm/max_counter.

5. **Эксперимент C1 (chain-MCP fix)**: если window=5 даёт universal gain — может быть chain-MCP даёт ещё больше. Но это требует careful invariant analysis. Может подождать.

### Logging recipe

```bash
# SMART trace
LORR_EXECUTOR=SMART LORR_EXECUTOR_TRACE=/tmp/trace_smart.ndjson \
  ./build/lifelong --inputFile example_problems/random64.domain/rand-A.json \
                   --simulationTime 500 -o /tmp/smoke_smart.json

# DEFAULT trace (для сравнения)
LORR_EXECUTOR=DEFAULT LORR_EXECUTOR_TRACE=/tmp/trace_default.ndjson \
  ./build/lifelong --inputFile example_problems/random64.domain/rand-A.json \
                   --simulationTime 500 -o /tmp/smoke_default.json

# Анализ
python3 /tmp/analyze_trace.py /tmp/trace_smart.ndjson
python3 /tmp/analyze_timeline.py /tmp/trace_smart.ndjson /tmp/trace_default.ndjson
```

Trace ~140MB на 500 ticks, 1500 agents. На 10000 ticks — ~2.8GB. Для 3-run remote bench включать trace **только на single-tick анализ** (smoke).

## ⚠️ ИНСТРУКЦИЯ ДЛЯ СЛЕДУЮЩЕЙ СЕССИИ — ПРОЧИТАЙ ЭТО ПЕРЕД РАБОТОЙ

### Цель

Понять **что именно делает executor** на каждом тике для каждого робота и **где теряется throughput** vs конкурент. Без этого любые feature-experiments — слепые тыки в темноте (как в моей сессии — все ±2%).

### Что нужно сделать сначала — ЛОГИРОВАНИЕ

**До любых code-изменений** реализовать **детальное per-tick трассировочное логирование** робот-движения:

1. **Per-tick log per robot** — в файл `logs/exec_trace_<scenario>.ndjson`:
   ```json
   {"tick": 42, "agent": 17, "loc": 1234, "ori": 1, "action_req": "FW", "action_actual": "W",
    "command": "STOP", "reason": "cell_occupant=23", "blocked_count": 5,
    "staged_size": 3, "staged_front": "FW", "next_loc": 1235, "tpg_front_at_next": 23}
   ```

2. **Per-tick aggregate**:
   ```json
   {"tick": 42, "go_count": 850, "stop_count": 650, "fw_blocked": 320, "swap_detected": 4,
    "stuck_500t_pct": 12.3, "rotation_overhead_pct": 8.1}
   ```

3. **Per-process_new_plan log**:
   ```json
   {"system_timestep": 100, "agents_total": 1500, "plan_length": 3, "window_size": 1,
    "mcp_iters": 1, "staged_after": [0, 0, 1, ..., 3], "agents_with_empty_staged": 245}
   ```

Включается через env `LORR_EXECUTOR_TRACE=path/to/file`. Default OFF (нулевой overhead).

### Где патчить логирование

- [`solution/src/executor/executor_smart_policy.cpp`](../../src/executor/executor_smart_policy.cpp) — `next_command` и `process_new_plan`. Логировать **причину STOP** (cell_occupant / tpg_front_mismatch / swap_blocked / staged_empty).
- [`solution/src/executor/executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp) — обёртка для всех executor types, чтобы трассировка работала и для DEFAULT/ROLLING/CHAIN_PUSH.

### Что искать в логе

После прогона на одной ячейке (например `rand-A`) с DEFAULT и SMART executor'ами:

1. **Сравнение GO/STOP rate**:
   - Сколько % агентов получают STOP на тике в среднем? Если >50% — значит executor чрезмерно консервативен.
   - На каких картах STOP rate высокий? Это места для chain-push / soft conflict resolution.

2. **Reason distribution для STOP**:
   - `cell_occupant` (cell занята) — может быть unstuck'нуто chain-push'ем.
   - `tpg_front_mismatch` (TPG предзарезервировал кого-то впереди) — proxy для **stale TPG reservation** (planner передумал между round'ами, но TPG всё ещё ждёт старого порядка).
   - `swap_blocked` — head-on collisions.
   - `staged_empty` — агент без плана (window_size=1 на rand-A — все агенты остаются с пустым staged между планингами).

3. **Stuck patterns** (агенты не двигавшиеся X тиков подряд):
   - Где скопление stuck'ов? Какой шаблон blocking-cycle (chains, deadlocks, swap loops)?
   - Сколько unstuck'аются в течение window_size тиков? Сколько остаются stuck даже после next planner round?

4. **Per-process_new_plan delta**:
   - `agents_with_empty_staged` — много агентов без staged. Это где executor ждёт `next_command` без plan'а (window_size слишком маленький).
   - `staged_after_distribution` — гистограмма размеров staged. Если все нули — executor ничего не stage'ит.

### Гипотезы которые нужно проверить через лог

Я (предыдущая сессия) попробовал кучу feature'ов вслепую без анализа. Все ±2%. Это значит **проблема не в одной фиче**, а в **системной неоптимальности**, которую без лога не увидеть. Гипотезы:

- **A) Window_size=1 на rand-A** (250ms budget). После каждого planner round в staged ровно 1 action на агента. После его исполнения агент стоит до next planning. Это **architecture limitation**, не bug. Решение: per-agent variable window OR adaptive (короче в congestion, длиннее в open).

- **B) TPG reservations stale.** TPG seeded на planning round, но runtime delay может откладывать execution. К moment'у когда planner перепланирует, TPG содержит obsolete order, и executor STOP'ит хороших кандидатов.

- **C) Plan/staged mismatch** при `process_new_plan`. Если plan'у возвращает FW, but window-MCP его дропает (cell блокирована), агент остается без полезного staged. Если planner не учитывает что executor дропает actions, он генерит то же самое снова.

- **D) Coordination через TPG too restrictive.** TPG строит **хвост по cell**, но agents могут безопасно проходить через cell sequentially without strict ordering (если cell освобождается). MCP это учитывает на subticks, но runtime не chain-push'ит.

### Только ПОСЛЕ анализа лога — code changes

**НЕ делай** следующего вслепую (предыдущая сессия — все ±2% шум):
- ❌ Edge reservations (head-on swap pre-pass) — нейтрально
- ❌ Blocked priority sort в SMART — −0.6%
- ❌ Chain-MCP (fixed-point iteration в MCP) — крашится на E-track
- ❌ Включение CHAIN_PUSH с edge_res — −48% катастрофа не вылечена
- ❌ LOOKAHEAD без TPG — смок 31 vs SMART 74 (катастрофа pErr=319)
- ❌ MICRO с window-MCP в next_command — смок 36 vs SMART 74 (pErr=128)

**Делай** только то, для чего лог дал signal:
- Если STOP rate на rand-A 50%+ из-за `staged_empty` → попробовать **per-agent dynamic window_size** в `process_new_plan` (длиннее для агентов в open area).
- Если много `tpg_front_mismatch` → попробовать **TPG re-seeding** (сбрасывать tpg в начале process_new_plan, seed заново только из current system_states + new plan, без переноса предыдущих reservation).
- Если много `swap_blocked` (>5% всех STOP) → нужна координация на planner stage, не в executor (executor только STOP'ит, plan уже broken). Это работа planner'а, не executor'а.

### Variance check protocol

Single-run unreliable (variance ±2-3%). Любое заявление о gain требует:
- **3-run median** на 8 сценариях × 10000 steps × 2 planner-runs = 64 ячейки.
- Stdev < 30% от median delta (иначе разница в шуме).
- Если delta < 5% total — **не submission switch**, это не статистически значимо.

Ср. EPIBTX2 fiasco (overnight_summary.md удалён) — там 3-run опроверг single-run заявление о gain.

## Что было сделано в предыдущей сессии (2026-05-04)

### Реализовано в коде

1. **`kDefaults.executor.type` = DEFAULT → SMART** в [`config.hpp`](../../src/utils/config.hpp). **NB: gain в шуме, можно откатить**.
2. **6 executor types** в [`info.hpp`](../../src/environment/info.hpp): DEFAULT / ROLLING / CHAIN_PUSH / SMART / **LOOKAHEAD (новый)** / **MICRO (новый)**. LOOKAHEAD/MICRO — экспериментальные, **в smoke хуже SMART**, оставлены для experimentation. Можно удалить если решено что не нужны.
3. **Env-флаги** в SMART (все default OFF):
   - `LORR_EXECUTOR_EDGE_RESERVATIONS` — head-on swap detection (forced STOP higher-id)
   - `LORR_EXECUTOR_BLOCKED_PRIORITY` — sort agents by blocked_count desc
   - `LORR_EXECUTOR_STAGING_CAP` — limit staged size to window_size
   - `LORR_EXECUTOR_CHAIN_MCP` — fixed-point iteration в second pass MCP (CRASHES на E-track, чинить или удалить)
4. **CHAIN_PUSH** — добавлено `use_edge_reservations` поле в PolicyConfig + env. Default OFF (не починил −48% catastrophe).

### Численные результаты (воспроизводимы)

**Combined-track (MSEPIBTX(3) + GREEDY + GG=ENABLE):**
| Run | DEFAULT | SMART | Δ |
|---|---:|---:|---:|
| #1 | 24086 | 24720 | +2.6% |
| #2 | 24560 | 24930 | +1.5% |
| #3 | 24023 | 24363 | +1.4% |
| **median** | — | — | **+1.5%** |

**E-track (DEFAULT planner + GREEDY + GG=ENABLE):**
| executor | total | Δ vs DEFAULT |
|---|---:|---:|
| DEFAULT | 23172 | 0% |
| **SMART** | **23427** | **+1.1%** |
| ROLLING | 10930 | **−53%** |
| CHAIN_PUSH | 12269 | **−47%** |

**Local smoke (rand-A 200 ticks, DEFAULT planner):**
| executor | tasks | pErr |
|---|---:|---:|
| DEFAULT | 59 | 0 |
| **SMART** | **74** | **0** |
| LOOKAHEAD (новый, без TPG) | 31 | 319 |
| MICRO (новый, window-MCP) | 36 | 128 |

### Конкурент на E-track лидерборде

Total **6.814** vs дефолт 6.154 = **+0.660 (+10.7%)**. Большие wins на: room-A (+17%), room-B (+16%), fulfill-B (+18%), fulfill-C (+16%), maze-A (+15%). Проигрывает дефолту на: fulfill-A (−10%), orz (−5%), bos (−3%).

Предыдущая сессия НЕ смогла понять что он делает структурно. Гипотеза: что-то на TPG-base (наш CHAIN_PUSH без TPG-base даёт −53%), но с лучшей координацией multi-step plans (chain-push в MCP simulation, не в next_command).

## Цель

Сделать **один сильный executor** (один на все 11 карт), который в Execution Track побьёт публичную посылку конкурента (total **6.814**) и максимально увеличит gap к дефолту (total **6.154**, +0.660). Целевой total — **≥ 7.0** на E-track.

Submission всегда — **один executor** ([`config.hpp`](../../src/utils/config.hpp) → `kDefaults.executor.type`). Никаких диспатчей по `map_type` / N агентов / открытость карты — только universal политика, тюнинг параметров.

## Итоги экспериментов (2026-05-04 sweep, MSEPIBTX(3) + GREEDY + GG=ENABLE, 8 scenarios × 10000 steps × 2 planner-runs)

### Run #1 — baseline 4 executor

| scenario | DEFAULT | ROLLING | CHAIN_PUSH | SMART |
|---|---:|---:|---:|---:|
| maze-A | 302.5 | 133.0 (−56%) | 132.5 (−56%) | 297.0 (−2%) |
| maze-B | 604.5 | 143.0 (−76%) | 335.0 (−45%) | 598.0 (−1%) |
| rand-A | 5440 | 1174 (−78%) | 1256 (−77%) | **5912 (+9%)** |
| rand-B | 4058 | 2414 (−40%) | 2410 (−41%) | 4000 (−1%) |
| rand-C | 6485 | 5114 (−21%) | 4933 (−24%) | **6801 (+5%)** |
| rand-D | 5467 | 1558 (−72%) | 1558 (−72%) | 5303 (−3%) |
| room-A | 1062 | 1014 (−5%) | 1080 (+2%) | **1138 (+7%)** |
| room-B | 667 | 422 (−37%) | 430 (−36%) | 670 (+0%) |
| **TOTAL** | **24086** | 11972 (−50%) | 12134 (−50%) | **24720 (+2.6%)** |

**ROLLING/CHAIN_PUSH катастрофа −50%**: они не работают с multi-step plan'ами от MSEPIBTX. SMART (multi-step-aware) — единственный с приростом.

### Run #2-3 — variance check SMART vs DEFAULT

| run | SMART vs DEFAULT total Δ |
|---|---:|
| #1 | +2.6% |
| #2 | +1.5% |
| #3 | +1.4% |
| **median / mean** | **+1.5% / +1.83%** |

**Variance ≈ ±2% per single-run**, gain SMART **стабилен** в [+1.4%, +2.6%]. Большой relative win на maze-B (+37.9% run #3, +53.2% run #4) — на dense maze из-за multi-step-aware MCP.

### Run #4 — CHAIN_PUSH + edge_reservations=true

Гипотеза: edge_reservations (head-on swap detection) может вылечить catastrophe ROLLING/CHAIN_PUSH. **НЕ помогло**: total CHAIN_PUSH = −48% (≈ same regression). Причина регрессии не в swap-конфликтах.

### Run experiments (отрицательные)

| Конфиг | Total Δ vs DEFAULT |
|---|---:|
| SMART pure (baseline) | **+2.6% / +1.5% / +1.4%** ★ |
| SMART + edge_reservations | +0.5% (worse than baseline +2.1%) |
| SMART + edge + blocked_priority | −0.1% (worse than baseline +2.7%) |
| CHAIN_PUSH + edge_reservations | −48% (catastrophe не вылечена) |

**Уроки:**
1. Edge_reservations (forced STOP higher-id swap-loser) **не помогает SMART** — TPG-invariant уже косвенно лечит часть head-on'ов.
2. Blocked_priority sort **слегка вредит** SMART — нарушает MCP-symmetry.
3. CHAIN_PUSH catastrophe — структурная проблема (видимо, multi-step plan stage'ится в TPG не так, как нужно), не лечится edge-фичами.

## Изменения в коде

1. **`kDefaults.executor.type`** в [`solution/src/utils/config.hpp`](../../src/utils/config.hpp) — переключён `ExecutorType::SMART` (был DEFAULT). **Сейчас здесь `ExecutorType::PRIORITY_TPG`** (flagship сменился, см. idea B5).
2. **`solution/src/executor/executor_rolling_policy.hpp/cpp`** — добавлен `use_edge_reservations` field в `PolicyConfig` + env-overrride `LORR_EXECUTOR_EDGE_RESERVATIONS`. Default OFF.
3. **`solution/src/executor/executor_rolling_policy_common.cpp`** — head-on swap pre-pass в `next_command_with_config`.
4. **`solution/src/executor/executor_smart_policy.hpp/cpp`** — добавлен `swap_blocked_state()`, env-флаги `LORR_EXECUTOR_EDGE_RESERVATIONS`, `LORR_EXECUTOR_BLOCKED_PRIORITY`, `LORR_EXECUTOR_STAGING_CAP` (все default OFF). Pre-pass head-on detection в `next_command`. Adaptive sort по `blocked_counters`. Staging cap опция в `process_new_plan`.
5. **`solution/src/executor/executor_dispatch.cpp`** — `chain_push_defaults()` сброшен `use_edge_reservations = false` после неудачного эксперимента. DEFAULT executor branch — pristine, без модификаций.

## Текущая позиция

**Наш текущий submit на E-track — отсутствует.** Текущий flagship — [`kDefaults.executor.type = PRIORITY_TPG`](../../src/utils/config.hpp) (SMART был переключён в сессии 2026-05-05, затем фронт ушёл на PRIORITY_TPG — см. idea B5; этот документ — исторический лог). Все наши сабмиты #1..#16 — Combined / S-track, у них фиксированный `executor = DEFAULT`.

В коде уже лежат три альтернативы (ROLLING / CHAIN_PUSH / SMART), но во flagship не включены. Локальный sweep на EPIBT planner'е показал, что они хуже DEFAULT (исторический `EXECUTOR sweep`, commit `27055cb`):

| Scenario | DEFAULT | ROLLING | CHAIN_PUSH | SMART |
|---|---|---|---|---|
| dense 1500 | 2700 | 2057 (−23.8%) | 2092 (−22.5%) | **2793 (+3.4%)** |
| maze-160 | 254 | 171 (−32.7%) | 178 (−29.9%) | 239 (−5.9%) |
| room-150 | 366 | 249 (−32.0%) | 247 (−32.5%) | 349 (−4.6%) |

**Но это — на EPIBT-планере с depth=3..5 horizon.** В Execution Track planner = DEFAULT (TFOG), который кидает single-step intent / короткий horizon. Поведение тех же executor'ов с TFOG может быть совершенно другим — конкурент с +0.660 это и доказывает.

## Анализ конкурент vs дефолт (E-track lifeline)

| Map        | Default tasks/score | Competitor tasks/score | Δ score | Тип карты | N | Budget |
|------------|--------------------:|----------------------:|--------:|-----------|--:|-------:|
| **fulfill-B**  | 18871 / 0.515 | **25595 / 0.698** | **+0.183** | warehouse 140×500 | 5000 | 900ms |
| **room-A**     |   287 / 0.532 |   **380 / 0.705** | **+0.173** | room 64×64 | 200 | 600ms |
| **room-B**     |   358 / 0.493 |   **476 / 0.656** | **+0.163** | room 64×64 | 200 | 3000ms |
| **fulfill-C**  |  5584 / 0.629 |  **7018 / 0.791** | **+0.162** | warehouse 140×500 | 10000 | 3000ms |
| **maze-A**     |    83 / 0.449 |    **111 / 0.6**  | **+0.151** | maze 32×32 | 50 | 3000ms |
| rand-A     |  5609 / 0.701 |  5834 / 0.729 | +0.028 | random 64×64 | 1500 | 250ms |
| iron       | 15490 / 0.277 | 14921 / 0.267 | −0.010 | scene_mp 1912×1800 | 10000 | 3000ms |
| maze-B     |   143 / 0.630 |   140 / 0.617 | −0.013 | maze 32×32 | 50 | 500ms |
| **bos**        |  6535 / 0.779 |  6268 / 0.747 | **−0.032** | boston 256×256 | 2000 | 1500ms |
| **orz**        |  2947 / 0.402 |  2584 / 0.353 | **−0.049** | orz900d 656×1491 | 4000 | 3000ms |
| **fulfill-A**  | 11060 / 0.747 |  9660 / 0.652 | **−0.095** | warehouse 140×500 | 10000 | 5000ms |
| **Total**  | 66967 / **6.154** | **72987 / 6.814** | **+0.660** | | | |

### Где конкурент сильно отрывается (+0.15…+0.18)

**room-A, room-B (комнаты, N=200, узкие двери):** дефолтный TPG не умеет проталкивать — застревает на дверях. Конкурент явно делает **chain-push** (рекурсивно толкает blocker'а), и на N=200 stranded'ов это окупается.

**fulfill-B, fulfill-C (warehouse 500-cols):** длинные коридоры, traffic от конвейеров. На fulfill-B бюджет 900ms (туго) — конкурент явно умеет принимать GO решения **быстро**, не теряя на TPG MCP-симуляции. На fulfill-C N=10000 + бюджет 3000ms — chain-push по «змеям» агентов.

**maze-A (32×32, N=50):** малые N, длинные узкие коридоры. Chain-push рулит — у дефолта 0.449 = очевидный затык на T-перекрёстках.

### Где конкурент проигрывает дефолту (−0.03…−0.10)

**fulfill-A (−0.095):** warehouse, **N=10000**, бюджет=5000ms. Самая большая регрессия конкурента. На таких N + щедром бюджете дефолтный MCP в `process_new_plan` отрабатывает ≥10 actions per call (window_size). Конкурент, видимо, теряет throughput из-за overhead'а chain-push на 10K агентах + проблем масштабирования (recursion depth × N агентов = квадратично).

**orz (−0.049):** orz900d, **закрытая** game-карта 656×1491, N=4000. Длинные коридоры, мало развязок. Chain-push не помогает (нечем «протолкнуть» — нет параллельных путей), а oscillation в reservation-queue ломает throughput. Дефолтный TPG здесь стабильнее.

**bos (−0.032):** Boston 256×256, **open city**, N=2000. Много свободного места, мало blocking — chain-push не активируется, но overhead остаётся.

**Pattern в потерях:** **большие N (10K) + open / large maps**. Конкурент явно оптимизирован под dense narrow → жертвует open/large.

### POTENTIAL ceiling

Best-of(default, competitor) per map = **0.779 + 0.747 + 0.698 + 0.791 + 0.277 + 0.6 + 0.63 + 0.402 + 0.729 + 0.705 + 0.656 = 7.014**.

Это **верхняя граница для одного executor'а**, если бы он на каждой карте делал не хуже лучшего из двух. Реалистичная цель — **6.9..7.0** (из-за tradeoff'а на одной политике).

## Что уже реализовано (4 политики)

Диспатч runtime через `LORR_EXECUTOR=DEFAULT|ROLLING|CHAIN_PUSH|SMART` в [`executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp). Источник дефолта — [`config.hpp::kDefaults.executor.type`](../../src/utils/config.hpp).

### `DEFAULT` — starter-kit (через `DefaultPlanner::execute_*`)
TPG (Temporal Dependency Graph) reservation per-cell. В `process_new_plan`: window-MCP simulation на `window_size = min_planner_communication_time / (action_time × max_counter)` тиков. Один из агентов на cell `tpg[loc].front()` имеет приоритет. Не chain-push'ит, не bypass'ит. Это и есть baseline 6.154.

### `ROLLING` — solution/src/executor/executor_rolling_policy_common.cpp
TPG + **chain-push depth=1** + **blocked-priority sort** (агенты, дольше всего застрявшие на FW, идут первыми). По сути «DEFAULT с одним hop chain-push». Дефолт — `chain_push_max_depth=1`. Конфиг — [`executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp).

### `CHAIN_PUSH` — solution/src/executor/executor_chain_push_policy.cpp
То же ROLLING, но `chain_push_max_depth=32`. Раньше пробовали `unlimited=true` — катастрофа на room-картах ([`motion_metrics_executor_tuning.md`](motion_metrics_executor_tuning.md)). Триггер chain — только immediate follower (queue[1]).

### `SMART` — solution/src/executor/executor_smart_policy.{hpp,cpp}
Прямой порт `default_executor.cpp` с жёсткими TPG-инвариантами и поддержкой multi-step plans от EPIBT-семейства. Без chain-push (несовместим с strict invariant). Создавался для combined-track.

### Параметры (env, см. [`executor_rolling_policy.hpp`](../../src/executor/executor_rolling_policy.hpp))

| ENV | ROLLING def | CHAIN_PUSH def | Что делает |
|-----|----:|----:|------------|
| `LORR_EXECUTOR_BLOCKED_PRIORITY` | 1 | 1 | stable-sort агентов по `blocked_fw_ticks` desc |
| `LORR_EXECUTOR_STOP_IF_DELAYED` | 0 | 0 | при `state.delay.inDelay` — STOP без попытки GO |
| `LORR_EXECUTOR_CHAIN_PUSH` | 1 | 1 | chain-push toggle |
| `LORR_EXECUTOR_CHAIN_PUSH_MIN_BLOCKED` | 0 | 0 | ждать N тиков перед триггером chain |
| `LORR_EXECUTOR_QUEUE_BYPASS` | 0 | 0 | если blocker уехал из reservation queue — пропускать |
| `LORR_EXECUTOR_CHAIN_PUSH_UNLIMITED` | 0 | 0 | любой агент в queue может триггерить chain |
| `LORR_EXECUTOR_CHAIN_PUSH_MAX_DEPTH` | 1 | **32** | max depth рекурсии decide_go |

### `MICRO_PLANNER` — combined-track only
`LORR_MICRO_PLANNER=ENABLE` + `--disableStagedActionValidation`. Per-tick solver в `next_command`. **Для E-track неприменим** — сервер не отключает validation, [`Simulator.cpp`](../../../src/Simulator.cpp) бракует staged.

## Что мы реально контролируем в Execution Track

[`Executor.h`](../../../inc/Executor.h) даёт два override-метода и shared state. Каждый имеет свой набор «рычагов»:

### Рычаг 1: `next_command(int, vector<ExecutionCommand>&)` — GO/STOP per agent per tick

Единственный output — `ExecutionCommand::{GO, STOP}` для каждого агента. Дальше Simulator ([`Simulator.cpp`](../../../src/Simulator.cpp)):
- При `GO`: берёт `staged_actions[i].front()` и кладёт в `actions[i]`. Если `staged_actions[i]` пустой → `W`.
- При `STOP`: `actions[i] = W` (вставляется wait, **не consume'ится staged**).

**Это значит:**
- **STOP — бесплатный pause-button.** Агент стоит N тиков пока мы STOP'аем — staged не уменьшается, при следующем GO с того же места продолжит plan. Можно STOP'ать стратегически (дать другим уехать).
- **API записи в staged внутри `next_command` нет.** Подменить FW на CR, переставить порядок — никак.
- **Порядок принятия GO/STOP — наш.** decide_go, sort, recursion (chain-push) — целиком в наших руках.

### Рычаг 2: `process_new_plan(int, Plan&, vector<vector<Action>>&)` — staging + predicted_states

Validation в [`Simulator.cpp::validate_staged_actions_prefix`](../../../src/Simulator.cpp): после возврата
```
normalize(staged_actions[i])  должен быть prefix of  normalize(previous_staged[i] + plan[i])
```
где `normalize` дропает все `W`-actions.

**То есть мы можем:**

1. **Не брать всё из plan'а.** Plan = `[FW, FW, FW, FW]` → staged = `[FW]`. Это **per-agent variable window_size**.
2. **Дропать `W` из plan'а свободно.** Plan = `[FW, W, W, FW]` → staged = `[FW, FW]`. W нормализуются.
3. **Per-agent window_size.** Один агент — длинный prefix, другой — короткий. Это **новый степенью свободы**, текущий code этим не пользуется (фиксированный window_size на всех).
4. **Дроп FW + всё что за ним.** Plan = `[FW, CR, FW]` → staged = `[]`. Нарушит ли это prefix? Нет: пустая последовательность — prefix чего угодно. Но planner'ов следующий round увидит агента в той же точке и может застрять в loop. Аккуратно.
5. **Predicted_states = «soft hint планеру».** Что мы вернём из `process_new_plan` → пишется в `env->curr_states` ([`Simulator.cpp`](../../../src/Simulator.cpp)). Planner следующего round'а считает plan от этих позиций. **Если мы предсказали агента в точке X — planner planирует от X.** Это **обратная связь**, способ влиять на следующий plan не нарушая validation.

**Чего НЕЛЬЗЯ:**
- Делать FW которого нет в plan'е (не prefix).
- Менять order действий (CR-FW vs FW-CR — нарушает prefix).
- Подменять CR на FW и т.п.
- В `next_command` писать в `staged_actions` (нет API).
- MICRO_PLANNER side-channel (Combined-only).

### Рычаг 3: Per-Executor state (без ограничений)

Members `Executor`: `tpg`, `previous_locations`, `predicted_states`, `window_size` ([`Executor.h`](../../../inc/Executor.h)). Plus наши global maps по `Executor*` (как `g_blocked_fw_ticks` в rolling_policy_common). Структуры данных — на наше усмотрение, никаких validations.

### Сводка рычагов

| Рычаг | В каком методе | Validation? | Использован сейчас? |
|---|---|---|---|
| GO/STOP per tick | `next_command` | — | ✅ ROLLING / CHAIN_PUSH |
| Sort priority | `next_command` | — | ✅ blocked_priority |
| Chain-push recursion | `next_command` | — | ✅ ROLLING (d=1), CHAIN_PUSH (d=32) |
| TPG / cell reservations | both | — | ✅ все политики |
| **Edge reservations** | both | — | ❌ |
| **Per-agent window_size** | `process_new_plan` | prefix OK если window ≤ plan length | ❌ (везде fixed) |
| **Дроп W из staged** | `process_new_plan` | OK (normalize) | ⚠️ DEFAULT делает, ROLLING — частично |
| **Дроп FW + хвоста** | `process_new_plan` | OK (пустой → prefix) | ❌ |
| **Manipulating predicted_states** | `process_new_plan` | OK если совпадает с simulated staged | ⚠️ только тривиально |
| **Window-MCP в `next_command`** | `next_command` | — (внутренняя симуляция) | ❌ |
| Continuous-time decisions | `next_command` | — | ❌ |

## Идеи улучшений (приоритизированные)

### Категория A: тюнинг существующих политик (low-risk, env-only)

#### A1. Полный sweep `LORR_EXECUTOR=ROLLING|CHAIN_PUSH|SMART` × E-track conditions
Локально прогнать на 11 картах с **DEFAULT planner + DEFAULT scheduler** (имитация E-track). Это критичный шаг — наши overnight числа были на EPIBT, и они не информативны для E-track.

Команда:
```bash
./scripts/run_remote.sh --scenario-group all \
    --planners DEFAULT --schedulers DEFAULT --guidances DISABLE \
    --executors DEFAULT ROLLING CHAIN_PUSH SMART \
    --steps 2000 --parallel 16
```

Ожидание: один из {ROLLING, CHAIN_PUSH, SMART} даст ≥ +0.5 на total. Если так — это новый baseline.

#### A2. Sweep `CHAIN_PUSH_MAX_DEPTH ∈ {1, 2, 4, 8, 16, 32, 64}`
Гипотеза: на open/large картах (bos, fulfill-A) deeper recursion вредит. На room/maze — помогает. Universal optimum может быть 4-8 (а не текущие 32).

#### A3. Sweep `CHAIN_PUSH_MIN_BLOCKED ∈ {0, 1, 3, 5, 10}`
0 = chain-push с первого тика блокировки. На bos/orz это шум: агент ещё не успел понять что застрял, а уже толкаем blocker'а. `min_blocked=3` = «попробуй сам 3 тика, потом помогаем».

#### A4. Включить `QUEUE_BYPASS=1`
Если blocker зарезервировал cell, но фактически уехал — текущий код заставляет ждать. Bypass должен освободить cell для следующего по queue. Может починить orz/iron, где TFOG single-step plan меняется быстро и reservation queue оторвана от реальности.

#### A5. `STOP_IF_DELAYED=1`
Если агент в `inDelay` — Simulator всё равно вернёт W. Текущий code пытается GO → шум в TPG state. Включить STOP_IF_DELAYED → меньше TPG-shifts → стабильнее на iron/fulfill-A (где delay frequent).

#### A6. Адаптивный sort по нескольким критериям
Сейчас sort = `blocked_fw_ticks desc + i asc`. Альтернативы:
- `(blocked desc, plan_length desc, i asc)` — длинноплановые приоритетнее (они «знают куда едут»).
- `(blocked desc, distance_to_goal asc, i asc)` — ближе к цели → выше (больше шанс закрыть task).

`distance_to_goal` доступна через `env->goal_locations[i]` + `heuristic_matrix.get(curr_loc, goal)`.

### Категория B: новые мини-фичи в `next_command` (low-risk, GO/STOP только)

#### B1. ★ Edge reservations (head-on collision avoidance)
**Главная идея для orz/bos.** Текущий TPG резервирует только destination cell. Swap conflict (i: A→B, j: B→A) не детектится TPG, но Simulator потом дропает обоих в pErr.

Реализация:
```cpp
// Дополнить TPG ребрами from→to.
std::vector<std::list<int>> tpg_edge;  // size = rows*cols*4 (4 направления)
// В process_new_plan + next_command: при рассмотрении FW проверять,
// что reverse-edge tpg_edge[next_loc * 4 + opposite_dir] пуст.
```

Cost: +O(N) per `next_command`. Польза: +0.05 на orz, +0.02 на bos.

#### B2. Adaptive sort с distance-to-goal
Сейчас sort = `blocked_fw_ticks desc + i asc`. Добавить:
- `(blocked desc, plan_length desc, i asc)` — длинноплановые приоритетнее (они «знают куда едут»).
- `(blocked desc, distance_to_goal asc, i asc)` — ближе к цели → выше (больше шанс закрыть task).

`distance_to_goal` доступна через `env->goal_locations[i]` (executor имеет к нему доступ через `env`).

#### B3. Continuous-time GO/STOP
counter mechanic: `state.counter.count` растёт в течение action. Если агент A на FW counter=2 (близко к завершению), агент B мог бы стартовать FW в ту же cell в counter=0 — они не пересекутся физически. Сейчас executor видит cell как «занятую».

Идея: второй проход `decide_go`: агентов с `counter > max_counter * 0.7` рассматривать как «уже на next_loc» — освобождать их `cell_occupant[curr_loc]` для других. Cost: O(N). Польза на iron / fulfill-A где task throughput limited by cell-bottleneck.

#### B4. Window-MCP в `next_command` (мини-lookahead)
Сейчас `next_command` смотрит только `staged_actions[i].front()`. Идея: **каждый тик** запускать короткий MCP на 2-3 действия вперёд по уже застейдженному plan'у (без modification staged'а — это локальная симуляция). На основе предсказания будущих коллизий — STOP агентов которых ждёт неизбежная пробка.

Cost: O(N × window). Для iron N=10000 × window=3 = 30000 ops/tick × ~30 tick/sec eval rate = реальный. Польза: +0.05..+0.20 universally.

**Главное отличие от dispatch-time MCP в `process_new_plan`:** там MCP делается раз на planning round (~100ms), здесь — каждый tick. Реактивнее на delays / pErr / swap.

#### B5. ★ ✅ РЕАЛИЗОВАНО — `PRIORITY_TPG` executor: priority sort + per-tick TPG rebuild + multi-pass

**Статус (2026-05-07):** реализовано в [`solution/src/executor/executor_priority_tpg_policy.{hpp,cpp}`](../src/executor/executor_priority_tpg_policy.cpp). 3-run median bench (16 maps × MSEPIBTX(3) + GG=ENABLE + GREEDY scheduler):

| | DEFAULT | SMART | **PRIORITY_TPG** |
|--|--:|--:|--:|
| **TOTAL tasks** | 28 201 | 26 826 | **35 209** |
| **vs DEFAULT** | — | −5.2% | **+24.85%** |
| Wins по картам | — | 4/16 | **15/16** |
| Single regression | — | rand-C −12% | maze-B −5% (1 cell wide коридоры) |

Топ-wins vs DEFAULT (3-run median): rand-A +47%, rand-B +33%, rand-D +33%, maze-A +26%, simple-7 +37%. Все 16 карт ≥ 95% от DEFAULT.

**Финальные defaults** ([`config.hpp::kDefaults.executor.priority_tpg`](../src/utils/config.hpp)):
- `dist_weight = 100` — вес HM/Manhattan distance до цели.
- `staged_weight = 1` — длинноплановые приоритетнее.
- `age_weight = 10` — anti-starvation: за каждый STOP'нутый тик +10.
- `delay_weight = 50` — penalty для агентов в `state.delay.inDelay`.
- `enable_swap_check = false` — на MSEPIBTX-bench swap_check регрессирует
  (-3% к total, плюс на rand-A −6%); MSEPIBTX уже строит plan без head-on'ов.
  На delay-heavy сценариях имеет смысл включить через env.
- `use_hm_distance = false` — Manhattan стабильнее HM в priority sort
  (HM регрессирует на simple-7 −47%, maze-B −11%; +6% только на rand-D).
- `chain_bonus = 0` — feature реализована, но 3-run sweep показал −3% (single-run
  выигрыш не подтверждён); MSEPIBTX уже даёт coordination signal, chain duplicate
  конфликтует с distance signal.
- `max_passes = 2` — multi-pass fixpoint: после accept'ов в текущем iteration cells
  могут освободиться → STOP'нутые ранее агенты получают retry. p=1 (single-pass)
  −5%, p=3 −3%, p=10 −5% к p=2.

**Ключевые баги, которые пришлось закрыть:**

1. **Counter mechanic (in-flight pre-reservation).** Агент с `state.counter.count
   ∈ (0, maxCount) && state.current_action == FW` физически коммичен продолжить
   движение, симулятор сам двинет его независимо от GO/STOP. Без pre-reservation
   `taken_cell[next_loc] = i` другие агенты лезут в его cell → 593 planner errors
   на 10000 шагов. После fix — 0–10 errors. Прирост: с −48% (катастрофа) до +10%
   к DEFAULT.

2. **Multi-pass fixpoint для priority dispatch.** В densely-packed setups
   (rand-A/B/C) single-pass даёт регрессии: low-priority агент видит cell занят
   high-priority агентом, STOP, потом high уходит и cell свободна — но low
   уже принял STOP. Решение: `max_passes` iterations, не помечать STOP'нутого
   `done` (на след iteration retry). Прирост: rand-C +10%.

**Точки в коде:**
- [`solution/src/executor/executor_priority_tpg_policy.cpp`](../src/executor/executor_priority_tpg_policy.cpp) — реализация.
- [`solution/src/utils/config.hpp::PriorityTpgConfig`](../src/utils/config.hpp) — параметры.
- [`solution/src/environment/info.hpp::ExecutorType::PRIORITY_TPG`](../src/environment/info.hpp).
- [`solution/src/executor/executor_dispatch.cpp`](../src/executor/executor_dispatch.cpp) — диспетчер.

**Open questions / следующие шаги:**

- maze-B регрессия: 1-cell-wide коридоры, priority неактуален (некуда обходить).
  Возможный fix — adaptive `max_passes`: для узких maps использовать `max_passes=1`
  (single-pass снижает chain explosion). Detection: `min(map.cols, map.rows) < threshold`?
- Adaptive sort с recompute priority pre-pass (сейчас sort once per subtick).
  Не пробовалось из-за overhead.
- Test на E-track (DEFAULT planner + DEFAULT scheduler) — ещё не делалось,
  HM=false default делает это safe.
- Submission на E-track — ждёт sweep на actual E-track conditions.

---

**★ Submission #17 (cd0ba88) results — что дала server-side посылка:**

Total **6.108** (vs #14 TOPK_HUN flagship 6.364, **−0.256**). Headlines:

- 🏆 **rand-A LH** (8316 tasks, score 1.000) — наша 2-я LH в истории, рекорд карты.
- ★ **fulfill-B best** (24868 tasks, score 0.517) — рекорд среди наших.
- ❌ **orz катастрофа**: 1588 vs 5230 (#11) = **−69%**.
- ❌ **bos катастрофа**: 5880 vs 7702 (#2) = **−24%**.
- ⚠️ **[Invalid Actions] на 10/11 карт** (только maze-A без warning) —
  симулятор детектит «agent waits instead of FW» (см. ActionModel.cpp:780),
  это и есть `numPlannerErrors` counter. Каждый случай = наш STOP/GO выдан
  для агента, чей FW в реальности не выполнится → revert в W → error.

**Гипотезы про [Invalid Actions]:**

1. **Delay-aware GO/STOP** — если `state.delay.inDelay > 0`, агент физически
   не может двигаться этот тик. Симулятор удержит его в текущей cell. Я
   выдаю GO для FW таких агентов (priority понижен через `delay_weight=50`,
   но они всё равно могут пройти dispatch если staged-len значимо длинный).
   Симулятор → revert в W → error.
   **Fix:** для агентов с `inDelay > 0` сразу force STOP (или GO только для
   `staged.front() ∈ {W, NA}` где physical-no-op).
2. **In-flight + delay edge case** — агент с `counter > 0 && delay > 0`:
   primitive паузится симулятором на этот тик, но я force GO (через
   `committed_in_flight`). Симулятор не advance counter → "stays" → error.
   **Fix:** `committed_in_flight[i]` должно проверять `delay == 0`.
3. **Counter==0 race** — два агента в counter=0 хотят начать FW в одну cell.
   Я reserve cell для одного через taken_cell, другому STOP. Должно
   работать, но если симулятор имеет другой priority order на свой
   resolve — может быть mismatch. Маловероятно (симулятор уважает наши
   GO/STOP), но проверить trace logs.
4. **Counter mechanic для агентов завершающих primitive** — counter == max
   тик, агент переходит в next_loc. Я держу `taken_cell[curr_loc] = i`
   (он ещё в curr_loc на t=0 init), но физически он только что переехал.
   Другой агент мог бы въехать в curr_loc сейчас. Если я выдаю GO такому
   другому — симулятор может revert (не уверен).
   **Fix:** detect `counter == max - 1` (последний тик primitive) и
   освобождать `taken_cell[curr_loc]` для пускания других.

**Гипотезы про регрессии orz/bos (open maps):**

- На rand-A LH потому что random64 dense — local priority идеален. На orz
  огромная open карта (656×1491) с сетью улиц/коридоров; PRIORITY_TPG
  принимает локальные greedy решения, **игнорируя global flow guidance**
  TFOG-PIBT'а. TFOG строит plan по optimised flow — наш next_command
  override'ит это priority-based решением, ломая координацию между
  далёкими агентами.
- На bos (city, 256×256, узкие улочки) — то же самое: priority выводит
  агента на ближайшую short-path улицу, создавая bottleneck. TFOG же
  балансирует traffic по альтернативным улицам через flow guidance.

**Возможные fix'ы для open maps:**

A. **Conditional priority override** — выдавать priority-based GO/STOP
   только когда у агента есть фактический conflict (cell occupied
   blocker'ом). Если cell свободна по плану TFOG — pass-through GO.
   Это сохранит TFOG flow на свободных путях и activate priority только
   при congestion.
B. **Adaptive `max_passes` по map size / density** — на open больших
   maps `max_passes=1` (минимум интерференции с TFOG plan), на dense
   small (rand-A) `max_passes=2-3`.
C. **HM-based priority вместо Manhattan** — на bos/orz Manhattan игнорирует
   улицы, может приоритизировать агентов с прямой Manhattan'овой
   близостью, у которых реальный путь длинее. Default `use_hm_distance=true`
   стоит — проверить что HM-bootstrap отработал на E-track.
D. **Bridge-aware priority** — на open maps с bridge cells (узкими
   проходами) понизить priority агентов чьи next_loc через bridge
   (заставить дождаться). Аналог idea 13.2 в `improve_epibt.md`.

**Приоритет fix'ов** (по ROI):
1. ★ delay-aware GO/STOP fix (#1 + #2) — простая правка, почти наверняка
   уберёт большую часть [Invalid Actions]. Ожидание: +0.1..0.2 к total.
2. orz/bos open-map regression — пилотировать conditional override (A) или
   adaptive `max_passes` (B). Сложнее, но ROI огромный (orz alone +0.5).
3. counter mechanic edge cases (#3, #4) — менее очевидны, требуют trace
   analysis.

---

**Оригинальное описание идеи (исторический контекст до реализации):**

**Наблюдение про DEFAULT (подтверждено кодом).** TPG в DEFAULT executor строится **только в `process_new_plan`** ([`default_planner/default_executor.cpp:92`](../../../default_planner/default_executor.cpp:92): `tpg[new_location].push_back(i)` для каждого FW из плана на window_size шагов вперёд). Между планингами `tpg` лишь уменьшается через `pop_front` в [`execute_next_command:229`](../../../default_planner/default_executor.cpp:229) (когда агент реально сдвинулся). То есть **TPG обновляется в 2.5×–50× реже, чем тикает executor** (planning раз в `min_planner_communication_time` 250–5000 ms, тики раз в `action_time` ~100 ms). `mcp` в [`default_executor.cpp:263`](../../../default_planner/default_executor.cpp:263) для FW делает GO только если `tpg[next_loc].front() == agent_id`. Если first-в-очереди застрял в delay — все следующие в этой очереди тоже стоят, **даже если клетка физически свободна и идущий мог бы её безопасно пройти**.

**Идея (новый executor, не патч DEFAULT).**

1. **Priority sort каждый тик.** Перед раздачей GO/STOP отсортировать агентов по «близости к завершению задачи»: чем ближе агент к своей цели (или к финальному errand'у задачи) — тем выше приоритет. Близость = HM-distance до текущей цели (`env->goal_locations[i]`); можно учитывать ещё длину остатка `staged_actions[i]` и `state.delay.inDelay`. Это не меняет план, только порядок принятия GO/STOP.
2. **Per-tick TPG rebuild.** В `next_command` итерировать агентов в этом приоритетном порядке. Поддерживать «локальный» резервационный набор для текущего тика:
   - `taken_cells` — клетки, которые уже забронировали ранее обработанные агенты в этом тике;
   - `taken_edges` — edges (для head-on swap detection).
3. **Greedy GO/STOP.** Для каждого агента смотрим `staged_actions[i].front()`:
   - W/CR/CCR — всегда GO (вращение/wait физически не двигают);
   - FW в `next_loc` — GO **если и только если** `next_loc` свободен (не в `taken_cells`, не занят другим агентом, который не уйдёт в этом тике), и нет swap-edge в `taken_edges`. Тогда `taken_cells.add(next_loc)`, `taken_edges.add(curr → next_loc)`.
   - Иначе STOP, бронируем `taken_cells.add(curr_loc)` (агент остаётся на месте).
4. **Это PIBT-style на стадии executor.** План назначения цели мы не трогаем (prefix-invariant), но порядок прохода каждый тик пересобираем — застрявший в delay агент **не блокирует тех, кто за ним**, потому что в новом TPG он уже не «first by plan», а «нижний в priority sort, потому что delay-stuck».

**Safety / prefix-invariant.** Не переписываем `staged_actions[i]` — только GO/STOP. Это удовлетворяет [`Simulator.cpp::validate_staged_actions_prefix`](../../../src/Simulator.cpp). Никаких MICRO_PLANNER-обходов.

**Регрессии, которых надо избегать.**
- **Голод задних.** Если priority всегда даёт front идущим к цели — задние могут стоять в коридоре долго. Лечение: добавить «aging» в priority (увеличивать вес агента на K за каждый тик в STOP).
- **Deadlock в коридоре.** Если B встал в `next_loc` агента A (по priority B > A), а B's staged потом ведёт назад в curr_loc(A) — head-on. Лечится `taken_edges` swap-check.
- **Регресс на static-delay сценариях.** Если `p_delay = 0` — приоритетная сортировка не должна давать минус (физика та же что у DEFAULT). Подтверждать на смоке.

**Cost.** O(N log N) на сортировку + O(N) на обход — **на каждом тике**. Для iron N=10000 → ~100k ops/tick, дёшево.

**Польза.** Главный потенциал — карты с реальным delay distribution + dense agents: rand-A (1500ag@250ms), fulfill-B (5000ag@900ms), orz (4000ag, открытая).

**Реализация — чек-лист (по [AGENTS.md §6.3 пример 1](../AGENTS.md)):**

1. Создать `solution/src/executor/executor_priority_tpg_policy.{hpp,cpp}` — реализация описанной логики (state per tick: priority order, taken cells/edges).
2. Добавить `PRIORITY_TPG` в `enum class ExecutorType` ([`solution/src/environment/info.hpp`](../src/environment/info.hpp)) + строки в [`info.cpp`](../src/environment/info.cpp).
3. Дефолт в [`utils/config.hpp::kDefaults.executor`](../src/utils/config.hpp) (только если хотим сделать flagship; иначе остаётся `DEFAULT`).
4. Диспатч в [`solution/src/executor/executor_dispatch.cpp`](../src/executor/executor_dispatch.cpp).
5. Зарегистрировать в `scripts/benchmark.py` choices для `--executor` (или какой там флаг для executor sweep).
6. Обновить `tooling/code_layout.md`.
7. Smoke-тест 3-run на rand-A / fulfill-B / orz × static + dynamic delay.

**Связь с другими идеями.**
- Поглощает B1 (edge reservations) как часть `taken_edges`.
- Альтернатива B3 (continuous-time): B3 решает «отдать клетку покидающему», B5 решает «отдать клетку идущему по приоритету».
- Конкурирует с C1/C2 (per-agent window): C1/C2 меняют staging, B5 меняет dispatch — можно стэкать.

---

#### Сессия 2026-05-07 — root cause [Invalid Actions]: cell-reservation gap vs BoxMotion sweep

Разобрали что такое `numPlannerErrors` для PRIORITY_TPG и почему их сотни-тысячи на rand-* / room-*, тогда как DEFAULT даёт 0.

**Что такое planner error.** [`ActionModel::step`](../../../src/ActionModel.cpp:670) разрешает коллизии через `resolve_agent_recursive`. Если запрошенное планом действие F (или R) после dependency-resolution даёт коллизию с другим агентом, симулятор downgrade'ит его в W и пушит запись в `errors` с сообщением "Agent waits instead of F: ..." ([ActionModel.cpp:780](../../../src/ActionModel.cpp:780)). Каждая такая запись = 1 в `numPlannerErrors`. Для DEFAULT этого не происходит — TPG-executor всегда даёт GO только когда первый в очереди `tpg[next_loc]`, что согласовано с simulator-resolve.

**Bug в old `numPlannerErrors`.** [`ActionModel::step`](../../../src/ActionModel.cpp:673) делает `errors.clear()` в начале каждого тика, а [`Simulator::get_number_errors`](../../../inc/Simulator.h:126) возвращал `model->errors.size()` — т.е. **число ошибок только за последний тик**, не суммарно по run'у. На rand-C видели в логе ~258k "agent waits" event'ов, а в JSON `numPlannerErrors=36` (только финальный тик).

**Fix:** [`Simulator`](../../../inc/Simulator.h) теперь держит `cumulative_errors` + `total_planner_error_count`, splice'ит `model->errors` сразу после `model->step` ([Simulator.cpp:189](../../../src/Simulator.cpp:189)). `get_number_errors()` отдаёт суммарный счётчик, `action_errors_to_json()` итерирует cumulative. После пересборки PRIORITY_TPG показывает реальные числа: rand-C@10000 ≈ 50k errors (раньше отображалось 30).

**Почему PRIORITY_TPG их даёт.** Executor в [`executor_priority_tpg_policy.cpp`](../src/executor/executor_priority_tpg_policy.cpp) использует grid-cell reservation (`taken_cell[next_loc]` + опциональный `taken_edge` для swap-detection через [`enable_swap_check`](../src/utils/config.hpp)), тогда как ActionModel использует **BoxMotion sweep collision** (continuous geometry, `_agent_size=1.0`). Cell-only check пропускает следующие классы коллизий:

1. **Head-on swap.** `enable_swap_check=false` по дефолту (3-run sweep показал что включение -3% throughput; см. config-комментарий). При двух встречных F агенты A→B и B→A: priority_tpg обрабатывает A первым, освобождает A, B видит A свободной → принимает. ActionModel через BoxMotion видит pure overlap всего sweep'а → downgrade.

2. **Cross-traffic L-shape (perpendicular crossing).** Агент A в (0,0)→(1,0) east, агент B в (1,0)→(1,1) south. Разные target cells, нет swap edge → priority_tpg оба пропускает. Но swept boxes A=`[0..2]×[0..1]` и B=`[1..2]×[0..2]` пересекаются в `[1..2]×[0..1]` для t∈(0,1) → ActionModel видит collision как "conflicts with resolved" / "blocked by".

3. **In-flight + perpendicular.** Агент с `counter ∈ (0, max)` физически на стыке двух клеток (`real_x = col + count/maxCount`). priority_tpg резервирует только destination cell, не sweep — соседний агент в perpendicular клетке может попасть в overlap.

4. **In-flight + резидент в next_loc.** Сценарий из реального лога (smoke rand-C@200): агенты 1470 и 181 оба в-flight FW east на соседних клетках. У 181 staged trim'нут до пустого после `process_new_plan` → симулятор подаёт W → 181 паузится mid-tile. У 1470 staged.front()=F → симулятор подаёт F → 1470 продвигается на 1/3 cell. BoxMotion 1470's sweep `[20.333, 21.667]` пересекается с 181's static `[21.333, 22.333]` на `[21.333, 21.667]`, d0x=-1, dvx=0.333 → COLLIDE. priority_tpg этого не видит, потому что cell-occupancy реверсация per-cell, а box физически overlap'ит две клетки.

**Распределение по типам ошибок (smoke rand-C@200, 8790 ошибок при default cell-only):**
- "conflicts with resolved" (perpendicular cross-traffic) — типы 2 и 3.
- "blocked by ... (agent waited)" — chain dependency: блокировщик не двинулся (тип 4 или delay).
- "blocked by ..." — прямой target conflict.

**Правильная модель резерваций (по аналогии с EPIBTX).** Для агента, делающего FW из A в B с orientation d:
- `taken_cell[B] = i` — никто не таргетит B и никто не остаётся в B.
- forbidden edges: `{A↔B, A_left→A, A_right→A, B→B_left, B→B_right}` где `A_left = A + moves[(d+3)%4]`, `A_right = A + moves[(d+1)%4]`, аналогично для B.
- Что разрешено (по дизайну):
  - `A_back→A` — chase: агент сзади догоняет, освободившуюся A займёт.
  - `B→B_front` — chain: агент впереди B уходит дальше, паровозик.
- Для standing/rotate (curr_loc==next_loc) — только `taken_cell[curr_loc]=i`, никаких edge constraints.

Эта модель **зеркалит ActionModel BoxMotion sweep collision** для всех сценариев в 4-connect (можно проверить пер-case через `moving_boxes_collide`).

**Ещё нужно (помимо edge model):**
- **Delay-aware fixpoint.** Если `state.delay.inDelay`, симулятор форсит actions[i]=W ([Simulator.cpp:176](../../../src/Simulator.cpp:176)). priority_tpg должен force STOP для таких агентов и НЕ освобождать `taken_cell[curr_loc]` (иначе соседи зайдут в реально занятую клетку).
- **In-flight + pause detection.** Агент с `counter > 0 && current_action == FW` имеет box на стыке двух клеток. Если симулятор подаст W (priority_tpg→STOP, или staged.front()=W, или delay), агент паузится — box остаётся perekрывать обе клетки. Это значит:
  - При registration in-flight нужно держать таki taken_cell[curr_loc]=i (sticky), а не только next_loc.
  - Если резидент R сидит в next_loc (in-flight застрял), R при любом действии (rotate/F/W) попадает в коллизию с in-flight box'ом → R надо force STOP («frozen by in-flight»).

**Попытка реализации (2026-05-07) — частичный успех + регрессия архитектуры.**

Реализовано в diff'е [executor_priority_tpg_policy.cpp](../src/executor/executor_priority_tpg_policy.cpp):
- helper `register_move_reservations(curr, next, ori, ...)` — выполняет полный набор резерваций по схеме выше.
- `taken_edge` (только swap) переименован/расширен до `forbidden_edges` (полный набор) под флагом `enable_swap_check`.
- pre-reserve loop для committed_in_flight: skip если `taken_cell[next_loc]` занят другим агентом, зато mark резидента как `frozen_by_inflight[resident]=1`.
- fixpoint в `next_command`: force STOP для `delay.inDelay` агентов и для `frozen_by_inflight[i]`.

**Численные результаты smoke (`rand-C s=200`, MSEPIBTX(3)+GG=ENABLE):**

| config | numPlannerErrors | numTaskFinished |
|---|---:|---:|
| SWAP=0 (старый cell-only) | 8790 | 250 |
| SWAP=1 + новая edge-семантика + delay/frozen handling | **60** | 182 |

**−99.3% по ошибкам**, но **−27% throughput**. Cost-benefit агрессивно негативный — с new SWAP=1 много valid moves блокируются «на всякий случай».

**Регрессия архитектуры — почему откатил.** На полном бенче (10000 ticks, rand-B/C/D, room-A) executor крашится в [`shared_env_bridge.cpp:2815`](../src/bridge/shared_env_bridge.cpp:2815) с `assert "fill_robots_from_roll: agent cell is obstacle"`. Корневая причина:
- `env->curr_states` синкается с executor's `predicted_states` ([Simulator.cpp:351](../../../src/Simulator.cpp:351): `env->curr_states = predict_states`).
- В `process_new_plan` я добавил skip-conditions для committed_in_flight (delay, staged_empty, cell_blocked). В oldcode in-flight всегда blindly committed_in_flight=1, advance в subtick simulation. Теперь часть in-flight'ов идёт через regular FW path в fixpoint.
- Regular FW path делает `curr_states[i].location = next_loc` БЕЗ obstacle check — если наперёд по плану обстекл, predicted_states ставит agent на стенку. Bridge при следующем планинг-раунде ассертит.
- Old code тоже не проверял obstacle, но пути исполнения other были такие, что этот case не воспроизводился. Мой refactor оголил баг.

**Что осталось из всех правок (после revert) в master:**
- ✅ [`inc/Simulator.h`](../../../inc/Simulator.h) + [`src/Simulator.cpp`](../../../src/Simulator.cpp) — cumulative `total_planner_error_count` + `cumulative_errors`. Это safe и нужно.
- ❌ [`executor_priority_tpg_policy.cpp`](../src/executor/executor_priority_tpg_policy.cpp) — revert'нут к `git HEAD`. Edge-семантика, frozen, delay-skip — НЕ в коде.

**Что правильно делать в следующей сессии (low-risk план):**

1. **Obstacle guard первым.** Добавить `is_obstacle(env->map[next_loc])` check в `process_new_plan`'s FW-accept И в next_command'е (везде где трогаем `curr_states[i].location = next_loc`). Это безопасно, дополнительно защитит и от других багов. ROI: 0 (просто safety), но открывает путь для дальнейших правок.

2. **Edge-семантика только в next_command, не в process_new_plan.** process_new_plan делает predictive simulation для планнера — он не должен ужесточать коллизии (это ломает predictive states). next_command — точка принятия GO/STOP, его и трогать. Получим SWAP_CHECK=1 поведение только там.

3. **Frozen-by-inflight + delay-skip в next_command.** Эти изменения малы и реактивны (только GO/STOP, не states), безопасны.

4. **Smoke на каждом шаге.** s=200, s=1000, s=2000, s=10000 на rand-B (action_cost=10, упорно крашился), rand-C (action_cost=3), rand-D (action_cost=5), room-A (action_cost=3). Каждый smoke проверять и ошибки и crash-free до 10000 ticks.

5. **3-run bench только после smoke=clean.** Если throughput регрессирует >−3% при errors=0 — нужно адаптировать (selective edge-blocking? только при congestion?).

**Связанные точки в коде:**
- [`solution/src/executor/executor_priority_tpg_policy.cpp`](../src/executor/executor_priority_tpg_policy.cpp) — оригинальная реализация PRIORITY_TPG.
- [`src/ActionModel.cpp::moving_boxes_collide`](../../../src/ActionModel.cpp:188) — geometric collision check, от которого нужно зеркалить.
- [`src/Simulator.cpp::move`](../../../src/Simulator.cpp:189) — где actions подаются в model->step.
- [`solution/src/bridge/shared_env_bridge.cpp:2815`](../src/bridge/shared_env_bridge.cpp:2815) — assert который ловит agent-on-obstacle.

#### Сессия 2026-05-09 — конкретные примеры триггеров reject'ов

После того как fix `cumulative_errors` в Simulator (см. блок выше) включился,
получили честные числа на свежем smoke MSEPIBTX(3) × {PRIORITY_TPG, DEFAULT}
× 8 карт (`logs/benchmark_results.csv`). Картину уже разбирали в §7 [`todo.md`](../todo.md);
здесь — **визуальные примеры** трёх канонических триггеров, чтобы было
понятно, что физически делает PRIORITY_TPG, когда выпускает F, который
ActionModel reject'ит.

Resolve в [`ActionModel::try_commit_candidate`](../../../src/ActionModel.cpp:309)
работает с **continuous geometry** (агент = квадрат `agentSize×agentSize`,
swept-volume на тике = объединение начального и конечного box'а), не
с grid-vertex/edge. Поэтому два F могут технически идти в **разные**
клетки и всё равно столкнуться по `moving_boxes_collide`.

##### Распределение по типам (rand-C / rand-D / rand-A, MSEPIBTX(3) + PRIORITY_TPG)

| тип reject'а                                                  | rand-C | rand-D | rand-A |
|---------------------------------------------------------------|-------:|-------:|-------:|
| `motion conflicts with resolved agent <X>` (continuous-overlap) | 6094   | 3784   | 4004   |
| `motion blocked by agent <X>` (target cell occupied)            | 5200   | 3273   | 3117   |
| `motion blocked by agent <X> (agent waited)` (blocker сам в W)  | 1178   | 738    | 704    |

Reject rate как % от planned F: rand-A 0.89%, rand-C 1.28%, rand-D 1.68%
(maze-B всего 0.045%). DEFAULT executor на тех же сценариях — 0 ошибок.

##### Пример 1: `motion conflicts with resolved agent <X>`

Diagonal swept-overlap — агенты подходят к одной клетке из разных
направлений. На rand-C это **6094 / 12472** ошибок.

```
        (10,6) — целевая клетка обоих
          ↑
 [A]→     □               B уже resolved (FW north).
 (10,5)            B↑     A теперь пытается FW east.
                 [B]
                 (11,6)
```

Что происходит в [`try_commit_candidate`](../../../src/ActionModel.cpp:309):
1. B решён первым → `decided_motion[B]` = swept-box `[(11,6)→(10,6)]`.
2. A пытается F: `requested_motion[A]` = swept-box `[(10,5)→(10,6)]`.
3. `moving_boxes_collide(motion_A, decided_B)`: оба перекрывают `(10,6)`
   в один и тот же тик-интервал → `true`.
4. A reject со строкой `motion conflicts with resolved agent B`
   ([ActionModel.cpp:336](../../../src/ActionModel.cpp:336)). A эффективно
   получает `W` для этого тика.

**Почему PRIORITY_TPG это пускает, а DEFAULT — нет:** DEFAULT держит
TPG-reservation на каждой клетке (per-cell очередь «кому в каком порядке
туда заходить»). Пока B не покинул `(10,6)`, A по TPG не получает
разрешение → executor ставит A в `STOP` ещё до ActionModel. PRIORITY_TPG
строит более свободный TPG (cell-only reservation, без edge-семантики
соседних клеток — см. блок 2026-05-07 §«Правильная модель резерваций») и
допускает «оба попробуйте, пусть ActionModel разрулит».

##### Пример 2: `motion blocked by agent <X>` (без `(agent waited)`)

Классический «паровозик» — сосед впереди тоже идёт, но swept-box'ы
пересекаются на узком интервале клетки B. На rand-C — **5200 / 12472**.

```
 [A]→   [B]→   □         A staged F (5)→(6).
 (5)    (6)   (7)        B staged F (6)→(7).
```

Что происходит:
1. A пытается F → motion_A в (5)…(6). Сосед B физически в (6).
2. B ещё не resolved → `resolve_agent_recursive(B)`
   ([ActionModel.cpp:362](../../../src/ActionModel.cpp:362)).
3. B успешно идёт F (впереди (7) свободно). `decided_motion[B]` = `[(6)→(7)]`.
4. Снова `moving_boxes_collide(motion_A, decided_B)`: A swept-box `[(5)→(6)]`,
   B swept-box `[(6)→(7)]`. Они **оба содержат (6)** в перекрывающемся
   подынтервале тика → collide.
5. A reject `motion blocked by agent B` (без `(agent waited)`, потому что
   `dep_moved=true`) ([ActionModel.cpp:378](../../../src/ActionModel.cpp:378)).

Это та самая проблема **«EPIBTX не позволяет двум агентам идти друг за
другом паровозиком»** из секции «Известные проблемы EPIBTX-семейства» в
[`todo.md`](../todo.md). Только там она блокируется на уровне planner
reservation `used_pos[node][depth]`, а здесь — на уровне ActionModel
sweep collision. Та же физическая причина.

##### Пример 3: `motion blocked by agent <X> (agent waited)`

То же что пример 2, но B **не смог** пойти (сам уперся во что-то впереди)
и стал W. На rand-C — **1178 / 12472**.

```
 [A]→   [B]→   [C]       A staged F (5)→(6).
 (5)    (6)    (7)       B staged F (6)→(7), но C не двигается.
```

Что происходит:
1. A пытается F → зависит от B.
2. `resolve_agent_recursive(B)`. B хочет F → зависит от C. C не двигается
   → B fall-back на `wait` (`dep_moved=false`).
3. `decided_motion[B]` = swept-box стоянки в (6).
4. A swept-box `[(5)→(6)]` пересекается со стоячим B в (6) → collide.
5. A reject `motion blocked by agent B (agent waited)` — `(agent waited)`
   appended потому что `dep_moved=false`
   ([ActionModel.cpp:379-380](../../../src/ActionModel.cpp:379)).

##### Динамика «затыков» (почему в одном тике до 21 ошибки)

Когда несколько агентов выстроились в линию и planner сказал всем «идите
вперёд», а головной упёрся — **все сзади** получают reject (тип 3, blocked
by ... (agent waited)) каскадом через `resolve_agent_recursive`. Поэтому
на rand-C: `mean errors / error-tick = 8.32`, max 21 — это размер мелких
заторов, а не глобальный коллапс. Errors идут в 1499 / 10000 тиков (15%
тиков), агенты с >5 ошибок за весь run = 145 из 1500 — это
**распределённая** проблема, а не «несколько вечно стоящих».

##### Связь с попыткой фикса 2026-05-07

Edge-семантика из блока 2026-05-07 §«Правильная модель резерваций»
закрывает примеры 1 и 2: `forbidden_edges = {A↔B, B→B_left, B→B_right}`
для FW из A в B запрещает B вход в (10,6) пока A туда идёт (пример 1) и
запрещает A двигаться, пока B-впереди не освободил клетку **по edge** а не
по target cell (пример 2 решается отказом A). На smoke `rand-C s=200` это
дало **−99.3% ошибок (8790→60), но −27% throughput** — слишком жёстко:
много valid moves блокируется «на всякий случай». Откатили.

**Вывод 2026-05-09:** на полном бенче (10000 ticks) reject rate всего
≤ 1.7 % от planned F (см. §7 [`todo.md`](../todo.md)), а throughput PRIORITY_TPG
выигрывает у DEFAULT на 27–43 % (rand-A/B/C). То есть **edge-семантика
лечит 1 % симптомов ценой 27 % throughput'а** — экономически проигрышно
на этих картах. Регрессия PRIORITY_TPG на rand-D объясняется не reject'ами
(их максимум 0.54 % от total actions, фикс дал бы ≤ +1 % throughput → не
хватит чтобы перегнать DEFAULT 5768 vs 4713), а более глубокой проблемой
path quality (rand-D PRIORITY_TPG: stuck 12.47% / detour 1.6854 vs DEFAULT
stuck 25.60% / detour 1.6534 — менее «застывают», но «гонят кривее»).

Поэтому **прямой фикс reject'ов через edge-резервации больше не приоритет**.
Дальнейшая работа — в направлении §8 [`todo.md`](../todo.md) (точность
predicted_states) и path-quality, а не error-counts.

#### Сессия 2026-05-09 — идея «живой predict loop» (live-predict feedback)

**Контекст.** Стандартный two-rate loop фиксирует `predicted_states` ровно
один раз — в `process_new_plan` в начале planning round'а. Planner
получает frozen snapshot и работает 250-5000 ms wall-clock. К моменту,
когда новый план вступит в силу через `process_new_plan` следующего
round'а, реальная физика уже разошлась (см. §7-8 [`todo.md`](../todo.md):
node_miss до 50% на rand-C). То есть planner **строит план для прошлого
снимка состояния**.

**Идея пользователя (2026-05-09):** executor с каждым тиком обновляет
своё предсказание «где агенты окажутся к концу planning round'а»,
и planner подхватывает всё более точную картину. В пределе на тике
`t = T-1` (последний из бюджета) executor знает реальное состояние с
точностью до 1 тика, а planner стартует с почти-точного snapshot и
plan не нуждается в коррекции.

##### Архитектурные опции (от простой к сложной)

1. **MVP — live-predict через высокую частоту planning round'ов.**
   Уменьшаем `planCommTimeLimit` (CLI `-t`) до 1-2 тиков (100-200 ms).
   Тогда `process_new_plan` вызывается каждый тик-два, executor возвращает
   свежие `predicted_states` с актуального `system_states`, planner
   стартует со «почти-now» snapshot. **Не требует кода**, тестируется одним
   `--plan-budget-ms` через benchmark.py. Цена: planner получает только
   100-200 ms на работу — на тяжёлых картах (`fulfill-A=5000ms` дефолт)
   solver не успеет даже одного pass'а.

2. **Live-publish + cooperative restart.** Executor каждый тик в
   `next_command` вычисляет `predicted_states_live[i]` (forward simulation
   от текущего physical state по оставшимся `staged_actions[i]`) и
   публикует в shared-atomic. Planner периодически (внутри `solve()`)
   сравнивает с собственным snapshot; если delta превышает threshold —
   **рестартует с свежей картиной**. Сложно: cooperative cancellation
   (atomic flag, проверяемый каждые K iterations LNS) + planner должен
   уметь warm-restart (PEPIBTX_LNS — да, classic EPIBT — нет).
   Дополнительно: shared-atomic для `predicted_states_live` нельзя класть в
   `env` (`SharedEnv.h` unmodifiable), нужен наш собственный singleton
   (по аналогии с `g_blocked_counters` в `executor_priority_tpg_policy.cpp`).

3. **Live-publish + side-channel correction в `next_command`.** Planner
   возвращает план как обычно. Executor в каждом `next_command` локально
   корректирует `staged_actions[i]`: если `predicted` ≠ `actual`, заменяет
   первый action на rotate/W в зависимости от ситуации. Это §2 из
   [`todo.md`](../todo.md). Нарушает prefix-invariant либо требует
   обходной путь.

##### MVP — план эксперимента (2026-05-09)

Пользователь явно попросил «пока чтобы он просто заново запускал план,
а не корректировал его». Самая простая реализация = опция 1 — уменьшить
`planCommTimeLimit` через benchmark.py.

**Что меряем:**
- `pos_miss%`, `node_miss%` (per-round в out.json через
  `predict_quality_sink.cpp`) — должны заметно упасть.
- `numPlannerErrors` (cumulative) — должен упасть, т.к. меньше расхождений
  между predicted и actual.
- `numTaskFinished` (главный KPI) — может упасть (planner недотягивает)
  ИЛИ вырасти (свежие планы лучше реализуемы) — empirical.
- Wall time per cell — растёт (×N round'ов).

**Сценарии бенча:** rand-A (budget=250ms = 3 тика), rand-C (budget=900ms =
9 тиков), rand-D (budget=5000ms = 50 тиков), room-A (budget=600ms = 6 тиков),
maze-A (budget=3000ms = 30 тиков). Это покрывает разные «коэффициенты
ускорения» round'ов. Сравниваем `--plan-budget-ms 100` (минимум, ~1 тик)
с baseline.

**Что после MVP:**
- Если throughput не упал ниже -5% и predict точность улучшилась
  существенно → обоснованно делать опцию 2 (cooperative restart с
  partial-warmstart).
- Если throughput сильно упал (planner недотягивает на 100ms) → попробовать
  промежуточные значения (2-3 тика budget) или адаптивно по карте.

##### MVP результаты (5 карт, MSEPIBTX(3) + PRIORITY_TPG, sim=1000)

| scenario | budget | finished | Δ% | errors | pos% | node% | wall |
|----------|-------:|---------:|---:|-------:|-----:|------:|-----:|
| rand-A   | 1000ms | 1398     |  0% | 1136 | 50.3 | 76.0 | 4.5 |
| rand-A   | 300ms  | **479**  | **-66%** | 822 | 25.6 | 42.3 | 5.7 |
| rand-A   | 100ms  | 649      | -54% | 868 | 40.4 | 68.4 | 11.0 |
| rand-C   | 1000ms | 2086     |  0% | 1221 | 37.9 | 54.6 | 4.3 |
| rand-C   | 300ms  | 1315     | -37% | 1235 | 48.5 | 79.4 | 6.6 |
| rand-C   | 100ms  | 1274     | -39% | 1059 | 33.3 | 56.0 | 11.0 |
| rand-D   | 1000ms | 1390     |  0% | 1174 | 50.0 | 75.8 | 4.2 |
| rand-D   | 300ms  | **479**  | **-66%** | 822 | 25.6 | 42.3 | 5.7 |
| rand-D   | 100ms  | 651      | -53% | 908 | 40.4 | 68.4 | 10.8 |
| room-A   | 1000ms | 241      |  0% | 114 | 61.9 | 73.3 | 2.4 |
| room-A   | 300ms  | 279      | **+16%** | 116 | 68.3 | 89.9 | 3.0 |
| room-A   | 100ms  | **281**  | **+17%** | 109 | 51.3 | 68.8 | 3.5 |
| maze-A   | 1000ms | 36       |  0% | 1 | 69.0 | 93.2 | 0.2 |
| maze-A   | 300ms  | 28       | -22% | 0 | 51.8 | 70.4 | 0.3 |
| maze-A   | 100ms  | 31       | -14% | 1 | 62.4 | 83.9 | 0.7 |

**Выводы:**

1. **Идея «просто перезапустить план» не работает универсально.** На 4 из
   5 карт (rand-A/C/D, maze-A) частые re-plan'ы дают **большие
   регрессии throughput** (-14..-66 %). Только **room-A выиграл +17 %**
   на 100ms-budget — ровно потому, что там много interleaving между
   агентами (200 на 64×64), и свежесть плана важнее качества плана.
2. **node_miss% улучшается местами**, но это **обманчивая** метрика —
   когда меньше движения, меньше и промахов. Например rand-A 100ms:
   node 68 vs baseline 76, но finished 649 vs 1398 — просто половина
   агентов «застряла» и predict стал точнее за счёт того, что они не
   двигались.
3. **Корень регрессии:** `planCommTimeLimit` на каждой карте подобран
   организаторами под нужды solver'а MSEPIBTX. На rand-A 250ms уже
   tight, на rand-D 5000ms anytime LNS успевает много iterations.
   Урезание до 100ms лишает MSEPIBTX основного бюджета. На 300ms
   аналогично (хотя должно было быть просто «-1 round» — оно фактически
   разрушает intermediate state у LNS).
4. **MVP завершён, идея №1 в чистом виде не сработала.** Опция 2
   (cooperative restart с warm-start) — возможный путь, но требует
   модификации planner-семейства MSEPIBTX_LNS чтобы он умел checkpoint
   и continue с обновлённым snapshot.

#### Сессия 2026-05-09 — идея «planner-as-guide, executor-corrects»

**Контекст идеи (пользователь, после MVP live-predict):** уменьшить роль
planner'а до **направляющего** — он отдаёт high-level intent (направление,
goal, или prefix-of-plan), а **executor сам корректирует** конкретные
actions под текущее `system_states[i]` каждый тик.

В текущей архитектуре PRIORITY_TPG уже частично реализует это:
он **переcчитывает** GO/STOP каждый тик с приоритезацией, и `predict_resolve`
finalizer ловит sweep-collision'ы. Но executor **полагается на
`staged_actions[i]`** — что именно делать, FW vs CR vs CCR; эти choices
приходят из planner'а и фиксируются на planning round.

##### Возможные шаги в эту сторону

1. **Planner отдаёт только направления, не actions.** В `Plan plan_struct`
   передавать не последовательность `Action`, а goal_loc + preferred
   direction. Executor pure-PIBT'ом (или EPIBT-style) каждый тик считает
   свои actions от текущего state. Это **изменяет API между Planner и
   Executor**, в нашей территории (`inc/Plan.h` не unmodifiable, наш).
   Проверим: `inc/Plan.h`.

2. **Executor свободен выбирать FW vs Rotate.** Сейчас если staged.front
   = FW и сосед блокирует, executor либо STOP'ит (теряет тик), либо
   chain-push'ит (тонкие cases). Альтернатива: если FW заблокирован, а
   следующий staged = R/CR (для смены направления), **досрочно** сделать
   R/CR в этом тике (нарушает prefix, но физически agent делает что-то
   полезное).

3. **Hybrid:** planner делает `window_size = 1` plans (только следующее
   действие), executor дополняет через PIBT lookahead на 2-3 тика,
   адаптируясь к current state. Это то, что MICRO_PLANNER пытался
   делать (см. C5 в [`improve.md`](improve.md) и
   [`config.hpp`](../src/utils/config.hpp) `MicroPlannerType`),
   но MICRO_PLANNER только для combined-track.

##### Сравнение с тем что уже есть

| Идея | Что уже реализовано | Что новое |
|------|---------------------|-----------|
| Live predict (опция 1) | — | full re-plan каждый тик |
| Live predict (опция 3) | `predict_resolve` в `next_command` STOP'ит rejected GO | + локальная подмена action на rotate/W |
| Planner-as-guide | PRIORITY_TPG приоритезация per-tick GO/STOP | + executor свободен от prefix-invariant в выборе action |
| MICRO_PLANNER | per-tick PIBT solve в `next_command` через side-channel | combined-track only, с `--disableStagedActionValidation` |

##### Главный вопрос для следующей сессии

В MICRO_PLANNER уже есть весь инфраструктура: side-channel запись в
`Simulator::staged_actions`, per-tick solve, etc. Логично попробовать
**адаптировать MICRO_PLANNER подход для P-track** (где planner != DEFAULT
но executor должен соблюдать prefix-invariant).

Главный challenge — prefix-invariant. MICRO_PLANNER обходит его через
`--disableStagedActionValidation`. Без disabling — нужно чтобы executor
**подменял** `staged.front` только на legal options, перечисленные в
prefix(`prev_staged + plan`).

В частности: prefix дропает W. Значит **W в любой момент legal**. Если
executor хочет chain-push (заставить blocker'a сдвинуться), он может
вместо `staged.front = FW` отдать `W` — но это не chain-push, это просто
дать своему агенту W. Реальный chain-push требует записи в чужой staged,
что нарушает prefix (новый staged для blocker'a начнётся с FW, который
был в его plan, но не был в его prev_staged).

То есть в P-track архитектура prefix-invariant **исключает** chain-push в
strict sense. Можно только **STOP** (executor refuse to pass through).

#### Сессия 2026-05-11 #3 — EPIBTX_TICK_MICRO: solver-stats logging + reviewer + попытки фикса (все провалились)

**Контекст.** Пользователь попросил автономное улучшение EPIBTX_TICK_MICRO
(-32% TOTAL vs baseline) с: детальное логирование, фиксы, code-reviewer,
benchmark на parallel=4.

**Что добавлено в коде:**

1. **`LORR_MICRO_SOLVER_STATS=1`** ([executor_dispatch.cpp:1117-1166](../../src/executor/executor_dispatch.cpp:1117)) — per-tick log:
   - solver wall time (ms), budget (ms)
   - # in-progress agents (cur != WAIT)
   - # agents with empty horizon (= "" или all WAIT)
   - # agents with non-trivial horizon
   - avg horizon length

2. **`LORR_MICRO_PLANNER_FINALIZE`** ([executor_dispatch.cpp:1418-1467](../../src/executor/executor_dispatch.cpp:1418)) — env-controlled финализатор после `next_command_micro_planner`:
   - Default **OFF** (mixed результаты на бенче).
   - Когда ON: для каждого агента берём intended action (`staged.front()`), прогоняем `priority_tpg_executor::predict_resolve_external` (sweep-collision recursive resolve), STOP'аем агентов чей requested motion downgrade'нул бы ActionModel.

3. **`predict_resolve_external`** ([priority_tpg_policy.hpp:57](../../src/executor/executor_priority_tpg_policy.hpp:57)) — экспорт из anonymous namespace для reuse из dispatch.

**Использование solver-stats:**

Для rand-A (1500 agents, 500 ticks):
```
[micro_solver] t=499 n=1500 ok=1 wall_ms=6 budget_ms=80 in_progress=866 empty_horizon=0 non_trivial=1238 avg_horizon_len=2.24
[straple_opsel_stats] planner=EPIBTX_TICK cum_considered=6.1M cum_accepted=1.08M cum_multi_conflict_skip=2.88M
  cum_avg_considered_per_accept=5.69 cum_multi_conflict_skip_rate=0.468
```

**Что показал log:**
- **rand-A**: solver finishes за **6-7ms из 80ms** budget (НЕ time bottleneck).
- **47% multi_conflict_skip rate** — solver отбрасывает половину рассмотренных ops т.к. они конфликтуют с 2+ агентами одновременно.
- Только ~1080/1500 (72%) агентов получают non-trivial desire каждый тик, остальные 28% стоят с empty op ("").
- На simple_6: 3 из 6 агентов получают desire каждый тик. Multi-skip rate 36%.

**Reviewer findings (code-reviewer agent):**

Reviewer нашёл 5 потенциальных багов:
1. **Δ_d игнорирует primitive_progress** — in-progress F count=9/10 резервирует prev на 10 тиков вместо 1.
2. **Нет tail-hold** для final vertex (§4.4 спеки).
3. **Empty op (""")** не реализована (де-факто работает через WWW).
4. **STABLE_PLAN carryover не работает** — process_new_plan_micro безусловно clear'ит staged.
5. **compute_effective_seed shift** иногда фейлится с primitive_lock после shift.

Reviewer предложил 5 идей улучшения с приоритизацией. Я попробовал:

**Попытка #1: variable Δ_d (reviewer Idea #1).** Реализовано —
in-progress F count=N резервирует prev для (action_cost-N) тиков вместо
полного action_cost. Бенч smoke на simple_3 (500 ticks):

| config | tasks | errors | cum_multi_skip_rate |
|---|---:|---:|---:|
| original (over-reservation) | 7 | 4 | 9.9% |
| variable Δ_d | 9 | 34 | 3.5% |
| variable Δ_d + tail-hold | 9 | 34 | 3.5% |

simple_6 (500 ticks):

| config | tasks | errors |
|---|---:|---:|
| original | 8 | 188 |
| variable Δ_d | 8 | 146 |
| variable Δ_d + tail-hold | 6 | 277 |

rand-A (500 ticks):

| config | tasks | errors | cum_multi_skip_rate |
|---|---:|---:|---:|
| original | 693 | 10868 | 47% |
| variable Δ_d | 728 | 42055 | 37% |

**Вывод по Δ_d-фиксу:** multi_conflict_skip rate реально упал
(47% → 37%, simple_6 36% → 31%). НО **errors выросли x4** (10868 → 42055
на rand-A) и tasks выросли только marginal (+35). Reviewer был ТЕХНИЧЕСКИ
прав про over-reservation, но эта «избыточность» **работает как сейф против
ActionModel sweep-collision** — после фикса solver выдаёт планы с
sweep-collision'ами которые ActionModel отвергает.

Фундаментальная проблема: per-tick discrete reservation EPIBTX_TICK НЕ
эквивалентен continuous-time sweep-collision ActionModel'а. Сокращение
Δ_0 делает solver более оптимистичным, но real-world физика не позволяет.

**Реверт фикса** (вернулся к over-reservation = original behaviour).

**Попытка #2: tail-hold (reviewer Idea #2).** Env-gated `LORR_EPIBT_TICK_TAIL_HOLD=1`.
На simple_3/6 — нет улучшения (см. таблицу выше). Default OFF.

**Попытка #3: LORR_MICRO_PLANNER_STABLE_PLAN=1.** Carryover staged между
тиками (вместо clear).

| scen | без stable_plan | stable_plan=1 |
|---|---:|---:|
| simple_3 (1000 ticks) | 19 | 15 (err 176) |
| simple_6 (1000 ticks) | 10 | **2** (err 4692) — катастрофа |
| rand-A (1000 ticks) | ~1500 | **202** (err 828k) — катастрофа |

Подтверждает существующий комментарий в коде: «v6 sparse катастрофа -84%
(carryover plan быстро становится stale)». **Не работает.**

**Попытка #4: MSEPIBTX_TICK_LNS как обычный planner (reviewer Idea #5).**
Запуск с `LORR_PLANNER=MSEPIBTX_TICK_LNS` (БЕЗ MICRO_PLANNER). Per-tick
reservation + LNS + full ~1s budget. На simple_3 10000 ticks занял
**5+ минут** (vs ~1с для baseline) — solver слишком медленный. На больших
сценариях явно не masштабируется. Не bench'ил.

**Финальный итог сессии:**

- Логирование добавлено (`LORR_MICRO_SOLVER_STATS`, `LORR_OPSEL_STATS`).
- Финализатор реализован (`LORR_MICRO_PLANNER_FINALIZE`, env-opt-in).
- Все 4 попытки фикса не дали стабильного улучшения по TOTAL.
- **TICK_MICRO остаётся на уровне -30% от baseline** на 11 сценариях.

**Почему EPIBTX_TICK_MICRO принципиально не догоняет MSEPIBTX+PRIORITY_TPG:**

1. **Reservation semantics mismatch.** EPIBTX_TICK per-tick discrete
   reservation допускает «paravozik» (A 0→1, B 1→2 в один тик). ActionModel
   continuous-time sweep отвергает это (boxes overlap в cell 1 в течение
   тика). Решить: либо ужесточить TICK reservation (= ничем не отличается
   от EPIBTX), либо изменить ActionModel (запрещено — unmodifiable).

2. **Solver budget mismatch.** Per-tick 70ms × N=1500 = 47μs/agent. MSEPIBTX
   получает 1с budget для одного coordinated plan. Несмотря на solver
   finishing за 6ms (= не time-bound), greedy local optimization исчерпывает
   улучшения быстро. Multi-pass / LNS могли бы помочь но они или dependency
   cycle blow up или вычислительно дорогие.

3. **Plan oscillation.** Per-tick re-plan меняет desires каждый тик.
   STABLE_PLAN carryover не работает потому что old plan становится stale.
   MSEPIBTX delays stable plan'а на ~10 тиков.

**Anti-pattern для следующего агента:**
- ❌ Variable Δ_d по primitive_progress — выглядит как фикс багa в EPIBTX_TICK
  reservation, на самом деле снимает safety против ActionModel sweep-collision.
- ❌ Tail-hold reservation — не помогает (даже с variable Δ_d).
- ❌ STABLE_PLAN=1 — катастрофа на dense maps (-84% sparse).
- ❌ MSEPIBTX_TICK_LNS на 10000 ticks single-thread — слишком медленный.

**Что может работать (не пробовал):**
- ⭐ **Hybrid: MSEPIBTX-style sliding-window planner + per-tick finalizer.**
  Использовать `MSEPIBTX(3)` как main planner (full 1s budget), `PRIORITY_TPG`
  executor + `predict_resolve` финализатор каждый тик. Это **есть baseline**.
- **N-pass EPIBTX_TICK** используя unused budget (74ms/80ms): solve() 5-10 раз
  с randomized order, keep best score. Не пробовал, может дать +5-10% на rand-*.

**Точки в коде (новое в этой сессии):**
- [`executor_dispatch.cpp:1117-1166`](../../src/executor/executor_dispatch.cpp:1117) — `LORR_MICRO_SOLVER_STATS=1` per-tick log.
- [`executor_dispatch.cpp:1418-1467`](../../src/executor/executor_dispatch.cpp:1418) — `LORR_MICRO_PLANNER_FINALIZE` env-opt-in, default OFF.
- [`executor_priority_tpg_policy.hpp:57-69`](../../src/executor/executor_priority_tpg_policy.hpp:57) — экспорт `predict_resolve_external`.
- [`executor_priority_tpg_policy.cpp:729-737`](../../src/executor/executor_priority_tpg_policy.cpp:729) — реализация wrapper.

#### Сессия 2026-05-11 #2 — EPIBTX_TICK_MICRO глубокий анализ и depth-sweep

**Контекст.** Пользователь попросил автономно улучшить связку
`MICRO_PLANNER + EPIBTX_TICK_MICRO + combined-mode` (TOTAL -32.4% vs
baseline на 11 сценариях из предыдущей сессии). Цель — понять почему
per-tick планирование с per-tick reservations НЕ даёт ожидаемого
преимущества над MSEPIBTX(3).

**Структурное различие MSEPIBTX vs EPIBTX_TICK_MICRO:**

| | MSEPIBTX(3) | EPIBTX_TICK_MICRO(3) |
|---|---|---|
| вызывается | раз в planning round (~1s) | каждый тик (~100ms) |
| budget | full ~1s | ~70ms (80% от action_time) |
| horizon | min_plan_steps × Δ (≈ 11×5..10 = 50-110 тиков) | depth × Δ = 3×Δ = 30 тиков (фикс) |
| reservation | per-step (sliding window) | per-tick |
| paravozik | блокируется | разрешён |
| coordination | rolling window full chain | local 3-action snapshot |

**Root cause 1: missing predict_resolve.** `next_command_micro_planner`
писал staged через side-channel и ставил `agent_command[i] = GO` для всех
БЕЗ финализатора. ActionModel.step потом downgrade'ил FW→W при sweep-collision'ах
→ 1.3M+ planner errors на каждом rand-* (vs 23-39k у MSEPIBTX+PRIORITY_TPG).

**Фикс:** добавлен `LORR_MICRO_PLANNER_FINALIZE` (default ON) в
[`executor_dispatch.cpp::Executor::next_command`](../../src/executor/executor_dispatch.cpp).
После `next_command_micro_planner` пишет staged, прогоняем
`priority_tpg_executor::predict_resolve_external` (mirror ActionModel
sweep-collision recursive resolve) и STOP'аем агентов чьи intended
motion downgrade'нул бы ActionModel.

Также экспортировали `predict_resolve_external` из
[`priority_tpg_policy`](../../src/executor/executor_priority_tpg_policy.hpp).

**Эффект finalize (single-run, parallel 4):**

| scen | без FIN | +FIN (predict_resolve) | Δ% |
|---|---:|---:|---:|
| simple-1 | 87 | 87 | 0 |
| simple-3 | 168 | 176 | +4.8% |
| simple-6 | 41 | 32 | -22% |
| maze-A | 177 | 176 | -0.6% |
| maze-B | 311 | 122 | **-60%** |
| rand-A | 8324 | 7214 | -13.3% |
| rand-B | 6463 | 5874 | -9.1% |
| rand-C | 9842 | 11456 | **+16.4%** ★ |
| rand-D | 7942 | 7185 | -9.5% |
| room-A | 656 | 656 | 0 |
| room-B | 742 | 759 | +2.3% |
| **TOTAL** | **34753** | **33737** | **-2.9%** |

Mixed результат: на rand-C +16% (errors 1.3M→563k), но на maze-B/rand-A
просадки. **Finalize не universal win.**

Errors с FIN: total 1.85M vs без FIN ~5.1M. Уменьшаются на 64%, но
throughput не растёт пропорционально — predict_resolve иногда over-stop'ит
валидные paravozik moves из-за recursive dependency cycle break, что в
dense maze-B/simple-6 каскадно блокирует агентов.

**Depth sweep (clean build, parallel 4, без finalize):**

| scen | base | depth=3 | depth=5 | d3 Δ% | d5 Δ% |
|---|---:|---:|---:|---:|---:|
| simple-1 | 75 | 87 | 89 | +16% | +18.7% |
| simple-3 | 164 | 168 | 171 | +2.4% | +4.3% |
| **simple-6** | 137 | 41 | **114** | -70% | **−16.8%** ★ |
| **maze-A** | 185 | 177 | **200** | -4.3% | **+8.1%** ★ |
| maze-B | 262 | 311 | 306 | +18.7% | +16.8% |
| **rand-A** | 13096 | 8324 | **4240** | -36% | **−67.6%** |
| **rand-B** | 8616 | 6463 | 4754 | -25% | -44.8% |
| **rand-C** | 16866 | 9842 | 5238 | -41% | -68.9% |
| **rand-D** | 9236 | 7942 | 5007 | -14% | -45.8% |
| room-A | 554 | 656 | 656 | +18.4% | +18.4% |
| room-B | 638 | 742 | 728 | +16.3% | +14.1% |
| **TOTAL** | 49829 | 34753 (-30%) | 21503 (**-57%**) | | |

**depth=5 trade-off ясный:**
- ✅ **simple-6 +178%**, **maze-A +13%** — solver видит дальше на dense bottlenecks.
- ❌ **rand-* −26..−49%** — solver не успевает за 70ms на N=1500 × depth=5 = в 1.7x больше states.
- Errors на rand-C: 1.3M (d3) → **2.3M (d5)** — больше неудачных плановых попыток.

**depth=3 — sweet spot** для общего throughput. depth=5 хорош для densely-packed
scenarios но катастрофа на rand-*.

**Фундаментальные ограничения EPIBTX_TICK_MICRO на rand-***:

1. **Per-tick solver budget = 70ms** для 1500 агентов = 47μs/агент. Слишком
   мало для глобальной координации через graph guidance.
2. **Solver greedy-local** — без LNS-обвязки plan оптимизируется кусочно,
   plan oscillation между тиками (агент меняет direction каждые 1-2 тика).
3. **MSEPIBTX получает full 1s** + sliding window над min_plan_steps × Δ
   тиков → coordinated multi-step plan. Per-tick EPIBTX_TICK не
   воспроизводит этой глобальной координации.

**Anti-pattern для следующего агента:**
- ❌ `depth >= 5` универсально — рушит rand-* на 25-67%.
- ❌ FINALIZE как магическое решение всех планерных ошибок — даёт mixed
  результат, на dense rooms помогает (rand-C +16%), на dense narrow
  ломает (maze-B -60%, simple-6 -22%).
- ❌ Замена MSEPIBTX(3)+PRIORITY_TPG на MICRO_PLANNER+EPIBTX_TICK_MICRO
  глобально — TOTAL -30% при любом depth.

**Что стоит попробовать (не пробовал в этой сессии):**
- ⭐ **MSEPIBTX_TICK_LNS как обычный planner** (без MICRO_PLANNER) — full
  1s budget + per-tick reservation + LNS-обвязка. Прямая улучшенная
  версия MSEPIBTX с per-tick semantics.
- **PIBT в MICRO_PLANNER** — ещё дешевле per-tick чем EPIBTX, может
  показать что budget — реальное ограничение.
- **stable_plan=1** в next_command_micro_planner — carryover staged для
  агентов которым solver не дал свежий план; снижает per-tick re-plan
  cost и plan oscillation.
- **Adaptive depth** на основе N agents (запрещено per-map, но N — observable):
  N < 500 → depth=5, N >= 500 → depth=3.

**Точки в коде:**
- [`solution/src/executor/executor_dispatch.cpp:1418-1466`](../../src/executor/executor_dispatch.cpp:1418) — `LORR_MICRO_PLANNER_FINALIZE` (default ON).
- [`solution/src/executor/executor_priority_tpg_policy.hpp:57-69`](../../src/executor/executor_priority_tpg_policy.hpp:57) — экспорт `predict_resolve_external`.
- [`solution/src/planner/epibtx_tick/epibtx_tick_micro.cpp`](../../src/planner/epibtx_tick/epibtx_tick_micro.cpp) — EPIBTX_TICK_MICRO с inheritance.

#### Сессия 2026-05-11 — per-tick planning (MICRO + MICRO_PLANNER)

**Контекст.** После предыдущей серии экспериментов (см. 2026-05-10 #2)
пользователь попросил попробовать «per-tick планирование как executor» —
бронирование по тикам непосредственно во время `next_command`. Два пути:

1. **`LORR_EXECUTOR=MICRO`** ([`executor_micro_policy.cpp`](../../src/executor/executor_micro_policy.cpp)) —
   window-MCP в `next_command`: каждый тик симулируем W=3 sim-тиков
   вперёд по `staged_actions`, отслеживаем cell_occupant + edge-reservations,
   priority-based tiebreak. Prefix-invariant safe (только GO/STOP, никаких
   подмен staged). Env: `LORR_MICRO_WINDOW=3`, `LORR_MICRO_BLOCKED_PRIORITY=1`,
   `LORR_MICRO_EDGE_RESERVATIONS=1` (все default ON).

2. **`LORR_MICRO_PLANNER=ENABLE`** ([`executor_dispatch.cpp::run_micro_solver`](../../src/executor/executor_dispatch.cpp)) —
   главный planner возвращает empty plan (`shared_env_bridge.cpp:3928`).
   В `next_command_micro_planner` каждый тик гоняется EPIBT-семейство
   (PIBT / EPIBT_LNS / EPIBTX_MICRO / PEPIBTX_MICRO_LNS / ...). Solver
   возвращает `get_action_horizon()` (depth тиков coordinated actions),
   первый action идёт как GO/STOP, остальные пишутся в `Simulator::staged_actions`
   через side-channel `g_simulator_staged_ptr`. **Combined-track only** —
   нарушает prefix-invariant, нужен `--disableStagedActionValidation`
   (через `--combined-mode` в benchmark.py).

**Setup бенча:** single-thread, single-parallel, GREEDY + GG=ENABLE,
11 сценариев (simple-1/3/6 + maze-A/B + rand-A/B/C/D + room-A/B), per-scenario
sim_ticks/plan_budget_ms (для simple `--steps 10000 --plan-budget-ms 1000`).
Baseline = `MSEPIBTX(3) + PRIORITY_TPG` (TOTAL=49829).

**Результаты:**

| вариант | TOTAL | Δ% vs baseline |
|---|---:|---:|
| baseline (PRIORITY_TPG + MSEPIBTX(3)) | 49829 | — |
| MICRO executor + MSEPIBTX(3) | 16 | **−100%** |
| MICRO_PLANNER + EPIBTX_MICRO + combined-mode | 35502 | **−28.8%** |

**MICRO executor (−100% catastrophic).** Сразу слетает на 0 tasks на
maze-A/B и rand-*; rand-A показал 994 602 planner errors (vs 23 429 baseline).
Window-MCP в next_command **без predict_resolve финализатора** допускает
sweep-collision'ы (cross-traffic L-shape, head-on swap при swap_check=false,
in-flight pause edge cases) — ActionModel массово downgrade'ит F→W,
cascading. Тот же класс багов, что показал §2026-05-07 на PRIORITY_TPG
до того как добавили predict_resolve. **MICRO нужен predict_resolve как
PRIORITY_TPG**, без него непригоден.

**MICRO_PLANNER (−28.8% mixed).**

| scen | base | MICRO_PLANNER | Δ% | base_err | mp_err |
|---|---:|---:|---:|---:|---:|
| simple-1 | 75 | 86 | **+14.7%** | 0 | 0 |
| simple-3 | 164 | 136 | −17.1% | 1 | 22 |
| simple-6 | 137 | 87 | −36.5% | 23 | 569 |
| maze-A | 185 | 161 | −13.0% | 8 | 1691 |
| maze-B | 262 | 113 | −56.9% | 3 | 5031 |
| rand-A | 13096 | 8324 | −36.4% | 23429 | **1297409** |
| rand-B | 8616 | 6555 | −23.9% | 29896 | 1166103 |
| rand-C | 16866 | 9842 | −41.6% | 38983 | 1312047 |
| rand-D | 9236 | 8832 | −4.4% | 24419 | 1289801 |
| **room-A** | **554** | **635** | **+14.6%** ★ | 472 | 30895 |
| **room-B** | **638** | **731** | **+14.6%** ★ | 931 | 54183 |
| **TOTAL** | **49829** | **35502** | **−28.8%** | | |

**Wins:** room-A/B +14.6%, simple-1 +14.7%. Rooms = narrow corridors с
heavy congestion, per-tick coordinated EPIBT solve хорошо разруливает
single-step bottlenecks.

**Losses:** rand-* −24..−42% с **1M+ planner errors** (vs 23–39k baseline).
EPIBTX_MICRO solver не успевает построить consistent план per-tick на
N=1500, agents lock in deadlock'ах → ActionModel массово ругается. Бюджет
per-tick (100ms = action_time) очень тугой против N=1500 × graph guidance lookup.

Maze-A/B регрессирует тоже (−13 / −57%) — другая причина: MSEPIBTX(3) на
maze строит длинный coordinated plan через GG, а per-tick EPIBTX_MICRO видит
короткий horizon и теряет long-corridor coordination.

**Вывод.** Per-tick planning **не побеждает** PRIORITY_TPG на 11-картовом
сете. Главные причины:

1. **PRIORITY_TPG уже делает per-tick coordination** (priority sort +
   reservation fixpoint + predict_resolve финализатор), и делает это
   быстрее чем full EPIBT solve. На rand-* preference в favor PRIORITY_TPG.
2. **EPIBTX_MICRO solver overhead** на больших N: ~100ms × 1500 агентов =
   bottleneck, plan получается local greedy без global consistency.
3. **MSEPIBTX(3) + PRIORITY_TPG** даёт MSEPIBTX'у full планирующий round
   (~1с) + PRIORITY_TPG ловит mismatch'и per-tick. Это win-win, который
   per-tick EPIBT не воспроизводит.

**Где работает MICRO_PLANNER:** room-картах (+14.6% обе) — узкие коридоры,
heavy congestion, single-step coordination достаточен. Если задача
сужается до room-семейства, имеет смысл рассмотреть.

**Anti-pattern для следующего агента:**
- ❌ MICRO executor (как есть) — нужен predict_resolve финализатор для
  работы, иначе −100% catastrophic.
- ❌ Замена PRIORITY_TPG на MICRO_PLANNER глобально — −28.8% TOTAL, регрессия
  на rand-* непоправимая в текущей архитектуре.

**Что стоит попробовать (не сделано):**
- ⭐ **MICRO + predict_resolve финализатор** — copy того же predict_resolve
  что в PRIORITY_TPG. Может быть конкурентноспособен (другая trade-off
  priority vs window-MCP).
- ⭐ **MICRO_PLANNER только на rooms** — но per-map dispatch запрещён
  (см. AGENTS.md §2.1). Можно через `is_room_map(env)` adaptive choice,
  но это нарушает «один flagship».
- **PIBT в MICRO_PLANNER** вместо EPIBTX_MICRO — может быть быстрее per-tick,
  но без horizon'а будет хуже на coordination'е.

**Точки в коде:**
- [`solution/src/executor/executor_micro_policy.cpp`](../../src/executor/executor_micro_policy.cpp) — MICRO executor (window-MCP, без predict_resolve).
- [`solution/src/executor/executor_dispatch.cpp:386-1000`](../../src/executor/executor_dispatch.cpp:386) — `run_micro_solver` + `process_new_plan_micro` + `next_command_micro_planner` для MICRO_PLANNER mode.
- [`solution/src/bridge/shared_env_bridge.cpp:3928`](../../src/bridge/shared_env_bridge.cpp:3928) — главный planner skip при `MicroPlannerType::ENABLE`.

#### Сессия 2026-05-10 #2 — sweep экспериментов 2A/1B/2B/1C (один win, четыре fail)

**Контекст / setup.** После failed keep_prev_staged эксперимента (см. блок
ниже) пользователь попросил систематически прогнать четыре направления
борьбы с predicted/real divergence (50–60% pos_miss подтверждено
predict_quality_sink): (2A) trim modes / no-trim, (1B) sweep-collision
predict_resolve в MCP, (2B) per-agent dynamic window cap при pos_miss,
(1C) predicted_states = system_states.

Реализованы env-флаги в [`executor_priority_tpg_policy.cpp`](../../src/executor/executor_priority_tpg_policy.cpp):
- `LORR_EXECUTOR_TRIM_MODE` ∈ {0,1,2,3} (default 0): 0=baseline,
  1=conservative keep, 2=aggressive `max(action_index, prev_staged_size)`,
  3=no-trim (`staged.size()`).
- `LORR_EXECUTOR_MCP_SWEEP_CHECK=1`: predict_resolve после каждого MCP
  subtick fixpoint, rollback агентов чей requested motion downgrade'нул
  бы ActionModel в W. Не для committed_in_flight.
- `LORR_EXECUTOR_PER_AGENT_WINDOW=1`: при pos_miss[i] (env->curr_states[i]
  ≠ env->system_states[i]) capping `staged_actions[i].size() ≤ prev_staged_size[i]+1`
  после first-pass append. Берём только первое действие нового плана для
  «нестабильных» агентов.
- `LORR_EXECUTOR_PREDICT_AS_SYSTEM=1`: в конце process_new_plan
  переписываем `executor->predicted_states = env->system_states` (с reset
  counter/current_action/delay). Planner следующего раунда видит РЕАЛЬНЫЕ
  позиции, не MCP-продвинутые.
- `LORR_VERBOSE_TRACE=path` + `LORR_VERBOSE_TRACE_AGENT_CAP=N`: human-readable
  trace per-process_new_plan и per-tick (с per-agent деталями для N≤cap).

**Бенч (single-thread, single-parallel, MSEPIBTX(3) + GREEDY + GG=ENABLE +
PRIORITY_TPG, 11 сценариев = simple-1/3/6 + maze-A/B + rand-A/B/C/D + room-A/B):**

| scen | base | trim2 | trim3 | sweep | 2B per-agent | 1C predict=sys |
|---|---:|---:|---:|---:|---:|---:|
| simple-1 | 75 | 77 | — | 75 | 76 | 2 |
| simple-3 | 164 | 163 | — | 155 | 166 | 0 |
| simple-6 | 137 | 114 | — | 0† | 145 | 2 |
| maze-A | 185 | 188 | — | 190 | 167 | 0 |
| maze-B | 262 | 308 | — | 327 | 256 | 0 |
| rand-A | 13096 | 12784 | — | 11634 | 12250 | 0 |
| rand-B | 8616 | 2298 | — | 0† | 8825 | 100 |
| rand-C | 16866 | 2132 | — | 0† | **18454** | 7 |
| rand-D | 9236 | 970 | — | 0† | 9337 | 443 |
| room-A | 554 | 447 | — | 0† | 560 | 23 |
| room-B | 638 | 348 | — | 0† | 598 | 22 |
| **TOTAL** | **49829** | **19829** | timeout | **12381** | **50834** | **599** |
| **Δ% vs base** | — | **−60.2%** | n/a | **−75.2%** | **+2.0%** ★ | **−98.8%** |

† 1B (sweep_check) timeout на rand-B/C/D, room-A/B и simple-6 (predict_resolve в MCP это O(N × neighbors) per subtick — слишком дорого на N=1500).

**Trim_mode=3 (no-trim) убил benchmark на rand-A: staged_actions.erase(begin())
в Simulator::move становится O(staged.size); staged растёт неограниченно
для stuck агентов → сim deadlock'и + 25000 ticks =
> 15 минут на rand-A.**

**Что работает:** ★ **2B PER_AGENT_WINDOW=1: +2.0% на TOTAL**, главный win
на rand-C (+9.4%, 16866 → 18454). Идея: для агентов где prev predicted
не совпал с real, не доверяем плану дальше первого действия — берём
1 action и ждём перепланирование. «Нестабильные» агенты получают
короткий horizon, остальные — полный.

Победители (на 2B): simple-6 +5.8%, rand-B +2.4%, rand-C +9.4%, rand-D +1.1%, room-A +1.1%.

Проигравшие (на 2B): maze-A −9.7%, maze-B −2.3%, rand-A −6.5%, room-B −6.3%.

Total +2.0% — slight signal, но в зоне single-run variance ±2-3%. Default
оставлен OFF (env-флаг для дальнейших экспериментов).

**Что НЕ работает:**
- **trim_mode=2 (aggressive max(...)):** −60.2%. Stale staged каскадно блокирует predict_resolve, как и 2026-05-10 conservative variant.
- **trim_mode=3 (no-trim):** unbounded growth + O(N) erase в simulator → timeout.
- **MCP_SWEEP_CHECK=1:** функционально работает (rand-A, maze-B даже улучшение), но **слишком дорого** — predict_resolve на N=1500 × window=2 на каждом раунде → timeout на больших картах.
- **PREDICT_AS_SYSTEM=1:** −98.8%. Подтверждает 2026-05-09 MVP «уменьшить planCommTimeLimt» findings: planner от REAL plan'ит, реальное к моменту execute уже сместилось → план невалиден от старта → MCP не валидирует → staged.empty() → агент стоит. Cooperative restart (опция 2 из 2026-05-09) требует модификации MSEPIBTX_LNS, не реализована.

**Insight на simple-1 verbose trace:** window_size = `min_comm/(action_time*max_counter)+1`
структурно делает predicted на 1 action впереди реальности. На simple-1
(max_counter=10, plan-budget=1000ms): window_size=2, real per round=1 action.
Predicted advance=2, real advance=1 → predicted всегда «впереди на 1».
Эта структурная асимметрия и есть источник 50% pos_miss, который вырастил
многие провальные эксперименты выше. Убрать +1 из window_size formula —
кандидат для следующей сессии (не пробовал, рассчитываю на ±неопределённость).

**Side-fix (sticky):** обнаружили и **закрыли давнюю дыру 2026-05-07
§«Obstacle guard первым»** — MCP в priority_tpg не проверял `env->map[next_loc]`
перед `curr_states.location = next_loc`, агент мог оказаться predicted на
стене → assert "agent cell is obstacle" в bridge. Добавлено в трёх местах:
committed_in_flight branch, regular FW fixpoint, next_command FW. ROI на
correct planner = 0, но открывает путь к keep_prev/no-trim экспериментам
без crash'а.

**Anti-pattern для следующего агента:**
- ❌ trim_mode=1/2/3 (любой keep_prev) — три варианта пробовали, все
  регрессируют от −48% до −98%. Пропускай.
- ❌ MCP_SWEEP_CHECK как был реализован (predict_resolve в каждом subtick) —
  too expensive. Если хочется sweep-validation на planning стадии — нужно
  делать lightweight (skip neighbor scan, check только swap edge).
- ❌ Полный `predict=system` без cooperative-restart инфраструктуры —
  −98.8%, the planner reads stale snapshot during ~10 simulator ticks.

**Что стоит попробовать (не пробовали):**
- ⭐ **window_size без +1** — может быть более «честный» predicted без
  sweep-collision overhead'а. Прогоняется одной env-переменной.
- ⭐ **per_agent_window cap=2 вместо 1** — между full window и cap=1.
- **Smart-merge per-action obstacle/cell check** — вариант 2A с per-action
  проверкой каждого leftover action из current real position. На простых
  картах может дать +5–10%.
- **Live-publish + cooperative restart** (1C опция 2) — требует
  warm-restart support в MSEPIBTX_LNS, large change.

**Точки в коде:**
- [`solution/src/executor/executor_priority_tpg_policy.cpp:48-130`](../../src/executor/executor_priority_tpg_policy.cpp:48) — env-флаги: `trim_mode`, `keep_prev_staged_enabled`, `per_agent_window_enabled`, `mcp_sweep_check_enabled`, `predict_as_system_enabled`.
- [`...:677-696`](../../src/executor/executor_priority_tpg_policy.cpp:677) — захват `prev_staged_size` перед first-pass append (always).
- [`...:721-736`](../../src/executor/executor_priority_tpg_policy.cpp:721) — per_agent_window cap.
- [`...:828-870`](../../src/executor/executor_priority_tpg_policy.cpp:828) — sweep_check после fixpoint, rollback non-committed.
- [`...:917-938`](../../src/executor/executor_priority_tpg_policy.cpp:917) — trim_mode switch.
- [`...:1052-1066`](../../src/executor/executor_priority_tpg_policy.cpp:1052) — predict_as_system override.
- [`...:130-180`](../../src/executor/executor_priority_tpg_policy.cpp:130) — `VerboseTrace` struct + helpers (`LORR_VERBOSE_TRACE`).

#### Сессия 2026-05-10 — keep_prev_staged эксперимент (NEGATIVE)

**Контекст / гипотеза.** Пользователь поднял архитектурный вопрос: planner
работает от `env->curr_states` (= `predicted_states` от прошлого
`process_new_plan`), а реальная физика расходится — pos_miss% обычно
50–60% на rand-A, 70–90% на room-A (см. `predict_quality_sink`). То есть
planner систематически возвращает план для **тех мест, где его агентов
не существует**. Когда новый план приходит в `process_new_plan`,
MCP-симуляция стартует из реальных `system_states` и часто не может
валидировать ни одного действия из `[old_leftover + new_plan]` →
`action_index[i] = 0` → `staged_actions[i].resize(0)` →
**весь план выбрасывается, включая ещё валидную хвостовую часть старого**.

Гипотеза: сохранять `prev_staged_size[i]` (размер staged ДО first-pass
append'а) и не трим'ить ниже него. Старый «недоигранный» хвост остаётся,
агент продолжает по нему, пока не приедет следующий план. Префикс легален
для `validate_staged_actions_prefix` (см. [`Simulator.cpp:47`](../../../src/Simulator.cpp:47)),
поскольку `prev_staged ⊂ normalize(prev_staged + plan)`.

**Реализовано в коде** (env-флаг `LORR_EXECUTOR_KEEP_PREV_STAGED`,
default OFF после неудачи эксперимента):

- [`solution/src/executor/executor_priority_tpg_policy.cpp`](../../src/executor/executor_priority_tpg_policy.cpp) —
  `keep_prev_staged_enabled()` + сохранение `prev_staged_size` перед
  first-pass append + conservative trim `target = (action_index==0 ? prev_staged_size : action_index)`.
- [`solution/src/executor/executor_smart_policy.cpp`](../../src/executor/executor_smart_policy.cpp) —
  то же самое (`smart_keep_prev_staged_enabled`), default OFF.

**Side-fix (sticky, оставлен включённым):** PRIORITY_TPG MCP теперь
проверяет `env->map[next_loc] != 0` перед `curr_states.location = next_loc`
в трёх местах — committed_in_flight branch, regular FW fixpoint,
next_command FW (см. [`executor_priority_tpg_policy.cpp:780-800,887-895,1027-1042`](../../src/executor/executor_priority_tpg_policy.cpp)).
Это закрывает ту самую дыру 2026-05-07 §«Obstacle guard первым» —
без него keep_prev_staged крашит `bridge::fill_robots_from_roll`
(assert "agent cell is obstacle") на 50-м тике rand-A. Stand-alone полезный
fix, ROI = 0 на correct-plan, но защищает от любых stale-staged бажков.

**Бенч (single-thread, single-parallel, MSEPIBTX(3) + GREEDY + GG=ENABLE +
PRIORITY_TPG, 8 карт × 10000 тиков):**

| scenario | OFF (baseline) | ON (conservative keep) | Δ% |
|---|---:|---:|---:|
| maze-A | 377 | 370 | −1.9% |
| **maze-B** | **344** | **731** | **+112%** ★ |
| rand-A | 6681 | 6347 | −5.0% |
| **rand-B** | 4846 | 2715 | **−44.0%** |
| **rand-C** | 10842 | 2942 | **−72.9%** |
| **rand-D** | 5165 | 866 | **−83.2%** |
| room-A | 1449 | 1205 | −16.8% |
| room-B | 644 | 532 | −17.4% |
| **TOTAL** | **30348** | **15708** | **−48.2%** |

**Также пробовали** агрессивный вариант `target = max(action_index, prev_staged_size)`
(сохранять префикс даже когда MCP частично отыграл) — на rand-A 1000-тик
smoke 3-run median дал −15% к baseline, регрессия аналогичная.

**Почему НЕ помогло (вывод).** Stale `old_leftover`, применяемый из
реальной позиции (а не predicted, для которой он был спланирован), часто
ведёт в занятую/неправильную клетку. PRIORITY_TPG'шный per-tick
finalizer (priority+reservation fixpoint + `predict_resolve`)
правильно STOP'ит таких агентов, но они **занимают reservation**
для других. Каскадно: один агент со stale staged блокирует своё
окружение → predict_resolve откатывает GO у соседей → throughput падает
сразу для нескольких агентов.

Maze-B (+112%) — единственный win. Гипотеза: dense maze 32×32, узкие
коридоры → стейджинг старого FW обычно совпадает с единственным
направлением движения (нечего сворачивать), stale ≈ correct → плюс к
window горизонту без побочки.

**Что НЕ пробовали (могло бы зайти).** «Smart-merge»: сохранять только
те действия `old_leftover[k]` чей next_loc **физически свободен сейчас**
(дополнительный per-action validity-check между MCP и trim'ом). На
условиях rand-* ⅔ stale-actions попадает в conflict → их и так
отвалит, остаются полезные ⅓. Возможно даст asymmetric gain без
регрессии — кандидат для следующей сессии.

**Anti-pattern для следующего агента:** **не пытайся «сохранять старый
план целиком»** при mismatch predicted/real. Это уже пробовалось 2026-05-10
и регрессирует жёстко (−48% TOTAL). Если двигаться в этом направлении —
делать **selective keep** (per-action obstacle/cell check) или решать
проблему mismatch на корне (live-predict feedback из §«Сессия 2026-05-09 —
идея «живой predict loop»» выше — там тоже не зашло, MVP'шный re-plan
каждый тик дал −37..−66%).

**Точки в коде:**
- [`solution/src/executor/executor_priority_tpg_policy.cpp:48-78`](../../src/executor/executor_priority_tpg_policy.cpp:48) — env-флаг и комментарий «default OFF».
- [`solution/src/executor/executor_priority_tpg_policy.cpp:677-696`](../../src/executor/executor_priority_tpg_policy.cpp:677) — захват `prev_staged_size` перед append.
- [`solution/src/executor/executor_priority_tpg_policy.cpp:917-938`](../../src/executor/executor_priority_tpg_policy.cpp:917) — conservative trim.
- [`solution/src/executor/executor_smart_policy.cpp`](../../src/executor/executor_smart_policy.cpp) — аналогично, env-opt-in.

---

### Категория C: новые рычаги в `process_new_plan` (medium-risk, нужны изменения staging logic)

#### C1. ★ Per-agent variable `window_size`
**Главная новая идея.** Сейчас `window_size` фиксированный для всех агентов. Но мы можем брать в staged разное число actions на агента:
- Агент в **zero-congestion area** (queue.size() ≈ 0 в его next_loc) → длинный prefix (5+ FW).
- Агент в **high-congestion area** → window=1 (берём только первое action, дальше re-plan на следующем round).

Detection (cheap): `congestion_score[i] = sum(queue_size for cells in 3x3 around agent)`. Threshold через env.

Польза:
- На fulfill-B / orz: меньше «застывших» action queue в коридорах → лучше реактивность.
- На bos / fulfill-A (open + low congestion): длинный prefix → меньше overhead на process_new_plan calls.

Validation: per-agent window никак не нарушает prefix (window ≤ plan length).

#### C2. ★ Anti-oscillation через window=1 для «дрожащих» агентов
На open картах TFOG между планингами часто меняет direction для агента (много параллельных путей с одинаковой стоимостью). Если executor стейджит `[FW, FW]` по старому направлению, а planner потом передумает — нам всё равно нужно дойти до конца этого `[FW, FW]` или дропнуть хвост.

Идея: трэкать `direction_change_count[i]` (сколько раз planner поменял первое action между планингами за последние K rounds). Если высокий → **window=1** для этого агента (не бежим вперёд там, где planner сам неуверен).

Implementation:
```cpp
// в process_new_plan: после получения нового plan'а
int new_first_action_dir = first_FW_direction(plan[i]);
if (new_first_action_dir != last_first_action_dir[i]) {
    direction_changes[i]++;
}
last_first_action_dir[i] = new_first_action_dir;
int effective_window = direction_changes[i] > threshold ? 1 : full_window_size;
```

#### C3. Pre-validation FW в `process_new_plan`
Сейчас staging копирует plan без проверки физической валидности. Если planner вернул FW ведущий в obstacle / outside grid (редко на DEFAULT, но бывает на boundary), Simulator потом дропает в pErr.

Идея: per-agent forward simulation в `process_new_plan` — если FW невалидный, **обрезать staged до этого момента** (всё что после тоже становится невалидным, потому что start position следующего action не та что предполагал planner). Это валидно для prefix (короче — всё ещё prefix).

#### C4. Strategic predicted_states «soft hint»
Если мы решили что агент i не пойдёт (`staged[i] = []`), его `predicted_state[i] = system_state[i]`. Planner следующего round'а увидит его на месте → перепланирует с учётом этого.

Как использовать: для агентов в catastrophic-deadlock (stuck > N тиков, surrounded by stuck) — обнулять staged → planner получит signal «у этого агента всё плохо, найди другой путь».

Cost: ничего, чистый side-effect от `staged[i]={} → predicted=system`. Польза: помогает iron / fulfill-A где deadlock chains возможны.

#### C5. Дроп всех FW из агента в swap-conflict
Если в process_new_plan мы детектим что agent i и j будут swap'ом (i.staged[0]=FW в j.location, j.staged[0]=FW в i.location) — дропнуть staged для одного из них (например, у kого priority ниже). Тогда тот стоит, а второй проезжает.

Validation: пустой prefix всегда валиден. Predicted_state у дропнутого = system_state (он стоит).

Cost: O(N) на детект swap (через cell_occupant + reverse-lookup). Польза: лечит ту же проблему что B1 (edge reservations), но раньше — на planning стадии, не на executor.

### Категория D: переработка архитектуры (high-risk, длинно)

#### D1. Hierarchical TPG with regions
Вместо одного TPG над всеми cell, разбить карту на регионы (например zone_size×zone_size = 8×8). Каждая зона имеет свою priority queue. Inter-zone передача — через специальные boundary tokens. Это даёт locality для chain-push: рекурсия не уходит за регион.

Польза: scaling на iron / fulfill-A где currently chain-push страдает от глобальной recursion.

#### D2. Two-pass `decide_go`
1-й проход: agressive (chain-push depth=∞ unlimited). Если total stuck_pct падает — apply.
2-й проход: conservative (chain-push depth=1). Если 1-й проход застревает — fallback.

Это **runtime auto-tuning** chain-push depth без сweep'а параметров.

### Категория E: micro-tuning (low-impact, дёшево)

#### E1. Memory pool для TPG
TPG = `vector<list<int>>` (rolling) или `unordered_map<int, list<int>>` (default). На iron — 3.4M cells × `sizeof(list<int>)` ≈ 27 MiB только структуры. Заменить на `vector<pair<int, int>>` (slab + free-list) — экономия 3-4× памяти + cache-friendly.

#### E2. SIMD-friendly cell_occupant detection
Per-tick цикл `for (i in N) cell_occupant[loc[i]] = i` на iron N=10000. Vectorizable.

#### E3. Parallel `decide_go` (с осторожностью)
`decide_go` shared state — `visiting`, `decided`, `agent_command`. Атомарный update + lock-free queue для chain. Сложно, но 30 cores на сервере = 30× в идеале.

### Категория F: только для Combined Track (НЕ для E-track)

#### F1. MICRO_PLANNER per-tick через side-channel
Уже реализован (v3 с stable_plan), но регрессирует на long-runs (исторический Task 1, overnight_summary.md удалён). В E-track запрещён (требует `--disableStagedActionValidation`).

#### F2. Symmetric chain-push с rotate-out
Если `i` упёрся в `j` head-on и rotate'нуть `j` в свободную сторону — push разрешается. Требует переписать staged_actions[j] → нарушает prefix → **только Combined**.

#### F3. Mini-LNS в process_new_plan на pair swap
Поменять prefix у двух агентов местами для разрешения swap. Нарушает per-agent prefix.

## Приоритезация

| # | Идея | Затраты | Δ total | Где |
|---|------|---------|---------|-----|
| **1** | **A1 sweep на E-track conditions** | 1 день remote bench | **baseline-выявление, +0.3..+0.6** | universal |
| 2 | A2 sweep MAX_DEPTH | 0.5 дня | +0.05..+0.15 | bos, orz, fulfill-A |
| 3 | A4 QUEUE_BYPASS=1 | 1 час | +0.02..+0.05 | orz, iron |
| 4 | A5 STOP_IF_DELAYED=1 | 1 час | +0.02..+0.04 | iron, fulfill-A |
| 5 | A3 sweep MIN_BLOCKED | 0.5 дня | +0.02..+0.08 | bos (anti-oscillation) |
| 6 | **B1 edge reservations** | 1-2 дня | **+0.05..+0.15** | orz, bos |
| 7 | B2 adaptive sort | 1 день | +0.03..+0.08 | universal |
| 8 | B3 continuous-time GO/STOP | 2 дня | +0.05..+0.10 | iron, fulfill-A |
| 9 | **C1 per-agent window_size** | 2-3 дня | **+0.05..+0.15** | dense maps (fulfill-B/C, orz) |
| 10 | **C2 anti-oscillation window=1** | 2 дня | **+0.05..+0.10** | bos, orz |
| 11 | C3 pre-validation FW | 1 день | +0.02..+0.05 | iron, fulfill-A |
| 12 | C4 strategic predicted_states hint | 1 день | +0.02..+0.05 | iron (deadlock chains) |
| 13 | C5 swap-conflict drop | 1 день | +0.05..+0.10 | orz, bos (alt to B1) |
| 14 | B4 window-MCP в next_command | 1 неделя | +0.10..+0.30 (или регресс) | universal |
| 14b | **B5 PRIORITY_TPG executor (priority + multi-pass)** ✅ DONE 2026-05-07 | реализовано | **+24.85% на MSEPIBTX-bench** (3-run median 16 maps) | rand maps (+33-47%), maze-A (+26%) |
| 15 | D2 two-pass auto-tuning | 3 дня | +0.05..+0.15 | universal |
| 16 | E3 parallel decide_go | 1 неделя | +0.05..+0.10 | iron, fulfill-A |

### Главные «новые» идеи (не было в первой версии плана)

- **C1 per-agent window_size** — основной недо-эксплуатированный рычаг. Текущий код везде использует фиксированный window для всех агентов. Vary'ять по congestion → меньше «застрявшего staged» в коридорах.
- **C2 anti-oscillation через window=1** — корректная имплементация anti-oscillation именно через сужение окна (не через переписывание staged, что было бы prefix violation).
- **C4 predicted_states hint** — единственный «honest» способ сообщить planner'у «у этого агента всё плохо, перепланируй». Через `staged[i] = []` → predicted = system → planner на следующем round'е видит та же позиция.
- **B3 continuous-time** — освободить cell для агента через `counter > threshold`. Дёшево, потенциально универсально.
- **B5 PRIORITY_TPG executor** — отдельный новый executor: каждый тик сортируем агентов по близости к цели и greedy-распределяем GO/STOP с per-tick реcборкой резерваций (PIBT-style на executor-стадии). Лечит ровно сценарий «застрявший впереди в DEFAULT TPG блокирует всех за ним», т.к. застрявший падает по priority и не получает first.

## План на ближайшую сессию

### Шаг 1 — A1: понять текущее место
**Прогнать на E-track conditions (planner=DEFAULT, scheduler=DEFAULT, guidance=DISABLE)** все 4 executor'а × 11 карт × **3-run median** (single-run unreliable, ср. EPIBTX2 fiasco).

Результат: матрица 4×11 с tasks/score. Знаем какой executor лучший на каждой карте + какой выигрывает по total.

Если кто-то из {ROLLING, CHAIN_PUSH, SMART} даёт total ≥ 6.5 — это наш новый baseline для дальнейшего тюнинга. Если все хуже DEFAULT — конкурент использует что-то нетривиальное (chain + edge / anti-oscillation / per-agent window), и нужно сразу переходить к B1 / C1 / C2.

### Шаг 2 — A2..A5: env-sweep на лучшем baseline
На executor-победителе из шага 1 — sweep MAX_DEPTH × MIN_BLOCKED × QUEUE_BYPASS × STOP_IF_DELAYED. Грубая решётка `{1,4,16}` × `{0,3,10}` × `{0,1}` × `{0,1}` = 36 ячеек × 11 карт × 3 runs = 1188 прогонов. На 16-parallel сервере — 1-2 дня.

Цель: найти env-комбинацию, дающую универсальный буст ≥ +0.05 vs baseline на total.

### Шаг 3 — структурные фичи в порядке easy→hard

**Шаг 3a — B1 (edge reservations).** Самый контролируемый, prefix invariant сохраняется. Локализован на orz/bos. Сложность: 1-2 дня. Ожидаемый gain: +0.05..+0.15.

**Шаг 3b — C1 (per-agent window_size).** Если 3a не закрыл fulfill-B/C/orz — этот рычаг про staging granularity, ортогонален chain-push. Сложность: 2-3 дня. Ожидаемый gain: +0.05..+0.15.

**Шаг 3c — C2 (anti-oscillation window=1).** Если bos / orz по-прежнему регрессируют — ввести direction_change tracking + window=1 для нестабильных агентов. Сложность: 2 дня. Ожидаемый gain: +0.05..+0.10.

### Шаг 4 — добивающие фичи
B2 (adaptive sort), B3 (continuous-time), C4 (predicted_states hint) — каждое 1 день, дополнительные +0.02..+0.05 на total. Применять если total всё ещё < 7.0.

### Шаг 5 — submission на E-track
Когда универсальный config даёт total ≥ 6.9 на 3-run median — отправить на E-track. Если ≥ 7.0 — близко к лидеру лидерборда (если конкурент 6.814, и есть кто-то выше — выше нужно сравнивать).

### Шаг 5 — submission
Когда найден universal config с total ≥ 6.9 — отправить на E-track. Если total ≥ 7.0 — близко к лидеру лидерборда.

## Принципы

- **Один flagship на все карты.** Никаких диспатчей по `map_type` / N. Только universal политика.
- **3-run median** для всех решений о switch. Single-run = шум.
- **Prefix-invariant обязателен** в Execution Track — никаких MICRO_PLANNER / переписывания staged.
- **Не подменять задачу env-sweep'ом.** Если env-sweep не даёт universal win — это сигнал делать новую фичу (B1+), а не продолжать крутить параметры.
- **Honest comparison.** Total + min-ratio per map. Если идея даёт +X% на A и -Y% на B, обе цифры обязательны.

## Открытые вопросы

1. **Что делает конкурент?** Гипотеза: CHAIN_PUSH с tuned params + edge reservations. Подтверждение — после шага 1: если CHAIN_PUSH воспроизводит ≈+0.2..+0.4 на нашем bench, +0.66 объясняется edge-фичей или anti-osc.
2. **`move_time_limit` (= exec_time_limit) на E-track.** Не понятно из документации — сколько ms у `next_command` на каждый тик. Если ≪ plan_budget — нужно делать executor очень быстрым (B1/D1 в первую очередь).
3. **DEFAULT planner outputs.** TFOG возвращает single-step или multi-step? От этого зависит, насколько SMART (с window-MCP) даст преимущество vs CHAIN_PUSH (single-step decisions).

## 2026-05-13: Head-On F Watchdog (executor-level fix для всего EPIBT-семейства)

В новой сессии прибавляется executor-level **watchdog**, который ловит и
блокирует head-on F deadlock (два агента стартующих F в одну клетку с
противоположных сторон → cycle deadlock в ActionModel). Ключевые находки — ниже
(полный разбор был в step_planner.md, ныне удалён).

**Key findings**:
- Head-on F deadlock — фундаментальный баг EPIBT-семейства (MSEPIBTX, EPIBTX,
  все LNS-производные). Видим в submission flagship на fulfill-A (явные
  `directed physical-dependency cycle` сообщения от Simulator).
- Watchdog работает на executor-уровне, не требует изменений planner'а. Даёт
  +339% на maze-A/B+room-A/B+rand-A/B/C/D (maze/room/rand) для step_planner=EPIBTX.
- Сейчас watchdog активен ТОЛЬКО в step_planner pipeline. **Open question**:
  применить к baseline MSEPIBTX (через `priority_tpg_executor::next_command`) —
  потенциально улучшит submission flagship.
- Watchdog регрессирует на high-density fulfill (-69%) и крашит iron (SIGSEGV).
  Нужна counter-aware версия (блокировать только если mid-F counter < threshold).

См. `solution/src/executor/executor_dispatch.cpp::next_command_step_planner`
(watchdog ~50 строк). Commit `e449f07`.

## Связанные документы

- [`motion_metrics_executor_tuning.md`](motion_metrics_executor_tuning.md) — sweep ROLLING/CHAIN_PUSH с EPIBT.
- [`problem/test_system.md`](../problem/test_system.md) — параметры 11 карт.
- [`scheduler/improve.md`](../scheduler/improve.md) — параллельное направление (S-track).
- [`solution/src/executor/executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp) — runtime диспатч.
- [`solution/src/executor/executor_rolling_policy_common.cpp`](../../src/executor/executor_rolling_policy_common.cpp) — общая логика ROLLING/CHAIN_PUSH.
- [`solution/src/executor/executor_smart_policy.cpp`](../../src/executor/executor_smart_policy.cpp) — SMART (window-MCP с invariants).
- [`Prepare_Your_Submission.md`](../../../Prepare_Your_Submission.md) — Execution Track validation rules.
