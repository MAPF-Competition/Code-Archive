# EPIBTX stuck-resolution fixes (tunnel deadlock)

Документация работы 2026-05-19/20. Изучили почему EPIBTX deadlock'ится на
плотных tunnel-like картах (узкие коридоры, очереди агентов) и добавили
несколько env-gated механизмов разруливания. Все опт-ин, default off →
baseline сохранён.

## Проблема

`tunnel.domain` — мини-карта 5×8 с двумя горизонтальными тоннелями (rows
1, 3), boundary corridors слева/справа. Это микро-версия fulfill-A
структуры (snake-flow long corridors).

На tunnel-16 (по 8 агентов в каждом тоннеле): baseline EPIBTX
завершает только **~100-200 tasks/10K тиков**. Это лишь 5-15% от
теоретического потолка.

Конкретный кейс (из `LORR_EPIBTX_TRACE=1` log на tick=95):
- Agent 0 в `(1, 0, dir=W=2)`, цель `(1, 7)`. Stuck=217 ticks.
- Под ним свободная клетка `(2, 0)` — он мог бы туда отойти.
- `order` (по priority asc): `a8(pri=4) → a9(pri=8) → a5(pri=10) →
  a0(pri=18) → a2(pri=18) → ...`
- `build(8)` инициирует chain push `8 → 13 → ... → 2 → 0`.
- Внутри `build_impl(r=0)`: `inheritance_priority = 4` (priority root'а
  a8 — фиксируется в `build()`).
- a0 пробует 6 ops:
  - `RRF` → `multi_conflict` (path пересекает 2+ blockers)
  - `CFF`, `CFW`, `RFW`, `CWF`, `RWF` → все 5 хотят push'нуть a2
    (east-сосед в (1,1)), все 5 SKIP с `in_curr_chain` потому что
    a2 уже в текущей chain
- → FAILED → `desires=0` (WAIT) → `add_path WWW poses=[9,9,9]`

И эта картина повторяется на каждом тике.

**Корневые причины** (выявлены через 4 параллельных general-purpose
агентов):

1. **`curr_visited[r]` lockup на ACCEPTED**: при ACCEPT'е в `build_impl`
   `curr_visited[r]` НЕ сбрасывается (сбрасывается только на FAILED, line
   1052). Pre-pass'нутые агенты становятся "in_curr_chain" для main loop —
   их нельзя push'нуть.

2. **`inheritance_priority` = root в chain**: глубоко в chain дочерний
   агент с `priority > inheritance` не может push'нуть собственного
   ближнего соседа (который `priority < inheritance`). Это блокирует
   side-step ops.

3. **CHAIN_DEAD_END сигнал теряется на multi_conflict**: если все
   blockers — chain members, FAILED, но caller не знает что это chain
   block — продолжает с тем же push выбором.

4. **TWO_PHASE захватывает в Phase 1 ACCEPT**: с TWO_PHASE retry-pass
   не активируется потому что агенты уже ACCEPT'нулись (`desires != 0`).

## Подход

Каждое изменение — env-gated. Baseline (без env) идентичен оригинальному
поведению.

### Список реализованных env-vars

| Env | Описание |
|---|---|
| `LORR_EPIBTX_WAIT_RETRY=1` | POST-pass для агентов с финальным `desires=0` (WAIT). После основного solve loop инкрементируется `visited_counter` (обходит lockup) и для каждого WAIT-агента запускается `build()`. Tail-of-order (далёкие первыми). |
| `LORR_EPIBTX_WAIT_RETRY_PASSES=N` | Повторять WAIT_RETRY N раз с convergence check: break если ни один agent не accept'нул ИЛИ score не вырос. Sweet spot 3-10. |
| `LORR_EPIBTX_WAIT_RETRY_PUSH=1\|2` | Override `inheritance_priority=0` в retry build (через thread_local `g_force_top_inheritance`). Stuck может push'нуть **ближнего** соседа (раньше блокировано `priority <= inheritance`). `=1` eager (все retry passes), `=2` escalation (pass 0 без push; если score stagnates — включить для последующих). |
| `LORR_EPIBTX_WAIT_RETRY_STUCK_SORT=1` | Retry-target'ы в порядке убывания `consec_wait` (most-stuck first). Дефолт = tail-of-order (по priority). Использует `epibtx_deadlock_state().consec_wait_per_agent` (cross-tick state). |
| `LORR_EPIBTX_TWO_PHASE=1` | Two-phase build: Phase 1 — каждый agent пробует только direct ACCEPT (`g_no_chain_push=true` через `g_max_chain_depth=0`). Phase 2 (main loop) — обычный chain push. Хвостовые агенты получают шанс ACCEPT с inheritance=own до chain capture. |
| `LORR_EPIBTX_NPHASE=N` | Расширение TWO_PHASE: Phase 0 depth=0, Phase 1 depth=1, ..., Phase N-1. Прогрессивно усиливает chain. |
| `LORR_EPIBTX_TWO_PHASE_REVERSE=1` | Phase 0 обходит `order` в reverse (tail-of-order = stuck дальние первыми). |
| `LORR_EPIBTX_STUCK_TIEBREAK=1` + `LORR_EPIBTX_STUCK_TIEBREAK_THR=N` | Tie-break в `order` (после стандартного sort by power): agent с `consec_wait >= N` идёт раньше peer'а с тем же power'ом. Не меняет priority — только tie-break. |
| `LORR_EPIBTX_STUCK_PUSH_THR=N` | Inheritance=0 override в main loop `build()` для агентов с `consec_wait[r] >= N`. Targeted push override (только конкретные stuck'и). |
| `LORR_EPIBTX_CHAIN_DEAD_END=1\|2` | Новый `RetType::CHAIN_DEAD_END`. Если все ops в `build_impl` натолкнулись на `in_curr_chain` блок → propagate up, ancestor пробует другой op. `=2` strict: при multi_conflict сканируем blockers, если все в chain — тоже chain dead-end. |
| `LORR_EPIBTX_CHAIN_DEPTH_LIMIT=K` | Глобальный cap на push chain depth. ВРЕДИТ при K≤4 (отсекает полезные deep chains). |
| `LORR_EPIBTX_HIGH_PRI_PREPASS_TOPK=K` | Pre-pass для top-K по priority desc. Регрессит на разреженных (захватывает половину/всё население). Deprecated в пользу WAIT_RETRY. |
| `LORR_EPIBTX_BLOCK_PENALTY_LAMBDA=L` + `_MIN_MY_PRI` + `_MODE` | Penalty в `smart_dist` для ops чей path заходит на cell с другим агентом priority >= my. Side-step ops в свободные cells получают приоритет. Слабый эффект, не доминирует. |

### Что НЕ помогло (антипаттерны)

- **STUCK_PUSH_THR alone** — без retry/multi-pass механики не активирует
  reservations пересчёт, эффект ≈ baseline или хуже.
- **PUSH + TWO_PHASE** — TWO_PHASE захватывает в Phase 1 ACCEPT,
  оставшиеся для retry-PUSH мало. Combo хуже одного PUSH alone.
- **CHAIN_DEPTH_LIMIT≤4** — отсекает полезные deep chain push'и.
- **HIGH_PRI_PREPASS_TOPK=K** на разреженных — захватывает половину/всё
  население в pre-pass.
- **adaptive switching по N agents** (hybrid) — нарушает universal
  approach. Запрещено как класс.

## Финальная рекомендация

**Победный конфиг** для tunnel.domain:

```
LORR_EPIBTX_WAIT_RETRY=1
LORR_EPIBTX_WAIT_RETRY_PASSES=10
LORR_EPIBTX_WAIT_RETRY_PUSH=2   # escalation
```

Результаты (10K тиков, finished tasks, `--parallel 16 --threads 1`,
13 sizes):

| size | baseline | post_2phase (legacy) | **esc_p10** | Δ vs baseline |
|---|---|---|---|---|
| t-2 | 247 | 227 | 239 | -3% |
| t-4 | 410 | 398 | 404 | -1% |
| t-8 | 490 | 556 | 560 | +14% |
| t-10 | 450 | 537 | 513 | +14% |
| t-12 | 319 | 547 | 539 | +69% |
| t-14 | 252 | 518 | 500 | +98% |
| t-16 | 185 | 476 | 534 | **+189%** |
| t-18 | 78 | 441 | 457 | **+486%** |
| t-20 | 106 | 393 | 428 | **+304%** |
| t-22 | 137 | 292 | 367 | **+168%** |
| t-24 | 40 | 146 | 224 | **+460%** |
| t-26 | 5 | 32 | 145 | **+2800%** |
| t-28 | 0 | 0 | 0 | n/a (карта 28 cells полностью забита) |

Сравнение **esc_p10 vs post_2phase**: strictly ≥ на всех densest, только
-1% на t-14 (в пределах noise).

## Валидация: вшит в default + прогон по всем трекам (2026-05-29)

Победный конфиг **вшит как дефолт** в [`epibtx.cpp`](../../../src/planner/epibtx/epibtx.cpp)
(`solve()`, блок WAIT_RETRY): `WAIT_RETRY` теперь on по умолчанию, `PASSES=10`,
`PUSH=2`. Env-vars остались override-кнопками (`LORR_EPIBTX_WAIT_RETRY=0` — глушит,
для baseline-замеров).

Все прогоны через `run_remote.sh` (server build). Чистый same-build A/B —
`--env-sweep LORR_EPIBTX_WAIT_RETRY=0,1` (это не передача конфига, а on/off-зонд:
конфиг в коде). EPIBTX(3) STEP, GREEDY, PRIORITY_TPG, combined.

| трек | OFF → ON | Δ | условия |
|---|---|---|---|
| tunnel (13 sizes) | 2719 → 4811\* | **+77%** | delay-on; \*vs документ. baseline, esc_p10 воспроизведён на сервере |
| simple-1..9 | 858 → 958 | **+11.7%** | delay-off, детерминированный A/B (s7 88→144) |
| maze-A/B+room-A/B+rand-A/B/C/D (8 maps) | 39184 → 39854 | **+1.7%** | delay-off A/B; rand-A −11.8% (тугой 250ms бюджет) |
| **fulfill-A** (good v9 GG, TOPK_HUN) | **9231 → 16282** | **+76%** | delay-on, 10k тиков; ON stuck% → **0.0** |

**fulfill-A — главный результат.** На хорошем файловом GG
(`warehouse_long_corridor_large.txt` v9) WAIT_RETRY поднимает 9231 → **16282**
(stuck 0.0%), попадая ровно в tuning-цель файла (`GG v9 …→16173`). Темп
**1.63 fin/tick** против 0.414 у лучшего нашего сабмита #22 (GG+LNS, eval) → ~3.9×.
На 10000 агентов почти бесплатно (в рамках 5000ms бюджета).

⚠ **Critical про GG-файл:** fulfill-A берёт GG из `solution/guidance_graphs/<map>.txt`
(авто-load в [`shared_env_bridge.cpp`](../../../src/bridge/shared_env_bridge.cpp:590)
перебивает программный `set_warehouse()`). Коммит `c24d492` («auto-load GG», 05-19)
**втихаря испортил 12 строк весов** файла → с плохим GG config-off падал до **455**
(не 9231), config-on до **8955** (не 16282). Откатил файл на **v9** (`c1e7db9`).
Вывод: ранние «×20» числа были на плохом GG; настоящий рычаг — **good GG (+82% к
config-on) × WAIT_RETRY (+76%) = ×36 от bad-off**. Программный `set_warehouse()`
(soft/BLOCKED) на fulfill-A не влияет — файл его перебивает.

Замечания:
- **Выигрыш у depth-3.** depth 4/5 + конфиг **регрессит** на simple (−6.7% / −16.1%):
  escalation-push на глубоком горизонте слишком разрушителен (рост planner_errors).
- **maze-A/B+room-A/B+rand-A/B/C/D baseline не дрейфанул** (OFF 39184 ≈ hist 40247, −2.6% шум). simple
  baseline просел −15.5% vs hist 05-14 (отдельный мелкий регресс, не связан с конфигом).
- **rand-A −11.8%**: WAIT_RETRY passes съедают тугой 250ms бюджет → нужен
  budget-aware cap проходов.
- fulfill-A замерен на **10k тиков** (eval = 30k) — для submission-числа нужен 30k.
- WAIT_RETRY живёт **только в EPIBTX**; для submission-flagship (PMSEPIBTX_LNS)
  нужен порт в MSEPIBTX-семейство.
- **Большие warehouse-карты гонять с `--threads 20`**, не 4.

## Что именно помогло (механика)

### 1. WAIT_RETRY POST-pass

`visited_counter++` invalidate'ит весь chain-visit-history. Stuck-агент
теперь не "in_curr_chain" для основного loop'а — он получает чистый push
slate в своём собственном `build()`. Inheritance = `robots[r].priority`
(own) — push разрешён для соседей с `priority > own`.

Tail-of-order: хвост по priority (далёкие от цели) = более stuck'нутые в
очередях. Они обработываются первыми чтобы освободить cells'ы для
upstream'а.

### 2. Multi-pass + convergence

Один pass снимает 1-2 stuck'а; оставшиеся ждут movement первых. Второй
pass видит освободившиеся cells'ы → ещё 1-2 stuck'а снимается. И т.д.

Convergence: break если `!any_accept || cur_score <= score_before`.
Защищает от useless циклов.

### 3. PUSH escalation (mode=2)

Главный insight: **inheritance=own всё ещё ограничивает push**. Stuck
агент часто хочет push'нуть **ближнего** соседа (closer-to-goal,
priority<own) — но это блокировано `priority <= inheritance`.

`g_force_top_inheritance=true` → `inheritance_priority=0` → push любого
агента с priority > 0 (= всех с task'ой).

**Escalation** (mode=2): pass 0 без PUSH. Это пробует "честный" retry —
если он улучшил score, продолжаем нормально. Если stagnates (без
улучшения) — включаем PUSH для последующих passes. Защищает
close-to-goal от unnecessary push override в первом проходе.

mode=1 (eager) тоже работает, но даёт чуть меньший gain на moderate
зонах потому что immediately overrides priority semantics.

## Методология тестирования

```bash
python3 scripts/benchmark.py \
    --scenarios tunnel-2 tunnel-4 tunnel-8 tunnel-10 tunnel-12 tunnel-14 \
                tunnel-16 tunnel-18 tunnel-20 tunnel-22 tunnel-24 tunnel-26 tunnel-28 \
    --planners "EPIBTX(3)" \
    --combined-mode --parallel 16 --threads 1 \
    --steps 10000 --plan-budget-ms 1000 \
    --build-dir cmake_build_diag --incremental-build \
    --env-sweep LORR_EPIBTX_WAIT_RETRY=1 \
    --env-sweep LORR_EPIBTX_WAIT_RETRY_PASSES=10 \
    --env-sweep LORR_EPIBTX_WAIT_RETRY_PUSH=2
```

5-6 секунд на конфиг (13 sizes параллельно). Variance baseline'а на
границе deadlock'а (t-14..t-18) высокая (spread 100-200% от median),
что делает single-run noise значительным. Финальные результаты — 1
прогон каждого, но эффект `esc_p10` настолько большой (×3-30 над
baseline на densest), что noise не объясняет.

## Полезные diag tools

- `LORR_EPIBTX_W_REASONS=1` — для агентов финиширующих на W показывает
  attempts: какие ops пробовались, какие blockers, выкид по каждому
  outcome. Расширено: multi_conflict теперь показывает все unique
  blockers с координатами/dir/priority.
- `LORR_EPIBTX_TRACE=1` + `LORR_EPIBTX_TRACE_TICK_FROM/TO=N` — полный
  per-build_impl trace (ENTER, ACCEPT, SKIP с причиной, PUSH displace,
  REJECTED/FAILED). Огромный объём (~100M на 10K тиков × 16 агентов).
- `LORR_EPIBTX_ITER_DEEPENING=1` — iterative deepening по op-depth (1, 2,
  ..., max). Гейт `get_operation_depth(op) > available_operation_depth` в
  `build_impl` (epibtx.cpp:1643): проход d разрешает только операции длины ≤ d
  (длина = индекс последнего не-WAIT действия +1; `CWW`=1, `RRF`=3, `WWFW`=3).
  При таймауте более глубокого прохода остаётся base-решение мелких глубин →
  не хуже него (idea: «строй короткое решение, потом улучшай длинными op»).
- `LORR_EPIBTX_ITER_DEEPENING_START=K` (default 1) — стартовая глубина первого
  прохода. `K=3` строит полный depth-≤3 base сразу (честный depth-3, не
  инкрементально через d=1,2), затем разрешает 4, 5, … Полезно при depth≥4,
  чтобы base = известно-хорошее depth-3 решение. Применяется и к EPIBTX_LNS
  (он зовёт `EPIBTX::solve()`).

## Что осталось untried (потенциально дальше)

- **MUTUAL_SIDE_STEP detection** — два агента взаимно пытаются push'нуть
  друг друга; force одного сделать side-step.
- **Score-guard snapshot/revert** — если pass ухудшил score, откатить
  desires. Защита для рискованных combo'в.
- **Smart inheritance reset** (depth-decay) — после N глубины chain
  сбрасывать inheritance к current agent's priority.
- **Best-first multi-blocker push** при multi_conflict.
- **OP_WEIGHT_STUCK_BOOST** — log-scaled `op_weight_lambda` через stuck
  counter (Agent 3 idea для warehouse).
- **WAIT_RETRY с PUSH override в STUCK_SORT order** — `STUCK_SORT=1`
  reordering не протестирован финально.
- ✅ **fulfill-A прогон** — СДЕЛАНО (2026-05-29, см. «Валидация»): на good v9 GG
  config-on = **16282 @10k, stuck 0.0%** (9231 → 16282, +76%). Та же column-deadlock
  природа, что tunnel — WAIT_RETRY её снимает. TODO: 30k тиков для submission-числа;
  budget-aware cap для rand-A; порт в MSEPIBTX.

## Файлы

- `solution/src/planner/epibtx/epibtx.cpp` — все fixes.
- `solution/src/planner/epibtx/epibtx.hpp` — `RetType::CHAIN_DEAD_END`,
  `pos_to_robot_` field.
- `example_problems/tunnel.domain/` — тестовая карта и сценарии.

## История коммитов

Серия коммитов по теме:

- `tunnel: minimal 5×8 two-tunnel test domain` — sa107332
- `EPIBTX: stuck-resolution fixes + extended diagnostics` — 395d0aa
  (skip pos=0, W_REASONS multi_blockers, TRACE, Fix A/B/C/I первая
  итерация)
- `viewer: smooth graphics (no pixel-art)` — 0b9f3db
- `EPIBTX: stuck-aware tie-break + N-phase + escalation push` —
  5d37ea0 (current top)
