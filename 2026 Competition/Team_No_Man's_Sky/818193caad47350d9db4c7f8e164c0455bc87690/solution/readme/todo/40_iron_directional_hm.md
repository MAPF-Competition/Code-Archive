# 40. iron: кривой HM неверно берёт расстояние на one-way → агент идёт не туда

**Приоритет:** P1 (iron — submission-карта; HM врёт направление → агент залипает у прохода).

> **★ РЕШЕНО (2026-07-10, planning-40): `Kind::GoalRows`** — точный направленный per-goal
> cell-BFS HM (env `LORR_HM_GOAL_ROWS`, default-off). Матрица iron 10k: one-way GG
> ClusterPDB=628 (zero_task 93.9%) → GoalRows=**15061 (×24)**; DISABLE 18312→18413 (+0.55%,
> шум); RSS ~59 ГБ. Разбор — [`../heuristics/results.md`](../heuristics/results.md) §0c,
> research-лог — [`../heuristics/iron_hm_goal_rows.md`](../heuristics/iron_hm_goal_rows.md).
> Manual-GG юзера утерян (gg_viz gitignored) — тест на регенерированном
> `scene_mp_2p_01_oneway_scc_gg.txt` (полные hard-полосы + SCC-repair). Ниже — история
> проблемы и старый тест-протокол (MANUAL .flow файл больше не существует).

## Проблема

На iron эвристическая матрица (HM = `Kind::ClusterPDB`/`BlockPDB`) считает расстояние
**walls-only** и **СЛЕПА к направленным GG-блокам (one-way)**. Движение (`Graph`) one-way
уважает — `graph.cpp` дропает ребро при `BLOCKED_WEIGHT`, — а эвристика НЕТ. Итог: HM врёт,
что до цели короче в направлении, которое агенту физически запрещено, планировщик (жадный
PIBT/EPIBTX ранжирует ходы по `get_hm().get(op_end, target)`) тянет агента туда, а на месте
движение не пускает → агент танцует у прохода, не берёт легальный объезд (обходного градиента
в кривом HM нет).

## Пример (симптом от юзера)

Тоннель, агенту физически можно пройти **только влево** (проход one-way на запад). Но кривой
HM оценивает путь **вправо** как более короткий до цели (walls-only не видит, что вправо
заблокировано в его направлении). Планировщик выбирает ход вправо. Когда агент подходит ближе
к проходу — движение (уважающее one-way) **не даёт** ему пойти вправо (FW invalid), а
развернуться влево планер не хочет: в HM у левого хода расстояние «хуже» → агент застревает /
осциллирует у устья прохода, задача не закрывается.

Это прямой источник iron zero-task/танцев (см. [`../heuristics/results.md`](../heuristics/results.md) §0,
память `iron-blockpdb-direction-blind`).

## Что уже пробовали (не сработало)

1. **Directed BlockPDB** (BFS по незаблокированным FW-рёбрам, асимметричная N²-матрица, env
   `LORR_HM_BLOCKPDB_DIRECTED`) — **−63…−81%** (results.md §0): точные направленные кластеры не
   влезают в память (104GB), directed вынужден брать грубые блоки → потеря точности перевешивает
   направленность (one-way ~33 клетки из 2.2M).
2. **TargetAStar** (backward-A* коридор цель→агент, unordered_map) — **дизайн-тупик −96%**
   (results.md §0b): узкий коридор не покрывал op-end планировщика → смесь точное/Manhattan →
   неконсистентный градиент; плюс SEGV exit 139 на крупных.
3. **AgentBall** (backward-**Dijkstra ШАР** окрестности агента, `h=max(0,Manhattan−R)`, flat-hash
   `BallRow`, N-gen reclaim, пересчёт в `AsyncStepPlanner::launch`; env `LORR_HM_AGENT_BALL`,
   default-off; results.md §0a). Консистентность ПОЧИНЕНА (rand-A: ASSERT-покрытие 0 промахов,
   −25%→−7% после flat-hash), НЕ крашит на rand-A. **НО на iron — SEGV exit 139** (крашит на
   t≈9996/10000; baseline ClusterPDB=18711, AgentBall-ячейка метрик не записала). Диагноз краха:
   **конкурентный читатель scheduler-BG** дёргает `agent_ball_rows_[row]` (atomic-строки)
   КОНКУРЕНТНО с `recompute` (exchange/reclaim) — тот же класс latent heap-corruption, что убивал
   TargetAStar даже с never-free (§0b: «ASAN не ловит, нужен TSan»). Planner-путь уже безопасен
   (recompute идёт пока async-worker idle) — остался только scheduler-BG.

## Следующие шаги

- **Добить AgentBall concurrency:** убрать scheduler-BG из чтения `agent_ball_rows_` — отдать
  scheduler дешёвый Manhattan напрямую (thread_local флаг scheduler-потока в `get()`; ему точность
  у прохода не нужна). Тогда строки читает ТОЛЬКО idle-во-время-recompute planner-worker → гонки
  нет. Бонус: ускоряет scheduler (чинит остаток rand-A −7%, где scheduler.solve был ×4.8 baseline).
  Недо-реализовано на момент записи (2026-07-06).
- После фикса гонки — перепрогнать iron A/B (baseline ClusterPDB 18711 vs AgentBall), radius-свип
  (`LORR_HM_AGENT_BALL_RADIUS`), проверить бьёт ли качество (directional-aware шар) wall-blind
  ClusterPDB вне шума.
- Альтернатива, если AgentBall не окупится: иной directional-HM для iron (soft-веса на one-way,
  а не hard directional-матрица — см. память `iron-blockpdb-direction-blind`: «на iron directional
  bias только soft-веса»).

### Реализовано (2026-07-08, planning-37, env-gated default-off): AgentBall + BlockPDB-stitch

`LORR_HM_AGENT_BALL_PDB=1` (`config.heuristic_matrix.agent_ball_block_fallback`) — вариант
`Kind::AgentBall`, где fallback вне шара = **BlockPDB-пришивка** (`block_pdb_estimate`) вместо
wall-blind `Manhattan × max_weight`. Конструктор AgentBall доп. строит `block_dist_` (общий build
с BlockPDB). Мотивация: near-field шар чинит one-way-танец точной directed-дистанцией, far-field
остаётся **точным** (block), а не рыхлым (Manhattan) — прямой апгрейд AgentBall-fallback'а. Гонку
scheduler-BG (SEGV на iron) чинит thread_local-guard (`hm_scheduler_thread()`), с которым на iron
ещё не гоняли. **Статус:** код готов, pending iron A/B (см. «Как тестировать» + plan
`planning-37`). Риски (ревью): пересчёт делит deadline с солвером (budget-блокер), апсайд ≤
вернуть DISABLE 18262. Инструментация пересчёта — DEBUG-gated в `recompute_agent_balls`.

## Как тестировать (тест-протокол — ВАЖНО)

- **Planner: `EPIBTX(3)`** (depth=3), **режим только STEP** (`LORR_PLANNER_MODE=STEP`) — на
  iron гоняем строго STEP.
- **GG = MANUAL** через `LORR_LOAD_GG=gg_viz/scene_mp_2p_01_lanes2/scene_mp_2p_01_sides.flow`
  (ручной GG, ЗАПРЕЩАЮЩИЙ движение в одну сторону — именно на нём проявляется проблема
  кривого HM; программный ENABLE/set_iron почти не создаёт one-way → эффекта нет). Гнать
  **именно MANUAL .flow**, не ENABLE.
- **Baseline EPIBTX(3), iron 10k тиков** (по GG-режиму, `numTaskFinished` / throughput):

  | GG config | finished | throughput | vs DISABLE |
  |---|--:|--:|--:|
  | DISABLE | 18262 | 1.826 | — |
  | ENABLE (программный set_iron) | 18241 | 1.824 | −0.1% (шум) |
  | **MANUAL (.flow, one-way)** | **17857** | 1.786 | **−2.2%** |

- **Цель:** directional-aware HM (AgentBall / иной) на MANUAL должен ВЕРНУТЬ потерю −2.2%
  (приблизиться к DISABLE 18262 или выше) — HM учтёт one-way, агент не полезет в
  запрещённый проход. MANUAL-регресс −2.2% = цена того, что HM врёт направление.
- **Команда** (A/B baseline vs AgentBall, p2/t16 — iron p4=OOM):
  ```
  ./scripts/run_remote.sh --scenario iron --planners "EPIBTX(3)" \
    --env-sweep LORR_PLANNER_MODE=STEP \
    --env-sweep LORR_LOAD_GG=gg_viz/scene_mp_2p_01_lanes2/scene_mp_2p_01_sides.flow \
    --env-sweep LORR_HM_AGENT_BALL=0,1 \
    --parallel 2 --threads 16 --build-jobs 64
  ```

## Код-якоря

- `solution/src/environment/heuristic_matrix.{hpp,cpp}` — `Kind::AgentBall`, `BallRow`,
  `build_row_ball`, `recompute_agent_balls`; выбор бэкенда `init_hm()`.
- `solution/src/executor/async_step_planner.cpp::launch()` — вызов `recompute_agent_balls` (worker idle).
- `solution/src/scheduler/scheduler_dispatch.cpp:505` — scheduler worker_loop (тут метить thread_local).
- Результаты/история: `readme/heuristics/results.md` §0 (directed BlockPDB), §0a (AgentBall), §0b
  (TargetAStar); `readme/heuristics/iron_hm.md`; память `agent-ball-hm`, `iron-blockpdb-direction-blind`.
