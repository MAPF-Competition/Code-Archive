# 42. AgentPriority: delay/LET-приоритет + delay-based LNS destroy-seed (AD-DRESS)

Идея (юзер): мета-структура на агента, аккумулирующая ИСТОРИЮ хождения (хорошо/плохо ходил,
давно ли застрял) → приоритет → в EPIBTX-family: greedy-сортировка + LNS-метрика оптимизации.

## Литература (хорошо изученное направление)

1. **Delay** — каноничный per-agent сигнал «насколько плохо ходит»:
   `del(pᵢ) = length(pᵢ) − shortest_path(start, goal)` — на сколько путь длиннее идеала из-за
   конфликтов. Flowtime (главная метрика MAPF) = Σ delay. — [AD-DRESS, AAAI 2025](https://arxiv.org/abs/2408.02960).
2. **Priority-ordering для lifelong** ([Multi-Dependency PIBT](https://arxiv.org/pdf/2603.23405)):
   - **LET (Longer Elapsed Time)** — приоритет по тикам с последнего прогресса/цели = ровно
     «давно плохо ходил → выше приоритет», anti-starvation aging.
   - **SD (Shorter Distance)** — ближним к цели (у нас smart_dist ≈ SD-подобный).
3. **Delay-based LNS (AD-DRESS, +50% cost на 1000 агентов):** сортируй по delay → top-K
   задержанных → seed для destroy через **Thompson sampling** Beta(α,β) (α++ успех destroy,
   β++ неудача; не жадный max-delay) → neighborhood = random-walk от seed'а → минимизируй Σ delay.
4. **Anti-starvation** — tabu-лист, не выбирать один seed повторно.
- Ещё: [Adaptive Bandit-LNS 2312.16767](https://arxiv.org/html/2312.16767v2), [Learning-guided
  Prioritized Planning LMAPF 2603.23838](https://arxiv.org/pdf/2603.23838).

## Что УЖЕ есть в коде (карта Explore-агента 2026-07-08)

- **Весь per-agent приоритет течёт через ОДИН вектор `robot_power`** (`epibtx.cpp:731`
  `recompute_order_and_power`) → автоматически и в greedy-order, и в LNS-objective
  (`Σ progress·robot_power`, `pepibtx_lns2.cpp:541,585`). «Две точки интеграции» = одна.
- **`AgentWeightModel`** (`agent_weight_model.hpp`) — ровно эта идея (progress-EMA → множитель
  robot_power), default-off (`awm_gamma=0`). **Уже тестировалась → no-win** (память
  `project_campaign_2026-07_negatives`). Ось objective-веса НАСЫЩЕНА (exp/uniform/stuck_flatten/
  neargoal/AWM/PriorityField).
- `DeadlockForceState::consec_wait_per_agent` — персистентный stuck-счётчик.
- ALNS destroy-операторы (`pepibtx_lns2.cpp`): uniform / stuck / hotspot(congestion-EMA) /
  cluster(spatial). **Ни один НЕ использует per-agent delay как seed-сигнал, нет бандита.**

## iter1 (сделано, 2026-07-08) — delay-множитель robot_power = NO-GO

Реализована структура AgentPriority history-boost (default-off, коммит `a1303915`): `delay_accum`
(Σ отставания на задаче) + `elapsed_no_prog` (LET) + stuck → `history_boost` множит robot_power.
Knob'ы `LORR_EPIBTX_AP_{DELAY,LET,STUCK}_{LAMBDA,SCALE}`, per-map гейтинг в `TestConfigOverride`
(планер типа карты НЕ знает). Свип delay {0,1,2} на dense EPIBTX_LNS: **rand флэт +0.3% (шум),
maze −16%, net −2.3%** — boost пересортировывает greedy-order и ломает поток на тесных, а
sacrificial-lock не трогает (в отличие от uniform_power, который *уплощает* градиент).
Детали — `loop_ideas/agent_priority_history/design.md`.

## Куда копать дальше — свежая ось (Phase 2): delay-based LNS destroy-seed

Objective-вес исчерпан. **Свежий рычаг = delay-based выбор LNS-neighborhood** (AD-DRESS) —
меняет ЧТО оптимизирует LNS каждую итерацию (концентрирует бюджет на реально отстающих), а не
переранжирует всех. Ортогонально насыщенной objective-оси.
1. Per-agent `delay`-сигнал (готов: `delay_accum`/`elapsed_no_prog` в AgentWeightModel).
2. Новый ALNS destroy-оператор `delay`: seed = агент из top-K по delay (вместо uniform/stuck);
   neighborhood — random-walk (механика cluster/hotspot уже есть). Flag `LORR_PEPIBTX_ALNS_DELAY_SEED`.
3. Опц. бандит (Thompson Beta(α,β) на top-K): α++ если destroy улучшил score, β++ иначе —
   ALNS-адаптивный пул уже есть, добавить оператор дёшево.
Прогнать A/B dense + fulfill (там LNS-свипы реально работают, budget не 250ms). iter2 (LET+stuck
множитель) не дозавершён — но ожидаемо тот же паттерн (та же robot_power-ось), низкий приоритет.

## Незакрытые хвосты
- iter2 (LET/stuck множитель) — прерван; ожидаемо no-go (та же ось).
- Delay-seed оператор — НЕ реализован (Phase 2, главный кандидат).
- Перепроверить, почему AWM no-win (плохая формула или мёртвая ось) — до вложения в delay-seed.
