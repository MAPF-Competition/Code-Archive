# Улучшение eval-match maze/room набора — BASELINE + контекст (planning-47)

**Цель:** поднять `finished` на eval-matched наборе (20 ячеек: maze-A/B, room-A/B + по 4 варианта).
Конфиг = флагман сабмита #71 = **plain EPIBTX, SYNC_STEP (override maze/room), depth 3** (config.hpp:3031).
Мерим на eval-горизонте (`--eval-ticks`) + per-map delay (maze `--delay-scale 20`, room scale 1).
Набор откалиброван так, что средние семей ≈ eval (см. `bench_results/task53_evalmatch_variants_20260713/`).

## Baseline finished (flagship, eval-match) — цель ПРЕВЗОЙТИ
| семья | eval | ячейки (ref,-1..-4) | avg |
|---|--:|---|--:|
| maze-A | 197 | 196 194 218 202 216 | 205 |
| maze-B | 233 | 243 230 227 224 224 | 230 |
| room-A | 803 | 751 771 819 720 759 | 764 |
| room-B | 919 | 826 928 965 935 1008 | 932 |

## Диагностика (где бьётся, eval-ticks)
| семья | motion% | congestion-доля ожидания | planned_wait% | rot_oh | reassign% | plan_err |
|---|--:|--:|--:|--:|--:|--:|
| maze-A | 62-64 | **68-69** | 12-13 | 0.34-0.37 | 51-55 | ~1000 |
| maze-B | 66-67 | 61-65 | 8-10 | 0.30 | 49-62 | ~1100 |
| room-A | 44-46 | 48-49 | 17 | 0.36-0.38 | **64-66** | **26-27k** |
| room-B | 48-50 | 41-44 | 14-15 | 0.33-0.35 | 58-66 | **41-46k** |

- **maze:** едет 62-67%, но 61-69% ожидания = congestion (пробки/паровозики из PIBT-push). reassign 49-62%.
- **room:** едет лишь 44-50% (простой 50-56%!), reassign 64-66%, plan_err десятки тысяч (per-tick F-reject/replan churn).

## Cost-функция (источник истины)
`get_smart_dist_IMPL` в `solution/src/planner/epibtx/epibtx_score.cpp` — на maze/room = `HM(конец_опа→цель) + depth`
+ priority-вес `robot_power^3` (epibtx.cpp:946). **Вся congestion-машинерия ВЫКЛЮЧЕНА гейтами** (config.hpp/cpp):
`congestion_lambda=0`, `stuck_random_only=true` (λ=3 готов), `dijkstra_random_only=true` (λ=6 готов),
`dist_compress_random_only=true` (⚠ landmine −30..−47% на maze/room). 97% congestion-wait эмерджентны из PIBT.

## Ранжированные рычаги (task 53 §5-6) — откуда брать идеи
- **И2 DHM/congestion** — снять `stuck_random_only`/`dijkstra_random_only`, `congestion_lambda>0`. Бьёт maze 68% congestion.
- **И3 robot_power_exponent** {2,3,4,5} свип (деф 3, активен на maze/room).
- **§6 анти-thrash** (reassign 49-66%!): `LORR_SCHEDULER_REASSIGN_PINGPONG_GUARD=1`, `_REASSIGN_SWITCH_MARGIN_PCT`{1,2,3,5,8},
  `_REASSIGN_MIN_HOLD_TICKS`, `_REASSIGN_MAX_SWITCHES_PER_WINDOW`.
- **И5 block_penalty_lambda>0** (epibtx_score.cpp:726, обход стоящих блокеров вбок — узкие maze-коридоры).
- **И4 GG** — room GG on/off, maze set_maze() тюнинг.

## Что НЕ делать (измеренные негативы)
- **op-shape knobs** (momentum/terminal_facing/leading_rotate/f_streak/gait) — ПРОТЕСТИРОВАНЫ НЕГАТИВ (2 прогона,
  iter1 planning-47, `loop_ideas/ab_epibtx_sync/iter1_antiwait_antispin.md`): срабатывают механически (rot_oh↓), но
  не конвертируются в throughput. ⚠ мерилось на 10000 тиков — теоретически можно перепроверить на eval-ticks, но приоритет низкий.
- `dist_compress` на maze/room (−30..−47%), maze priority-field (−3%), stability_bonus (REFUTED), active_nearest_fraction (no-op на Combined).

## Методология оценки (ВАЖНО — иначе утонем в шуме)
- Судить по **средним семей** (5 ячеек) + Σ, НЕ по одиночным ячейкам (seed-шум ±10-20%!).
- Between-run шум Σ20 ~3.3%; финалиста — **2 прогона**, дельта вне шума.
- Все идеи — **env-gated, default-off, reversible**. Map-split эффекты гейтить `*_RANDOM_ONLY`.
- Прогон: maze `run_remote.sh --scenario-group maze-ab --eval-ticks --delay-scale 20`; room `--scenario-group room-ab --eval-ticks`. `SSH_OPTS="-p 2222"`.
