# MORNING SUMMARY — EPIBTX planner improvement campaign (ночь 2026-07-08/09)

Автономная ночь. Цель — поднять `numTaskFinished` планера EPIBTX. Все изменения reversible/
default-off, flagship байт-в-байт. Полные таблицы/команды — [CAMPAIGN_LOG.md](CAMPAIGN_LOG.md).

## Итог: планер у СИЛЬНОГО локального оптимума. 12 экспериментов — НИ ОДНОГО надёжного выигрыша.

**⚠ Самый заманчивый лид оказался ШУМОМ:** f_edge `mask 15` (drop B-exit перп) на dense EPIBTX_LNS
показал +1.86% (прогон 2, 5/5 групп +), НО 3-й прогон (map-gated) дал −0.15% → эффект ВНУТРИ
between-run шума малых карт (maze ~9%, tunnel ~1.8%); «5/5+» был удачным draw. Плюс mask 15 танкает
fulfill −21%. **Multi-run дисциплина поймала near-miss false-positive — чуть не зашипили шум.**
Дефолт 51 = оптимум. Полностью в [CAMPAIGN_LOG.md](CAMPAIGN_LOG.md).


| # | лычаг (задача) | путь | вердикт |
|---|---|---|---|
| 1 | hindrance-preference add+tiebreak (43) | smart_dist / sort | **НЕГАТИВ −25..−87% dense** |
| 2 | regret-order LNS-repair (44) | run_set_chain MT | нейтрал ±0.2% fulfill |
| 3 | RandomWalkProb destroy-seed (45) | rebuild_alns_candidates MT | нейтрал ±0.25% fulfill |
| 4 | skip-on-best MT+ST (29) | worker_loop_mt + solve() | нейтрал (уже в ALNS shipped; noop флэт) |
| 5 | solve_passes construction depth | solve_multipass | нейтрал ±0.2% fulfill |
| 6 | admission occupancy-metering (37/30) | get_smart_dist_IMPL | нейтрал orz; tunnel=шум |
| 7 | admission flow-aware stuck-gate (37/30) | get_smart_dist_IMPL | нейтрал (identical-baseline вскрыл шум) |
| 8 | orz MT-LNS net-эффект (диагностика) | — | LNS даёт **+4.16% на orz** (не вредит) |
| 9 | PriorityField turners-only (33) | agent_priority.apply | **НЕГАТИВ fulfill-A −7.63%** (валидир. all-boost) |
| 10 | топологическая junction f_edge (28) | Graph::forward_edges | **НЕГАТИВ −8..−10% dense** (валидир. global 51) |
| 11 | f_edge асимметрия mask 15 vs 51 | Graph::forward_edges | dense +1.86%(шум!) + **fulfill −21%** → не win |
| 12 | map-gated f_edge_dense + 3-run проверка | Graph::forward_edges | **3-й прогон −0.15% → f_edge 15 = ШУМ малых карт** |

## Что подтверждено (проверенные оптимумы — НЕ трогать)
- **f_edge global 51** = оптимум. Junction=63 хуже −8..−10% (открытые карты все-junction → global 63 регресс; maze-junction тоже хочет relaxed 51). Reservation-рычаг у пика.
- **PriorityField boost ВСЕМ на перекрёстке** = оптимум. turners-only убрал boost у straight-through → −7.63% (convoy тоже нуждается в priority).
- **MT-LNS-фаза ПОЛЕЗНА на orz (+4.16%)** — orz-дефицит task 37 (5681<6140) config-специфичен (STEP+DHM/GG), НЕ про LNS-фазу.
- ALNS selection/repair/efficiency + construction-depth = near-ceiling throughput (7 экспериментов).

## Что вычёркнуто из поиска (негативы)
- Любые preference/objective-штрафы за «движение к чужим целям» (hindrance-класс) — анти-throughput.
- Топологический split reservation-маски («≥3 соседей» ≠ junction на открытых картах).
- PriorityField turners-only / любое сужение boost'а на перекрёстке.

## Реальный headroom (по данным, но НЕ взят):
1. **depth=4 (+2.8% dense, task 41)** — ЗАПРЕЩЁН инструкцией (не менять epibt_depth). Самый дешёвый большой рычаг.
2. **orz flow-DIRECTIONAL admission / lane-GG (task 38)** — occupancy+heatmap admission нейтральны (не различают конвой/затор); нужна temporal-directional координация (архитектурно; lane_gg.py готов, но prior-parity).
3. **per-tick planner (+9.7% room/rand, task 41)** — depth4-зависим, execution-track.

## Методологический урок
Малые карты (tunnel/maze) шумят ±1.9%/±9% between-run → «сигналы» до ~2% = шум. ОБЯЗАТЕЛЕН
identical-baseline контроль (несколько копий baseline в свипе) — он вскрыл tunnel-admission false-positive.

## Все добавленные knob'и (default-off, reversible, flagship байт-в-байт):
`LORR_EPIBTX_HINDRANCE_{LAMBDA,TIEBREAK}`, `LORR_PEPIBTX_LNS_{REGRET_ORDER,RANDWALK,SKIP_ON_BEST}`,
`LORR_EPIBTX_LNS_SKIP_ON_BEST`, `LORR_EPIBTX_ADMISSION_{LAMBDA,THR,WINDOW,STUCK_THR}`,
`LORR_EPIBTX_PRIORITY_FIELD_TURNERS_ONLY`, `LORR_EPIBTX_F_EDGE_MASK_JUNCTION`.

## Рекомендация
Ни один reversible planner-objective/LNS/reservation-рычаг не двигает near-ceiling throughput.
Для значимого выигрыша: (а) снять запрет на depth=4 (+2.8% готовый) — самый дешёвый; либо (б)
архитектурная orz directional-flow координация (lane-GG / directional batching) — дорого/неточно.
