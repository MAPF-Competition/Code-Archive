# iter3 — objective-reshape для EPIBTX_LNS: результаты

Задача: крутить objective EPIBTX (его максимизирует LNS через consider()) → throughput
EPIBTX_LNS на tunel+dense. Флаги default-off (коммит 863bc6c4). Тест 10k тиков, parallel16 threads1.

## Baseline EPIBTX_LNS (tunel+dense), rt_lns_baseline.csv
TOTAL = 66830. tunel-часть = 4708. tunnel-28=0 (deadlock). dense: rand-C 24939, rand-A 14486,
rand-D 12526, rand-B 6659, maze-A 419, maze-B 956, room-A 1340, room-B 797.

## CHANGE 3 follow_bonus (convoy) — ОТВЕРГНУТ на tunel (rt_follow_tunel.csv)
A/B λ=0/2/4 (один прогон, одна сборка):
| λ | TOTAL tunel |
|---|---|
| 0 (control) | 4815 |
| 2 | 4393 (−8.8%) |
| 4 | 4557 (−5.4%) |
follow (бонус за въезд в клетку текущего соседа) НЕ помогает; tunnel-26 хуже (134→60→27),
tunnel-28 мёртв везде. Гипотеза convoy не подтвердилась в этой реализации (pos_to_robot_ =
ТЕКУЩАЯ позиция соседа, не освобождаемая — возможно неверный сигнал; «follow в op-endpoint
соседа» = used_pos, LNS-varying, отложено).

## ⚠ Методологическая находка: туннели НЕДЕТЕРМИНИРОВАНЫ
control λ=0 (тот же objective, что baseline) прыгает ±50% на отдельных туннелях
(tunnel-16: 256 vs baseline 490; tunnel-18 L2=117 vs 443). TOTAL-шум ~2-3%, per-map огромный.
→ Single-run A/B на туннелях НЕНАДЁЖЕН. Мерить на dense (rand-*, 1500+ агентов, throughput
6k-25k, малый относительный шум) ИЛИ median ≥3 прогонов на туннелях.

## CHANGE 4 path_progress (multi-step) — В ПРЕДЕЛАХ ШУМА (rt_pathprog_dense*.csv)
λ=0.5 на dense выглядел +1.8% TOTAL (rand-A +2.8%, run2 +2.5%), НО 3-й прогон (RANDOM-only,
rt_pathprog_randonly.csv) дал rand-A **−2.5%**. Итог rand-A по 3 прогонам: +2.8/+2.5/−2.5% →
ШУМ, не сигнал. rand-B/C/D слабо+ (0.6..1.8%), TOTAL ~0. maze стабильно − (RANDOM-only gate
работает: maze byte-identical 419=419). λ=0.25 хуже 0.5.

## ★★ МЕТОДОЛОГИЧЕСКИЙ БЛОК (главная находка iter3) ★★
**EPIBTX_LNS throughput НЕДЕТЕРМИНИРОВАН на ±2.5% между прогонами ДАЖЕ на dense rand (14k+
задач)** — не только на туннелях (±50% per-map). Источник — multi-thread planner race (не seed).
Objective-твики (follow, path_progress) дают эффект ~1% → ТОНЕТ в шуме. **Single/double-run A/B
НЕ доказывает малый выигрыш.** Нужно: median ≥3-5 прогонов на конфиг (×N время) ЛИБО искать
рычаг с эффектом >5% (вне шума). benchmark.py не имеет встроенного --repeats (median только
для timing) → median = N отдельных прогонов.

## Дальше
- uniform_power (idea #1, радикальное удаление взвешивания) — проверка на большой эффект (>5%).
- Если все рычаги ~1% → median-протокол (дорого) ИЛИ сменить цель на крупные рычаги.
- follow: переосмыслить (бонус за вход в ОСВОБОЖДАЕМУЮ клетку = used_pos endpoint соседа,
  но это LNS-varying → нужен LORR_LNS_BEST_INCUMBENT=1, отложено).
