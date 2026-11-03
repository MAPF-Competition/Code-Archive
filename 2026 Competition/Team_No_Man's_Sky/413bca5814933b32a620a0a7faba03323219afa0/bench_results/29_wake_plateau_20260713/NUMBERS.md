# Задача 29 — LNS-плато хвосты: wake-queue + WAIT-anchor cluster (fulfill STEP A/B)

База: main @ d09e963 (ALNS-ядро planning-33 уже в main). Ветка planning-46/lns-plateau-tails @ 4c7e698.
Конфиг: флагман (kDefaults: PEPIBTX_LNS, TOPK_HUNGARIAN_GREEDY, PRIORITY_TPG, guidance ENABLE),
форс LORR_PLANNER_MODE=STEP, 10000 тиков, per-scenario budget (A=5000ms, B=900ms), --parallel 2 --threads 16.
Within-run A/B через --env-sweep. finished = numTaskFinished.

## fulfill-A (10000 агентов, budget 5000ms)

RUN 1 (2×2 wake×anchor, 2026-07-13):
| wake | anchor | finished | noop_share | commits_ok_avg |
|------|--------|---------:|-----------:|---------------:|
| 0 | 0 | 24531 | 0.9687 | 35830 |
| 0 | 1 | 24790 | 0.9662 | 80460 |
| 1 | 0 | 25470 | 0.9701 | 39660 |
| 1 | 1 | 25660 | 0.9697 | 83290 |
wake (anchor=0): 24531→25470 = +3.83% ; wake (anchor=1): 24790→25660 = +3.51%
anchor (wake=0): 24531→24790 = +1.06% ; anchor (wake=1): 25470→25660 = +0.75%

RUN 2 (wake-only confirm, 2026-07-13):
| wake | finished | noop_share | commits_ok_avg |
|------|---------:|-----------:|---------------:|
| 0 | 25196 | 0.9672 | 50154 |
| 1 | 25344 | 0.9713 | 52044 |
wake: 25196→25344 = +0.59%

fulfill-A wake, 2-run: +3.83% / +0.59% → avg +2.2%, разброс ШИРОКИЙ (0.6..3.8%),
перекрывает fulfill run-to-run MT-шум (baseline дрейф 24531→25196 = +2.7% между прогонами).

## fulfill-B (5000 агентов, budget 900ms)

RUN 1 (из 2×2, anchor меняется): wake0/anch0=35370, wake0/anch1=35360 (anchor −0.03% flat).
RUN 2 (wake-only, 2026-07-13):
| wake | finished | noop_share | commits_ok_avg |
|------|---------:|-----------:|---------------:|
| 0 | 35414 | 0.9938 | 63964 |
| 1 | 35409 | 0.9923 | 67157 |
wake: 35414→35409 = -0.01% (flat/шум)

## Вердикт
- wake-queue: fulfill-A слабо-положительно но ШУМНО (avg +2.2%, разброс 0.6-3.8%, не вне шума на 2 прогонах);
  fulfill-B flat. noop_share НЕ падает (растёт) — механизм = БОЛЬШЕ коммитов (commits_ok +5-11%),
  а не меньше впустую. Acceptance «finished вне шума И noop_share вниз» НЕ выполнен.
- WAIT-anchor cluster: fulfill-A ~+1% (1 прогон), fulfill-B flat — маргинально/шум.
- Оба флага оставлены DEFAULT-OFF. Направление положительное, но не submit без eval-подтверждения.
