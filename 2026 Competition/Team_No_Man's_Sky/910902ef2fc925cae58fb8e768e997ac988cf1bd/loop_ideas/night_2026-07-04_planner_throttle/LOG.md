# LOG — ночная кампания throttle 2026-07-03/04

- 2026-07-03 23:52 — keepalive armed (720 мин / 300 revives, до 11:52).
- 2026-07-03 23:53 — дефолты knobs верифицированы по config.hpp: throttle_fraction=1.0 (off), retreat=false, power_scale=1.0, active_nearest_fraction=1.0 (off), parking_min_score=2. Скелет MORNING_REPORT создан.
- 2026-07-03 23:55 — ветка planning-35/epibtx-throttle-big-maps создана, скелет закоммичен (ef4de711).
- 2026-07-03 23:56 — LAUNCHED batch1 (brx6pcezq): fulfill-A fulfill-B × FRACTION={1.0,0.95,0.9,0.8,0.7} × RETREAT=1, EPIBTX(3)+TOPK+GG ENABLE, 10k, p4×t16, bj64, PULL_JSON=0.
- 2026-07-04 00:00 — batch1 FAILED: ssh timeout 84.201.171.69:2222 (сервер недоступен). 2 ретрая (45s/60s) — тоже timeout. Юзер: «сервак запускается, жди». Запущен фоновый probe-loop (30s интервал, до 60 мин).
- 2026-07-04 00:07 — сервер поднялся (probe-loop exit 0). RELAUNCHED batch1 (b217bakk0): fulfill-A fulfill-B × FRACTION={1.0,0.95,0.9,0.8,0.7} × RETREAT=1.
- 2026-07-04 00:53 — batch1 DONE (exit 0, все 10 ячеек rc=0). PARSED: fulfill-A control 23145, f=0.95 23148 (флэт), ниже — минус до −10.3%; fulfill-B control 33174, монотонный минус до −27.5% @0.7. ВЕРДИКТ: fulfill = негатив (movement-bound, ожидаемо). CSV заархивированы, baselines+results дописаны.
- 2026-07-04 01:22 — batch2 iron DONE, но 2 ячейки OOM-kill (rc=-9): f=1.0 (control!) и f=0.8 — p4 не влезает в 188GB (iron ~50-70GB/инстанс). Выжили: 0.95=17895, 0.9=16934, 0.7=14724 (тренд минус). RELAUNCH missing {1.0, 0.8} с p2×t16.
- 2026-07-04 02:05 — batch2b iron refill DONE (p2×t16, оба rc=0): control f=1.0 = 18161, f=0.8 = 16396. Полный iron: монотонный негатив −1.5% (0.95) → −18.9% (0.7). Урок: iron только p2/p1, не p4 (OOM).
- 2026-07-04 02:10 — LAUNCHED batch3 (b36qo6b1v): bos × FRACTION={1.0,0.95,0.9,0.8,0.7} × RETREAT=1, p4×t16. (Первый запуск через shell-& убит до старта сим — перезапуск через background-task.)
- 2026-07-04 02:17 — batch3 bos DONE (все rc=0, крашей нет): control 14554, монотонный минус −2.2% (0.95) → −19.9% (0.7). Гипотеза congestion-bound опровергнута для bos.
- 2026-07-04 02:20 — LAUNCHED batch4 (bfroy6nge): orz × FRACTION={1.0,0.95,0.9,0.8,0.7} × RETREAT=1, p1×t16 строго серийно (~75+ мин). Если orz негатив — Part 1 закрыт (пиков нет ни на одной карте, Phase 2/3 refine не нужен), переход к Part 2.
- 2026-07-04 03:00 — batch4 orz DONE (все rc=0): control 5909, 0.95=6053 (+2.4%), 0.9=6040 (+2.2%), 0.8=5879, 0.7=6004 — ВСЁ В ШУМЕ (orz ~7% 1-run). LAUNCHED batch4b confirm (brdml00jq): orz × {1.0, 0.95, 0.9} run 2.
- 2026-07-04 03:45 — batch4b orz confirm DONE: control 6095, 0.95=6229, 0.9=6029. 2-run mean: 6002 / 6141 (+2.3%) / 6034. В шуме (разброс control 3.1%). PART 1 ЗАКРЫТ: НЕГАТИВ на всех картах. → PR + Part 2.
- 2026-07-04 03:52 — PR #32 [negative] создан (planning-35 запушена). PART 2 стартует: ветка scheduling-18/strack-quota-big-maps от HEAD planning-35 (файлы ночи общие; Part 2 не меняет код — только доки/CSV).
- 2026-07-04 03:55 — LAUNCHED Part2 S1-orz (bncoy6zdp): DEFAULT frame + quota sweep, p1×t16.
- 2026-07-04 04:00 — СТОП ПОЛЬЗОВАТЕЛЯ («нихера не улучшилось, вырубай»). S1-orz убит (локально + сервер, ячейки не успели завершиться). scheduling-18 ветка удалена (пустая). Кампания завершена: Part 1 = негатив (PR #32), Part 2/3 не гонялись.
