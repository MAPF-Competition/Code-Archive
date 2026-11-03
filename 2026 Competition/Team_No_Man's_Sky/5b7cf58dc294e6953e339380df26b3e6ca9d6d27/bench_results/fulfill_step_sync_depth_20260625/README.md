# fulfill STEP vs SYNC_STEP × depth {3,4} — 2026-06-25

Команда: run_remote.sh --scenarios fulfill-A fulfill-B --threads 16 --parallel 4 --steps 10000 \
  --env-sweep LORR_EPIBT_DEPTH=3,4 --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP

Флагман CONFIG (EPIBTX_LNS / TOPK_HUNGARIAN_GREEDY / PRIORITY_TPG / guidance ENABLE, mask=51).
10k тиков, реальный pDelay, budget config (A=5000ms B=900ms). rc=0, wall 1856s. Сервер 96 ядер/188GB.

finished: fulfill-A STEP·d3=22997 SYNC·d3=17627 STEP·d4=20123 SYNC·d4=12650
         fulfill-B STEP·d3=35042 SYNC·d3=30822 STEP·d4=35193 SYNC·d4=29157
Вывод: STEP доминирует (A +30.5%, B +13.7%); depth=4 не окупается; SYNC sched-err на fulfill-A.
Разбор: solution/readme/planners/step_sync_depth_matrix_2026-06-25.md
