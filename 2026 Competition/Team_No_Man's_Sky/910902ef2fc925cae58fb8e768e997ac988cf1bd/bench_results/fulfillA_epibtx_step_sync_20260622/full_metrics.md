### Полный дамп метрик fulfill-A/B × STEP/SYNC_STEP (2026-06-22)
Сырьё: `bench_results/fulfill{A,B}_epibtx_step_sync_20260622/`. budget A=5000ms / B=900ms.

| метрика | A·STEP | A·SYNC | B·STEP | B·SYNC |
|---|--:|--:|--:|--:|
| finished | 1.925e+04 | 1.383e+04 | 2.954e+04 | 2.502e+04 |
| throughput | 1.925 | 1.383 | 2.954 | 2.502 |
| F | 4.187e+06 | 3.436e+06 | 2.416e+06 | 2.642e+06 |
| R | 2.136e+06 | 1.933e+06 | 8.626e+05 | 1.047e+06 |
| C | 9.608e+05 | 9.584e+05 | 4.683e+05 | 6.36e+05 |
| w (WAIT) | 2.987e+06 | 2.778e+06 | 1.447e+06 | 1.826e+06 |
| total actions | 1.027e+07 | 9.106e+06 | 5.194e+06 | 6.151e+06 |
| avg step time ms | 73.37 | 46.67 | 51.65 | 43.33 |
| avg planner time ms | 0.7989 | 0.6941 | 0.5206 | 0.5023 |
| avg executor time ms | 0.2494 | 0.2803 | 0.1427 | 0.14 |
| planner errors | 1.472e+06 | 1.103e+06 | 4.924e+05 | 5.798e+05 |
| pos miss % | 91.07 | 80.76 | 93.73 | 90.07 |
| node miss % | 96.9 | 85.86 | 97.33 | 94.89 |
| motion.dead_tick_fraction | 0.0011 | 0.0027 | 0 | 0.0001 |
| motion.stuck_agent_pct_500t | 0.09 | 12.91 | 0 | 0 |
| motion.congestion_share_of_wait | 0.9233 | 0.9604 | 0.8647 | 0.9158 |
| motion.motion_ratio | 0.5825 | 0.4234 | 0.7781 | 0.6892 |
| motion.rotation_overhead | 0.3811 | 0.4682 | 0.1425 | 0.1921 |
| motion.util_std | 0.03412 | 0.03997 | 0.01407 | 0.04316 |
| planner.motion_ratio | 0.5961 | 0.4345 | 0.7877 | 0.7008 |
| planner.wait_share | 0.1808 | 0.3673 | 0.1011 | 0.1668 |
| planner.f_reject_rate | 0.0228 | 0.02538 | 0.0121 | 0.01655 |
| planner.epibtx.calls | 2000 | — | 3334 | — |
| planner.epibtx.planned_wait_share | 0.1907 | — | 0.08847 | — |
| planner.epibtx.solve_ms_avg | 170 | — | 63.19 | — |
| planner.epibtx.solve_ms_max | 241 | — | 127 | — |
| scheduler.idle_agent_share | 0.02753 | 0.02474 | 0.01687 | 0.01541 |
| scheduler.unfinished_task_pct | 43.8 | 52.03 | 20.25 | 23.06 |
| scheduler.avg_service_ticks | 3415 | 3764 | 1788 | 1884 |
| scheduler.reassignment_rate | 0.646 | 0.6035 | 0.6765 | 0.6549 |
| executor.avg_ms | 0.2494 | 0.2803 | 0.1427 | 0.14 |
| executor.max_ms | 0.8355 | 5.657 | 5.604 | 0.2345 |
| exit code | 0 | 0 | 0 | 0 |
| wall time s | 733.7 | 466.7 | 516.5 | 433.3 |
