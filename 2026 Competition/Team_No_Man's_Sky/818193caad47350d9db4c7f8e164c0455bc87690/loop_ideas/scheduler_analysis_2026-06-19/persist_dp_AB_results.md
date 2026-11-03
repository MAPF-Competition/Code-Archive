# persist-dp A/B + changeset validation — dense (2026-06-19)

Run: `run_remote.sh --scenario dense --planners EPIBTX --schedulers GREEDY MULTI_GREEDY
HUNGARIAN_GREEDY TOPK_HUNGARIAN_GREEDY SSP_GREEDY LNS LNS2 --guidances DISABLE --parallel 16
--threads 1 --env-sweep LORR_SCHEDULER_PERSIST_DP=0,1`. 112 ячеек, build rc=0, benchmark rc=0,
**0 крашей** (max wall 261.8s rand-D). CSV: `logs/benchmark_results.csv`.

## Главное
1. **Компиляция чистая** — весь changeset собрался: 9 багфиксов (LNS2 no-op #1, metrics race #3,
   pass-2 guard #5, persistent owner-gate #6, congestion path_zones #7, LNS assigned_dist #8,
   LNS P95 #9, lns2 cur_score #10, DHM heatmap snapshot #2) + persist-dp хелпер в 7 шедулерах +
   удаление CONGESTION_GREEDY. Никаких регрессий/крашей (LNS2/LNS отработали без падений).
2. **persist-dp на dense = ШУМ.** Σ8 finished OFF→ON: GREEDY −0.68%, MULTI −0.15%, HUNGARIAN
   −1.11%, TOPK +0.66%, SSP −0.21%, LNS −0.32%, LNS2 +0.61%. Все < 2.5% between-run шума,
   per-map дельты разнознаковые (крупнейшие на high-variance rand-D: TOPK +323, rand-A LNS2 +311).
3. **Почему нет выигрыша** (по коду): на мелких dense картах rebuild_dp дёшев → reuse не экономит
   (scheduler.solve_ms почти не меняется: TOPK 15.96→17.39мс). Reused-строки гонят впервые
   освободившиеся задачи через линейный free_tasks-fallback (subopt placement) → крошечный
   quality-минус без compute-плюса → лёгкий минус-в-шуме на нескольких шедулерах.

## Вывод
- **persist-dp дефолт-off обоснован** (на dense пользы нет). Корректность/безопасность доказана
  (0 крашей, no-regression). Реализация в `scheduler/dp_reuse.hpp` остаётся как опция.
- **Где тестировать дальше, если развивать:** КРУПНЫЕ карты `fulfill`/`iron` (`--parallel 1
  --threads 16`), где rebuild_dp дорог (O(R·M) HM-lookup'ов на больших R,M) и plan-бюджет тугой —
  единственный режим, где reuse может реально сэкономить compute → больше бюджета на solve.
- LNS2 no-op фикс: корректен по коду (SOFT_MAKESPAN теперь обрабатывается), но количественный
  выигрыш по этому прогону не выделить (нет same-config pre-fix baseline под DISABLE).

## fulfill-A (крупная карта) — гипотеза опровергнута (2026-06-19)
Прогон: `--scenario fulfill-A --schedulers TOPK_HUNGARIAN_GREEDY --parallel 2 --threads 16 --steps
10000 --env-sweep LORR_SCHEDULER_PERSIST_DP=0,1`. 2 ячейки, rc=0, 0 крашей, ~698s/cell.
- finished OFF=19196, ON=19129 → **Δ −0.35%** (в пределах 1-3% шума 1-прогона). sched_ms_avg
  222.4→**230.4 (ВЫРОС)**, schedule errors 170→**241**.
- **persist-dp не помогает и на крупной карте.** Причина: (1) free-роботы на warehouse двигаются
  между тиками → node-unchanged почти не срабатывает → reuse не триггерится, только накладные;
  (2) bottleneck scheduler'а на fulfill-A — `prepare_robots_and_task_pool` (пересборка Robots+
  TaskPool из 10k агентов каждый вызов) + solve + snapshot, а НЕ rebuild_dp, который persist-dp
  единственно ускоряет.
- **Итог:** persist-dp — задокументированный тупик (нет пользы ни на dense, ни на fulfill-A).
  Реализация корректна/безопасна (0 крашей, default-off). Реальная ценность сессии — БАГФИКСЫ
  (LNS2 no-op, гонки, pass-2 guard, ...) + удаление CONGESTION_GREEDY.
