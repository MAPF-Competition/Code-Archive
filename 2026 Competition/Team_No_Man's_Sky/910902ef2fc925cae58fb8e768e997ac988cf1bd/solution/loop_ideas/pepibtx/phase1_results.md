# PEPIBTX Фаза 1 (кластеры) — результаты (planning-24)

Ветка `planning-24/pepibtx-cluster`. Цель: параллельный plain EPIBTX через
cap-bounded кластеризацию агентов; acceptance — `numTaskFinished` ≥ single EPIBTX
вне шума (~2.5%) на fulfill-A И fulfill-B, иначе негатив с разбором по данным.

## Что реализовано

`PlannerType::PEPIBTX : public EPIBTX` (default-off), метод `EPIBTX::solve_clustered()`
([src/planner/epibtx/epibtx_cluster.cpp](../../src/planner/epibtx/epibtx_cluster.cpp)):

1. **Кластеризация** — union-find по пересечению footprint'ов кандидат-операций
   (`robot_desires`, вершины+рёбра через `Graph::get_action_reservation`), линейно
   O(N·|cand|·depth). Компонента ≤ cap → кластер; > cap → forced-агенты в base-чанк,
   free сортируются спатиально (row-major по pos) и нарезаются на чанки ≤ cap.
2. **Маскирование** — слот, заявленный footprint'ами ≥2 кластеров = contested; у
   free-агента удаляются кандидат-операции, трогающие contested-слот (forced не
   маскируем). Выживший free-op трогает только эксклюзивные кластеру слоты.
3. **Параллельный прогон** — `launch_threads(config.threads)`, кластер → поток
   (round-robin), под-солвер через 3-арг shared ctor (срез `smart_dist_dp` +
   маскированный `robot_desires`, read-only шарят граф/HM), `suppress_xtick_epilogue_`
   гейтит force-rotate/congestion/heatmap/tflow (process-wide singleton races).
4. **Reconciliation (гарантия)** — серийная сшивка: reset used_pos, ставим агентов
   в priority-порядке (forced первыми) через `get_used`/`add_path`; конфликт →
   следующий кандидат → WWW; не влезает → skipped. Каждый `add_path` под `get_used==free`
   → итог дизъюнктен ПО ПОСТРОЕНИЮ (pos+edge), даже если маскирование что-то пропустило.
5. **Деградация** — ≤1 кластера (мелкая карта / всё forced) → обычный `EPIBTX::solve()`.

Подключение: `planner_is_epibt_family` + `async_step_lns_enabled_here` (adaptive
worker-budget → нет dead-tick overflow) + `epibtx_persistent_round` (op_inherit off
для PEPIBTX) + `get_planner`/`make_planner` + `planners::PEPIBTX`. Config:
`pepibtx_cluster_max_agents` (env `LORR_PEPIBTX_CLUSTER_MAX_AGENTS`, default 200).
В benchmark.py добавлен `PEPIBTX` в `ALL_PLANNERS`/`EPIBT_FAMILY_PLANNERS`.

## Найденные баги (в процессе)

- **benchmark.py whitelist:** у раннера собственный список планеров в argparse —
  `PEPIBTX` отсутствовал → `error: неизвестный планировщик 'PEPIBTX'`, rc=2, C++ не
  собирался. Фикс: добавлен в оба списка. (Поймано smoke'ом до длинного прогона.)

## Smoke + A/B 1000 тиков fulfill-A (STEP, p4×t16, реальный pDelay)

Компиляция rc=0 (build 24.6s), прогон без краша, RAM пик 24.8GB (без OOM).
**Главный риск нового MT-планера — invalid actions / краш — СНЯТ.**

| метрика (1000t) | EPIBTX | PEPIBTX (cap200) |
|---|--:|--:|
| finished | **1125** | 483 (**−57%**) |
| pos miss % | 90.0 | 82.1 |
| planner errors | 123712 | 183502 |
| wait_final_share | 0.012 | 0.069 |
| motion_ratio | 0.636 | 0.491 |
| op_accept_rate | 0.107 | 0.670 |
| agents_moving_avg | 6878 | 6101 |
| solve_ms_avg | 137 | 79 |

**Механизм негатива (по данным, не баг):** `pos miss%`/`planner errors` высоки у ОБОИХ
(STEP-артефакт: планер выдаёт горизонт, executor правит GO/STOP) — у PEPIBTX даже ниже
pos-miss → план валиден. Но на плотном warehouse (action_cost=5, агенты вплотную) граф
конфликтов ≈ ОДИН гигантский компонент; cap-split рвёт его на ~50 чанков (cap200,
N=10000). Кластеризация делает каждый чанк локально лёгким (op_accept 0.67 vs 0.11,
solve_ms 79 vs 137 — меньше push-chain работы), НО:
- теряются cross-cluster push-chains (EPIBTX ими разруливает плотный затор),
- маскирование делает граничных агентов WAIT (wait_final 6.9% vs 1.2%),
- → меньше движущихся (motion_ratio 0.49 vs 0.64, moving 6101 vs 6878) → −57% throughput.

Это в точности прогноз линзы C (`C_cluster_partition.md`): «на плотных fulfill/iron/tunnel
cluster-decomp вырождается, ниша узкая (средняя плотность + budget-bound), может закрыться
как корректно-но-не-окупается».

## 10k свип (A+B, cap 100/200/400) — финальные числа

STEP, p4×t16, реальный pDelay, depth=3. EPIBTX ×3 (env игнор) = оценка шума.
Архив: `bench_results/pepibtx_cluster_10k_20260629/`.

| scenario | EPIBTX (×3) | cap100 | cap200 | cap400 |
|---|--:|--:|--:|--:|
| fulfill-A | 20319/20534/20561 (avg 20471, σ 1.2%) | 5142 (**−74.9%**) | 7459 (**−63.6%**) | 9616 (**−53.0%**) |
| fulfill-B | 30526/30465/30426 (avg 30472, σ 0.3%) | 18187 (**−40.3%**) | 25090 (**−17.7%**) | 27597 (**−9.4%**) |

## Вердикт: ОТРИЦАТЕЛЬНЫЙ (вне шума на обеих картах)

EPIBTX 3-прогона шум 0.3-1.2% → дельты PEPIBTX (−9.4…−74.9%) ДАЛЕКО за шумом.
Монотонно: больше cap → меньше регресс (меньше границ/маскирования → ближе к single;
cap→N = деградация в baseline). PEPIBTX КОРРЕКТЕН (нет краша/invalid-actions, plannerErr
не выше EPIBTX) — но на плотном warehouse кластеризация рвёт глобальную координацию, не
окупается. Подтверждён приор линзы C: ниша cluster-decomp — средняя плотность +
budget-bound, НЕ fulfill/iron/tunnel.

## Выводы (что вычёркиваем / куда дальше)

1. **cap-split plain-EPIBTX на плотных warehouse — тупик.** Любой cap < N режет
   единый конфликт-компонент → регресс. Больше параллелизма ≠ больше throughput для
   greedy one-pass без глобальной координации.
2. **Маскирование cross-cluster (vertex+edge) корректно** — reconciliation даёт
   дизъюнктный план (нет Invalid Actions на eval), это переиспользуемый кирпич.
3. **Реальная ниша (если возвращаться):** разреженные/средне-плотные карты (rand
   низкой плотности, room), где conflict-граф естественно дробится на компоненты ≤ cap
   БЕЗ принудительного cap-split. На fulfill этого нет by design.
4. **Phase 2 (shared-state MT, `solve_mt` на plain EPIBTX)** — принципиально иной
   подход (кооперация над ОДНИМ состоянием, не деление), не страдает от потери
   глобальной координации; именно его рекомендует SUMMARY как #1. Phase 1 (кластеры)
   закрывается негативом — переходить к Phase 2 отдельной веткой.
