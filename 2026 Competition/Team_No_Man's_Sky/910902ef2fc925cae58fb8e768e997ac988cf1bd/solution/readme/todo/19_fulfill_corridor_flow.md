# FULFILL: динамическое направление движения в узких горизонтальных проходах

## Идея (юзер), три версии по нарастающей
1. **Majority:** смотреть агентов внутри узкого прохода и куда каждый хочет (влево L / вправо
   R); суммировать; большинству разрешаем движение, меньшинству запрещаем (штрафуем).
2. **Паттерн по порядку:** учитывать взаимное расположение, а не только сумму:
   `LLLRRR` → все ок, расходятся сами; `RRRL` → одинокий L уступает. Конфликтуют только
   встречные пары «лицом к лицу».
3. **Prefix-overlap:** брать префикс планируемого пути каждого агента, находить встречные
   наложения на отрезках и штрафовать движение навстречу потоку. «Вообще это должен делать
   TrafficFlow».

## Что есть по коду
- Статический GG для warehouse: `set_warehouse()`
  ([`environment/graph_guidance.cpp:133`](../../src/environment/graph_guidance.cpp)) —
  направления по секциям, на фактические намерения агентов не реагирует.
- **TrafficFlow уже считает нужный сигнал** ([`planner/traffic_flow/traffic_flow.hpp`](../../src/planner/traffic_flow/traffic_flow.hpp)):
  iterated best-response A*; directed traffic `traffic_in_[cell*4+dir]` (`:183-187`) и штраф
  встречки `edge_congestion_weight × traffic_in_[to][opposite_dir]` в edge-cost (`:170`).
  Версия 3 механически = усиление и донесение этого сигнала до планера.
- Каналы донесения динамики до планера (GG статичен, пересборка дорогая — не тот канал):
  - `tflow_follow` reward/penalty ([`utils/config.cpp`](../../src/utils/config.cpp),
    `LORR_EPIBTX_TFLOW_FOLLOW*`, default-off; память [[project_trafficflow_follow_service]],
    план — [`../planners/epibtx/trafficflow_redesign_plan.md`](../planners/epibtx/trafficflow_redesign_plan.md));
  - DHM — динамические штрафы в эвристике (память [[project_dijkstra_dynamic_hm]],
    [[project_partition_dhm]]; на fulfill DHM уже шипнут — [[project_dhm_fulfill_tuning]]).
- Намерение агента (L/R) дёшево доступно на стороне планера: знак ΔHM к цели у соседей /
  первый FORWARD его `robot_desires`.

## Что делать
1. **Детект коридоров (precompute):** горизонтальные сегменты ширины 1 длиной ≥ L на
   warehouse-карте (свободная клетка, стены сверху и снизу); каждой клетке — corridor id.
   Фича гейтится по `MapType::WAREHOUSE` (паттерн `*_RANDOM_ONLY`-гейтов в config).
2. **V1 (прототип, дёшево):** per-tick счётчики намерений в коридоре (Σ хочет-восток vs
   хочет-запад); доминирующему направлению проезд, встречному — штраф входа/прохода через
   DHM-penalty на рёбра коридора (реюз penalty-механики DHM) ЛИБО `tflow_follow`-penalty.
3. **V2:** отсортировать агентов коридора по x; конфликт есть только у встречных пар «лицом к
   лицу» (паттерн `R…L`); уступает меньшая группа / та, чей выход из коридора ближе. Реализация —
   штраф/деприоритизация только «уступающих», а не всего направления.
4. **V3:** усилить TrafficFlow локально: поднять `edge_congestion_weight` на рёбрах коридоров /
   прокинуть `traffic_in_`-встречку в `tflow_follow`-penalty; проверить, что `prefix_size`
   покрывает типовую длину коридора.
5. Мерить по одной версии за раз, все — default-off env-флаги.

## Диагностика до/после
Hot-wait / stuck-хитмапы внутри коридоров (подход `research_assets/` из
[guidance-свода](../guidance/graph_guidance_research.md)); доля WAIT-тиков агентов в коридорах.

## Тест-протокол
fulfill-A/B `--parallel 4 --threads 16`, 10k тиков, реальный delay, **GG ENABLE** (мерить
поверх GG — память [[feedback_test_with_gg_enabled]]); регрессия iron (тоже коридорный) и
малых карт. Vs [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md); шум fulfill 1-run
~1-3% — вывод только вне шума, максимум 2 прогона со средним и разбросом.

**Связанное:** [20_fulfill_intersection_priority.md](20_fulfill_intersection_priority.md)
(та же боль «паровозиков», другой рычаг), [`../improve_fulfill.md`](../improve_fulfill.md).
