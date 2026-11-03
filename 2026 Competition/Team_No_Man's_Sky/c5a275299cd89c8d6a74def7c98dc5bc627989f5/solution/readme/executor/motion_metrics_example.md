# Motion Metrics — пример интерпретации

Таблица по прогону `random-400 @ 2000 тиков` — 20 конфигураций
(10 планировщиков × 2 scheduler'а). Значения взяты из
[`logs/benchmark_results.csv`](../logs/benchmark_results.csv); легенда каждой
метрики — в [`motion_metrics.md`](motion_metrics.md).

Throughput идёт от **0.143** (EPIBT2_LNS/GREEDY, лидер) до
**0.041** (CAUSAL_PIBT/DEFAULT, аутсайдер).

## По метрикам

Каждая строка: **лидер** и **аутсайдер** на этом прогоне + что это говорит
про семью алгоритмов.

| Метрика | Лидер (low / high где уместно) | Аутсайдер | Наблюдение |
|---|---|---|---|
| `tst_p90` | CAUSAL_PIBT/GREEDY — 1029 | DEFAULT/DEFAULT — 1753 | У CAUSAL_PIBT значение обманчиво низкое: он закрывает мало задач, но те, что закрыл, обслужены быстро. DEFAULT разгоняется долго — у него хвост большой |
| `path_subopt_p90` | EPIBT_LNS/DEFAULT — 1.44 | EPIBT5/DEFAULT — 2.35 | **LNS прямо оправдывает своё существование**: `_LNS` варианты на обоих scheduler'ах дают самые прямые пути. EPIBT5 наоборот — срывается на первое попавшееся направление, отсюда худшая геометрия |
| `stuck_agent_pct_500t` | EPIBT5/GREEDY — 0.3% | CAUSAL_PIBT/GREEDY — 90.0% | EPIBT5 почти никого не оставляет зависшим — это его главное преимущество. CAUSAL_PIBT — 90% агентов 500+ тиков подряд не двигались. PIBT_TF тоже в красной зоне (65–67%) |
| `thr_q4_q1` | ≈1.0 — никто не попал идеально | CAUSAL_PIBT/GREEDY — 0.06 | LNS-семейство: 0.39–0.77 — деградация ожидаемая. DEFAULT/DEFAULT=1.59 — наоборот, **разгонялся всю симуляцию** (warm-up съел первую половину). CAUSAL_PIBT — встал полностью к концу |
| `congestion_share_of_wait` | PIBT/GREEDY — 0.63 | CAUSAL_PIBT и PIBT_TF — 0.77–0.79 | У PIBT-family без TF вина за простои делится: часть от симулятора, часть от алгоритма. У PIBT_TF и CAUSAL_PIBT **почти 4/5 waits создаёт сам алгоритм** — классика плохого разведения потоков |
| `dead_tick_fraction` | 0.000 — большинство LNS и EPIBT2+ | CAUSAL_PIBT/GREEDY — 0.007 | В этом прогоне почти никто целиком не встаёт — даже у худшего 0.7%. На прошлом прогоне PIBT_TF/DEFAULT показывал 0.179 — система вставала ~360 тиков подряд, тут до такого не дошло |
| `hotspot_p95_ratio` | EPIBT5/DEFAULT — 1.69 | CAUSAL_PIBT/GREEDY — 2.39 | EPIBT5 размазывает поток равномерно (низкий ratio). CAUSAL_PIBT стягивает агентов в узкие коридоры — классическое bottleneck |
| `detour_ratio_global` | EPIBT_LNS/GREEDY — 0.17 | EPIBT5/DEFAULT — 0.57 | Согласуется с `path_subopt_p90`: LNS даёт 17% overhead над BFS-оптимумом, EPIBT5 — 57%. **Trade-off виден:** EPIBT5 лучше по `stuck` (0.3% vs 21.3% у EPIBT_LNS), хуже по геометрии |
| `motion_ratio` | EPIBT5/DEFAULT — 0.278 | CAUSAL_PIBT/DEFAULT — 0.102 | EPIBT5 — самая «активная» семья (28% всех тиков — forward). CAUSAL_PIBT — 10%, вся команда в основном стоит |
| `zero_task_pct` | EPIBT2_LNS/GREEDY и EPIBT_LNS — 26% | CAUSAL_PIBT/DEFAULT — 74% | У лидера только четверть команды — мёртвый вес. У CAUSAL_PIBT 3 из 4 агентов ни одной задачи не закрыли — команда работает фактически вчетверо меньше |
| `tst_inflight_p90` | CAUSAL_PIBT/GREEDY — 933 | DEFAULT/GREEDY — 1680 | Сравнивая с `tst_p90`: у EPIBT2_LNS/GREEDY разница `tst - tst_inflight = 1474 - 1205 = 268` — задачи лежат в пуле ~270 тиков до первого касания. У DEFAULT/GREEDY разница всего 17 — **scheduler хватает задачи мгновенно, но planner ведёт их медленно** |
| `rotation_overhead` | PIBT_TF/DEFAULT — 0.57 | EPIBT/GREEDY — 1.56 | Осторожно: низкое у PIBT_TF означает «агенты не крутятся потому что и не двигаются» (65% stuck). EPIBT5=0.84 — честно низкое: реально ходит мало поворачиваясь. EPIBT/GREEDY наоборот крутится больше, чем едет |
| `util_std` | EPIBT5/GREEDY — 0.059 | PIBT/DEFAULT — 0.154 | EPIBT5 делит нагрузку равномерно между агентами. PIBT/DEFAULT «слипает» задачи на меньшинстве — при этом общий throughput (0.084) средний |
| `thr_cv` | EPIBT_LNS/GREEDY — 0.48 | CAUSAL_PIBT/GREEDY — 0.94 | LNS работает плавно (маленький CV). CAUSAL_PIBT — резкие спайки завершений (редкие агенты дотаскивают) |

## Pairwise-сравнения

### LNS vs non-LNS (тот же planner и scheduler)

| Пара | Throughput | path_subopt_p90 | detour_ratio_global | Вывод |
|---|---|---|---|---|
| EPIBT_LNS/GREEDY vs EPIBT/GREEDY | **0.131** vs 0.119 | **1.44** vs 1.71 | **0.17** vs 0.29 | LNS даёт и больше throughput, и прямее пути — без компромисса |
| EPIBT2_LNS/GREEDY vs EPIBT2/GREEDY | **0.143** vs 0.098 | **1.67** vs 1.97 | **0.28** vs 0.42 | То же — LNS улучшает всё сразу |
| EPIBT_LNS/DEFAULT vs EPIBT/DEFAULT | **0.117** vs 0.108 | **1.44** vs 1.80 | **0.18** vs 0.30 | Повторяется на DEFAULT |

**Вывод про LNS:** перестройка окрестностей всегда улучшает геометрию и **не ухудшает** throughput на random-400 — чистая победа, не trade-off.

### GREEDY vs DEFAULT scheduler (тот же planner)

| Planner | thr GREEDY | thr DEFAULT | Кто лучше? |
|---|---|---|---|
| EPIBT2_LNS | 0.143 | 0.118 | GREEDY |
| EPIBT5 | 0.120 | 0.114 | GREEDY |
| EPIBT_LNS | 0.131 | 0.117 | GREEDY |
| EPIBT | 0.119 | 0.108 | GREEDY |
| EPIBT2 | 0.098 | 0.088 | GREEDY |
| EPIBT3 | 0.104 | 0.088 | GREEDY |
| PIBT | 0.096 | 0.084 | GREEDY |
| PIBT_TF | 0.098 | 0.081 | GREEDY |
| CAUSAL_PIBT | 0.053 | 0.042 | GREEDY |
| DEFAULT | 0.109 | 0.080 | GREEDY |

**Вывод про scheduler:** GREEDY бьёт DEFAULT во всех 10 парах. Разница
3–33% throughput. **DEFAULT scheduler — чистый минус** на этом сценарии.

### Trade-off EPIBT5 vs EPIBT_LNS

Два лидерских стиля, разные профили:

| Метрика | EPIBT5/GREEDY | EPIBT_LNS/GREEDY | Комментарий |
|---|---|---|---|
| throughput | 0.120 | 0.131 | LNS чуть лучше |
| `path_subopt_p90` | 2.00 | **1.44** | LNS сильно прямее |
| `detour_ratio_global` | 0.54 | **0.17** | LNS в 3× меньше overhead |
| `stuck_agent_pct_500t` | **0.3%** | 21.3% | EPIBT5 никого не теряет |
| `motion_ratio` | **0.27** | 0.18 | EPIBT5 активнее |
| `util_std` | **0.06** | 0.09 | EPIBT5 равномернее |

**Интерпретация:** это два разных философии. EPIBT5 двигает всех
постоянно, даже кривыми путями — отсюда stuck≈0 и активность. EPIBT_LNS
перепланирует окрестности, добиваясь идеальных путей — отсюда 21%
агентов временно застаивается во время перепланирования, но те, кто
двигается, идут оптимально.

На `random-400` выигрывает LNS-подход (больше throughput), но на более
плотных картах (narrow corridors) EPIBT5-стиль может стать важнее.

## Подозрительные совпадения

`EPIBT2/DEFAULT` и `EPIBT3/DEFAULT` дают **полностью идентичные** 14 из 14
метрик (включая `throughput=0.0875`, `tst_p90=1489`, `stuck_agent_pct_500t=21.7`).
Для `/GREEDY` эти же два варианта отличаются: EPIBT3=0.104 vs EPIBT2=0.098.

Это сильный сигнал, что **EPIBT3 при DEFAULT scheduler'е сводится к EPIBT2**
(вероятно, отключённое расширение дерева зависимостей в fallback-пути). Стоит
проверить в [`solution/src/planner/epibt3/`](src/planner/epibt3/) — есть ли early-return,
ведущий в EPIBT2-ветку когда scheduler == DEFAULT.

## Правила, которые можно вывести из этой матрицы

1. **Низкий `path_subopt_p90` без проверки `stuck_agent_pct_500t` — обман.**
  Пример: PIBT_TF/GREEDY с `path_subopt=1.67` выглядит как LNS-уровень,
  но stuck=65%. Прямые пути только у тех, кто вообще двигается.

2. **`stuck_agent_pct_500t > 30%` ⇒ смотри `thr_q4_q1`.** Если он около нуля —
  система умерла и больше не оживёт. Если ≥ 1.0 — разгон только идёт.

3. **Большая разница `tst_p90 − tst_inflight_p90` ⇒ scheduler/executor
  медленные в назначении.** Пример: EPIBT2_LNS/GREEDY отстаёт по этой
  разнице (268 тиков в пуле) — улучшение scheduler'а здесь может дать
  больше throughput без трогания planner'а.

4. **`hotspot_p95_ratio > 2.3` + `congestion_share_of_wait > 0.77`** —
  связка. Узкие коридоры + самим созданные простои. CAUSAL_PIBT попадает
  в оба флага одновременно.
