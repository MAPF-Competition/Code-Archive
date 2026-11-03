# EPIBTX_ASTAR — EPIBTX с A*-перебором операций ВНУТРИ рекурсии

Это **прям EPIBTX**: вся рекурсия `build_impl` (push-chain, priority inheritance,
backtracking, used_pos/used_edge резервации) наследуется ПОД КОПИРКУ. Единственное
отличие — **источник кандидат-операций**, которые перебирает рекурсия: вместо
статического пула `robot_desires[r]` (предпосчитан до solve, сортировка по smart_dist)
кандидаты генерятся A*-перебором ВНУТРИ рекурсии, который ВИДИТ текущую таблицу
резерваций (`used_pos`/`used_edge`, уже заполненную более приоритетными агентами на
момент планирования r).

## Реализация (минимальная, хирургическая)
- `EPIBTX::build_impl` перебирает `build_candidates(r)` — protected **виртуальный**
  хук (epibtx.hpp). База EPIBTX: возвращает `robot_desires[r]` const-ref (без копии →
  флагман байт-в-байт). См. epibtx.hpp + epibtx_build.cpp:177.
- `EPIBTX_AstarOps : public EPIBTX` ([epibtx_astar.hpp](../../src/planner/epibtx_astar/epibtx_astar.hpp))
  переопределяет ТОЛЬКО `build_candidates(r)`: перебирает валидные операции
  (`validate_path`+`primitive_lock_allows`, как `init_robot_desires`), ранжирует
  и кэширует per-r на solve (стабильный ref переживает рекурсивные re-entry).
- **Ранжирование (env `LORR_EPIBTX_ASTAR_RANK`):** ПЕРВИЧНО всегда `get_smart_dist(r,op)`
  (= `smart_dist_dp`, congestion-aware эвристика пула: DHM + BLOCK_PENALTY + traffic —
  без неё A* предлагал «протолкнуться к цели» ops, рекурсия уходила в глубокий
  push-chain и проваливалась → WAIT). ВТОРИЧНЫЙ ключ зависит от режима — это и есть
  «A* видит live-резервации, чего пул не знает»:
  - `0` — нет (чистый `(smart_dist, op)` == пул EPIBTX, паритет-эталон);
  - `1` — `conflict_rank` (0 free / 1 single / 2 multi с текущими `used_pos/used_edge`);
  - `2` — push-friendly (single==free, штрафуем только multi-conflict — ≥2 блокеров,
    push-chain почти наверняка провалится).
- **Persistent warm-start (КЛЮЧ к паритету).** В STEP (`persistent_`) EPIBTX_ASTAR идёт
  через `epibtx_astar_persistent_round` (planner_dispatch.cpp) — owned-инстанс с тем же
  `op_inherit` / `set_inherited_seed` / inherit-bias / multi-pass, что у флагмана EPIBTX.
  Кэш кандидатов сбрасывается (`reset_candidate_cache`) перед каждым solve(). Без
  warm-start (свежий инстанс каждый тик) планер терял ~6.5% throughput — см. ниже.
- Зарегистрирован `PlannerType::EPIBTX_ASTAR` (info.hpp/cpp), make_planner persistent,
  op-пул поднят (`planner_is_epibt_family`), whitelist benchmark.py. Header-only хук.
  Флагман EPIBTX не трогает.

## Запуск (ЛОКАЛЬНО)
```
python3 scripts/benchmark.py --scenarios rand-C --planners EPIBTX_ASTAR \
    --steps 10000 --parallel 1 --threads 12 --build-jobs 12   # STEP по умолчанию
# режим ранжирования: LORR_EPIBTX_ASTAR_RANK=0|1|2 (default 0)
```

## Результаты (rand-C, STEP, 1 прогон)

### Эволюция (что чинили)
| версия | finished @10k | % EPIBTX | в чём дело |
|---|---|---|---|
| raw-DHM A*, fresh-инстанс | 12975 | 53% | A* без congestion → thrashing push-chain; нет warm-start |
| + `smart_dist` ранжирование | ~4877@2k | 94%@2k | thrashing ушёл (planned_wait 0.54→0.17), но fresh ≠ persistent |
| **+ persistent warm-start** | **24650** | **99.8%** | паритет: главный разрыв был op_inherit, не ранжирование |

### Режимы ранжирования @10k (после warm-start, 2 прогона)
| режим | run1 | run2 | avg | vs EPIBTX avg 24620 |
|---|---|---|---|---|
| EPIBTX флагман | 24706 | 24535 | 24620 | — (спред 0.69%) |
| 0 — пул-порядок | 24650 | 24114 | 24382 | 99.0% (спред **2.2%**) |
| **1 — conflict-tie** | 24621 | 24563 | **24592** | **99.9%** (спред 0.24%) |
| 2 — push-friendly | 24535 | 24630 | 24582 | 99.8% (спред 0.39%) |

**Режимы НЕРАЗЛИЧИМЫ в пределах шума** — 10k на rand-C нондетерминирован (тайминговый
plan-budget: даже флагман EPIBTX скачет 0.69% run-to-run). m0 в этих 2 прогонах
показал бóльшую дисперсию (2.2%); m1/m2 стабильнее и на avg ≈ EPIBTX. Все ≈ паритет.
Default = mode 1 (canonical reservation-aware + стабильнее).

## Выводы (честно, по коду и данным)
1. **Механизм A*-перебора в рекурсии корректен и достигает ПАРИТЕТА** с флагманом
   (99.8%). Все метрики совпали: build_reject 0.005 (was 0.094 без warm-start),
   op_accept 0.093, planned_wait 0.15, recursion_max ~4200 — агент ходит как EPIBTX.
2. **Главный разрыв был НЕ в ранжировании кандидатов, а в persistent warm-start.**
   Флагман EPIBTX в STEP — owned persistent-инстанс с `op_inherit` (plan inertia:
   `set_inherited_seed` тянет solve к прошлому плану). EPIBTX_ASTAR строился свежим
   каждый тик (`make_planner` → `FreshDelegatingPlanner`) → терял инерцию → ~6.5%.
   Добавили персистентный round → разрыв закрылся.
3. **Reservation-aware ранжирование (modes 1/2) ≈ пул, в пределах шума.** На 2 прогонах
   10k все 3 режима неразличимы (~99-100% EPIBTX); ранжирование кандидатов НЕ узкое
   место. Урок iter-0 остаётся в силе на грубом уровне: free-first как ПЕРВИЧНЫЙ ключ
   обрушивал throughput вдвое (594), т.к. подрывает push-chain — поэтому smart_dist
   держим первичным всегда, а резервации только как мягкий tie-break (нейтрально).
   Default = mode 1 (canonical reservation-aware + наименьшая дисперсия в 2-run).
4. **Где reservation-awareness МОГЛА БЫ выиграть** — не на rand-C (unlimited budget,
   рекурсия добегает), а на budget-лимитированных БОЛЬШИХ картах (fulfill/iron), где
   прунинг заведомо-мёртвых ops (конфликт с непроталкиваемым агентом) экономил бы
   recursion budget → больше агентов спланировано за тик. Это требует сервера
   (run_remote.sh) и здесь не проверялось.

**Статус: паритет.** EPIBTX_ASTAR = EPIBTX по throughput (~99-100%, все режимы в
пределах шума). «A* вместо пула» при той же smart_dist-эвристике ≈ no-op (ожидаемо —
пул И ЕСТЬ smart_dist-A*); distinctive reservation-aware tie-break на rand-C нейтрален
(не окупается, но и не вредит). Механизм-хук `build_candidates` + персистентный round
чистые и переиспользуемые для будущих экспериментов с источником кандидатов (особенно
budget-aware прунинг на больших картах, где видеть резервации могло бы реально выиграть).
