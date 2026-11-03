# S-track fulfill-A/B: spatial-spread (scheduling-22 exploration, 2026-07-11)

Карта обеих — warehouse_long_corridor_large (140×500, 55% free, длинные горизонтальные коридоры).
fulfill-A/B различаются плотностью агентов/задач. Фрейм S-track, env-off ANF (override: fA=0.6, fB=0.8),
p4×t16, 10k, real delay, PULL_JSON=0.

## R1 — spread A/B @submission-throttle (2026-07-11)
| карта | ANF | spread=0 | spread=48 | Δ |
|---|---:|---:|---:|---:|
| fulfill-A | 0.6 | 943 (ГРИДЛОК) | 5613 | +495% |
| fulfill-B | 0.8 | 11102 | 11024 | −0.7% (нейтр.) |

fulfill-A: spread=0=943 = бимодальный гридлок @0.6; spread=48 вытащил (×6), congestion_share тот же
(0.979) но throughput ×6 = тот же orz-механизм (параллельные коридоры). fulfill-B: нейтрально (открыто,
не гридлочит при 0.8). ⚠ Локаль fulfill-A @0.6 бимодальна, eval@0.6=12604 (без гридлока) → magnitude
не репрезентативен. → R2 повтор для 2-run (бимодальность).

## R2 — повтор (2026-07-11): коллапс ДЕТЕРМИНИРОВАН
R1=R2 байт-в-байт (943/5613/11102/11024) → агрегат Σ репродуцируем (фикс. delay-seed).
**Диагноз коллапса fulfill-A @0.6 spread=0 (по метрикам):** DEATH-SPIRAL шедулера.
- `background_time_limit_ms=1000`, `persist_dp=0` (dp с нуля каждый solve).
- fulfill-A spread=0: `rebuild_dp=999ms` (=весь бюджет, рвётся по дедлайну 3104×) →
  `solve_phase=2ms` → `hungarian_share=0` (0 назначений) → гридлок → free-пул растёт 7168 →
  ещё медленнее → 943. spread=48: rebuild_dp=590 → solve 118 → hung 0.86 → 5613.
- fulfill-B: rebuild_dp=76ms (влезает) → hung 0.99 → нет коллапса (11102).
Тот же класс, что iron=0 (project_lazy_opmap_persolve_rebuild_iron). Фикс-гипотеза: persist_dp=1.

## R3 — persist_dp × spread + ПОВОРОТ: коллапс НЕДЕТЕРМИНИРОВАН (2026-07-11)
| persist_dp | spread | finished | hung_share | rebuild_dp |
|---|---:|---:|---:|---:|
| 0 | 0 | 6106 | 0.93 | 600 |
| 0 | 48 | 5864 | 0.91 | 555 |
| 1 | 0 | 4099 | 0.62 | 717 |
| 1 | 48 | 6141 | 0.93 | 569 |

persist_dp=0 spread=0 = 6106 (не 943 как R1!) → **коллапс 943 НЕДЕТЕРМИНИРОВАН** = гонка
многопоточного rebuild_dp (threads 16, BACKGROUND): по таймингу rebuild иногда съедает весь
1000ms-бюджет (hung 0 → спираль → 943), иногда влезает (600ms → 6106). Метастабильно.
(R1=943, R3=6106 при том же конфиге. «R2=R1» был артефакт — R2 не дорос.)
spread=48 СТАБИЛИЗИРУЕТ (5864/6141 без коллапса). persist_dp=1 не рычаг (4099). Реальный
fulfill-A @0.6 ≈ 6000, коллапс 943 = метастабильный сбой. Фикс: rebuild_budget cap (детерм.) → R4.

## R4 — rebuild_budget cap свип (2026-07-11) — ✅ ФИКС РАБОТАЕТ
fulfill-A @0.6, spread=0, sweep `PERSIST_DP_REBUILD_BUDGET_MS=0,300,500,700`.

| rebuild_budget | finished | hung_share | rebuild_dp |
|---|---:|---:|---:|
| 0 (без капа) | 2928 | 0.52 | 768 |
| 300 | 5949 | 0.95 | 302 |
| 500 | 5964 | 0.96 | 497 |
| 700 | 5979 | 0.97 | 586 |

Кап → стабильно ~5960; без капа метастабильно (сэмплы budget=0: 943/2928/6106, разброс 6.5×).
**Корень fulfill-A «аномалии»:** гонка многопоточного rebuild_dp (threads16 BG) иногда съедает весь
1000ms-бюджет → hung_share=0 → death-spiral (943). Кап гарантирует solve'у время → hung 0.95+ →
детерминированно стабильно. Реальный fulfill-A @0.6 ≈ 6000 (не 943). Свит-спот плоский 300–700 → 500.
Кап таргетный: не бьёт карты где rebuild влезает (fulfill-B rebuild=76ms). Рекоменд: вшить =500.

## Exp1 — throttle-свип fulfill-A С КАПОМ 300 (2026-07-11)
Кап 300 (дефолт вшит), sweep `ANF=0.5,0.6,0.7,0.8`. Все hung_share 0.94-0.96, коллапса НЕТ.

| ANF | finished |
|---|---:|
| 0.8 | 5062 |
| 0.7 | 5556 |
| 0.6 | 5742 |
| 0.5 | **6115** |

fulfill-A хочет агрессивный throttle (monotonic ↑ при ↓ANF). Оптимум ≤0.5. Кап разблокировал
безопасный свип ниже 0.5 (раньше 0.4=516 гридлок). → Exp2 свип 0.3/0.4/0.45/0.5.

## Exp2 — нижний throttle-свип fulfill-A С КАПОМ (2026-07-11)
Кап 300, sweep `ANF=0.3,0.4,0.45,0.5`. Все hung 0.96-0.97, стабильны.

Полная кривая (Exp1+Exp2): ANF 0.3=5506 / 0.4=5674 / **0.45=6167** / 0.5=6097 / 0.6=5742 / 0.7=5556 / 0.8=5062.
**Локальный пик ≈ 0.45–0.5 (~6150), плоский.** Кап сделал все throttle стабильными (нет коллапса) —
главный transferable-выигрыш. → Exp3 spread на пике (@0.5, zone 0/16/32/48; warehouse 140×500).

## Exp3 — spread zone-свип fulfill-A @0.5 cap300 (2026-07-11)
| zone | finished |
|---|---:|
| 0 | **6243** |
| 16 | 5925 |
| 32 | 5963 |
| 48 | 5965 |
Вердикт: **spread НЕ помогает на fulfill-A** (spread=0 лучший, −4.5% с spread). orz-специфичен
(разреженные коридоры); открытый warehouse (55% free) не кучкуется. Не общий рычаг.

## fulfill-A задачи: ~50% two-waypoint → SJF/source_weight РЕАЛЬНЫ (2026-07-11)
tasks histogram: 50058×1-waypoint + 49942×2-waypoint (pickup→delivery). task_metric>0 для половины →
task_metric_weight (SJF) и source_weight — рычаги (в отличие от orz all-single-waypoint no-op). → Exp4 SJF-свип.

## Exp4 — SJF-свип fulfill-A @0.5 cap300 (2026-07-11)
| task_metric_weight | finished | hung_share |
|---|---:|---:|
| 1 | **6199** | 0.96 |
| 2 | 6014 | 0.96 |
| 4 | 5761 | 0.86 |
| 8 | 5554 | 0.91 |
Вердикт: **SJF negative** (снижает service_ticks, но искажает assignment, hung↓ → total↓). default best.

## ИТОГ improvement-кампании fulfill-A (Exp1-4, 2026-07-11)
- ✅ **rebuild_dp cap 300 = главный рычаг** (стабильность: 943-метастабильный коллапс → ~6200 детерм.).
- throttle пик 0.45-0.5 (~6200), +8% над override 0.6.
- spread negative (открытый warehouse), SJF negative (искажает assignment).
- Вывод: fulfill-A congestion/movement-bound, scheduler assignment уже оптимален (hung 0.96);
  реальный рычаг = стабильность (cap), не throughput-tweaks. Рекоменд: throttle 0.6→0.5.

## fulfill-B throttle-свип (2026-07-11)
| ANF | 0.4 | 0.5 | 0.6 | 0.7 | 0.8(R1) |
|---|---:|---:|---:|---:|---:|
| finished | 9692 | 10695 | **11294** | 10833 | 11102 |
Плато 0.6-0.8 (~11100-11300), пик 0.6 маргинально (в шуме). Override 0.8 в плато — оставляю
(eval-validated). rebuild влезает (125-233ms), hung 0.99, коллапса нет → кап НЕ нужен. spread/SJF
будут негативны (та же open warehouse). Значимого рычага нет: congestion-bound, scheduler оптимален.
