# Smart per-tick planner — autoresearch (2026-06-22)

Цель: умный EPIBTX TICK-режим = **per-tick reservation** + **incremental plan
maintenance** (поддерживать план; при новом solve сверять прогресс агентов —
кто продвинулся, кто mid-primitive, кто in_delay — и доделывать/чинить/достраивать,
а не пересобирать cold). Превзойти plain TICK 51857, в идеале SYNC 59878 / флагман.

База: adaptive-TICK (`LORR_TICK_ADAPTIVE_COMMIT=1`, [`../tick_improve/README.md`](../tick_improve/README.md))
= 60106 (=SYNC). Open: вернуть TICK-реактивность на simple без потери commit на dense.

## Baseline (within-run, уже измерено)
plain TICK 51857 | adaptive-TICK 60106 | SYNC 59878. Noise floor within-run ~0.5%,
between-run ~1-2.5%. → все эксперименты within-run A/B (baseline-ячейка в том же билде).

## Адаптация скилла под проект
- build/bench только `run_remote.sh` (serial, один build-каталог) → НЕ git-worktree
  параллельные билды; эксперименты последовательны.
- within-run A/B (env-sweep baseline+variant в одном билде) вместо 3 раздельных прогонов.
- default-off, флагман STEP байт-в-байт.

## Лестница экспериментов
- **E1 (зонд, без кода):** adaptive-TICK × `reservation_mode{0,1}` × `inherit_bonus{4,16}`.
  Проверяет (a) per-tick reservation и (b) силу plan-inertia (warm-start) на новом режиме.
- **E2+ (код):** incremental plan maintenance — warm-start solve сдвинутым прошлым планом,
  repair только разошедшихся агентов, delay-aware hold. Дизайн — агенты ниже.

## Ideation (агенты, по коду)
- **per-tick reservation (`reservation_mode=1`):** конфликт-чек по тик-слоту, а не
  по op-depth → «паровозик» через узкое место в разные тики. Wired но degraded
  (нет multi_conflict, MT-LNS падает в single-thread под mode 1). Поправка к
  агенту: simple/tunel/dense НЕ Δ=1 (agentMaxCounter 10/5/3-10) → mode 1 НЕ
  вырожден на них. Дефолт 0.
- **plan-maintenance:** прошлый план сейчас несётся ТОЛЬКО как soft-bias
  (op_inherit, сбрасывается после pass 1). `skipped_init_[r]` — готовый примитив
  «заморозить агента» (резерв + не пере-оптимизировать), уже используется.
- **Variant A (лучший gain/diff):** пиннить non-diverged агентов к ИНАСЛЕДОВАННОМУ
  (оптимизированному) op, re-optimize только diverged. Чинит провал iter2 (там
  морозили к ГРИДИ seed mid-primitive). Hook: init_seed_desires Pass 2.
- Variant B: delay-hold (держать committed план для in_delay). C: divergence-gated
  partial re-solve (потолок выше, риск каскада un-pin). D: keep inherit bias через
  все passes (дёшево, низкий потолок).

## Результаты
### E1 — adaptive-TICK × reservation_mode{0,1} × inherit_bonus{4,16} (within-run)
| res,inh | Σ29 | Δ vs adaptive-TICK 60018 |
|---|---:|---:|
| 0,4 (base) | 60018 | — |
| 0,16 | 59741 | −0.5% |
| 1,4 | 59394 | −1.0% |
| 1,16 | 60423 | +0.7% |

**Всё в пределах шума (~0.5%).** Per-tick reservation и сильнее soft-inherit
нейтральны на мелких (soft-bias всё равно сбрасывается). Рычаг — HARD selective
maintenance (Variant A, E2).

### E2 — Variant A: hard_inherit{0,1} — КАТАСТРОФА
| config | simple | tunel | dense | Σ29 | Δ |
|---|---:|---:|---:|---:|---:|
| adaptive-TICK (base) | 1003 | 4804 | 54183 | 59990 | — |
| + hard_inherit | 249 | 100 | 4654 | **5003** | **−91.7%** |

Туннели → почти 0 (tunnel-12: 521→1). **Архитектурный провал, не тюнинг.**
Причина: `inherited_seed_[r]!=0` = op PATH-feasible, НЕ «ведёт к ТЕКУЩЕЙ цели».
Агент, завершивший задачу, получает новую цель; унаследованный op указывает на
СТАРУЮ. Пиннинг таких + skipped_init_ (нет re-opt) → флот тянет stale-планы →
дедлок. Откатил флаг.

## ВЫВОД autoresearch (честный)
**Направление «maintain/freeze/incremental-repair» несовместимо с EPIBTX.** Три
решающих негатива одного рода: executor carryover −23%, solver freeze −5%, hard
inherit −92%. Корень: **EPIBTX не может дёшево определить, хорош ли ещё
унаследованный план агента, не пере-оптимизировав его** — оценка HM/smart_dist И
ЕСТЬ оптимизация. «Заморозить non-diverged, чинить diverged» требует отделить
«проверку плана» от «re-opt», чего в priority-joint-solve нет.

**Что работает = whole-fleet joint re-opt каждый solve.** adaptive-commit уже
довёл это до потолка: TICK +17% = SYNC. Это И ЕСТЬ «поддержание плана» в
совместимой с EPIBTX форме (commit между boundary + re-solve всего флота на
boundary). per-tick reservation (`reservation_mode=1`) — нейтрален на мелких (E1),
рычаг только для Δ>1 corridor-flow (fulfill), и там ломает MT-LNS.

**Чтобы реально сделать incremental-repair** нужен ДРУГОЙ солвер (windowed/anytime
с дешёвой per-agent plan-validity проверкой и локальным repair, типа PIBT-окна
или LNS-neighborhood по diverged-агентам), а не freeze поверх EPIBTX. Это крупная
работа (новый PlannerType), не флаг.

### E3 — adaptive-TICK на EPIBTX_LNS (LNS = правильная форма maintain+repair) — WIN
| EPIBTX_LNS mode | simple | tunel | dense | Σ29 |
|---|---:|---:|---:|---:|
| **adaptive-TICK·LNS** | 1166 | 5474 | 65609 | **72249** |
| SYNC·LNS (ref) | 1180 | 5418 | 64447 | 71045 |

**adaptive-TICK·LNS = 72249 ≈ глобальный максимум** (кампания LNS·SYNC=72285),
здесь даже слегка бьёт SYNC·LNS (+1.7%, на грани шума). Прогресс TICK:
plain EPIBTX 51857 → adaptive EPIBTX 60106 → **adaptive LNS 72249 (+39%)**.

**Это и есть реализация замысла «поддерживать план + чинить изменившееся».** LNS
держит incumbent и destroy-repair только ОКРЕСТНОСТЬ (разошедшихся/конфликтных),
не резервируя весь флот наперёд → не коллапсирует (в отличие от pre-seed −77% и
hard-inherit −92%). Команда:
`--planners EPIBTX_LNS --env-sweep LORR_PLANNER_MODE=TICK --env-sweep LORR_TICK_ADAPTIVE_COMMIT=1`.

## ФИНАЛ autoresearch
Твой дизайн (planner держит план, сверяет прогресс, достраивает) корректен — но НЕ
как pre-seed в EPIBTX hill-climb (там −77% коллапс, насыщение резерва). Правильная
форма = **LNS** (maintain incumbent + repair neighborhood). adaptive-TICK·LNS
доводит TICK-режим до 72249 = уровень лучшего инструмента проекта. Дальше: тюнить
LNS-neighborhood под per-tick (divergence-driven destroy) — но базовый выигрыш уже
взят рабочей инфраструктурой.

### E4 — валидация EPIBTX_TICK + maintenance на simple+tunel+dense
| config | simple | tunel | dense | Σ29 |
|---|---:|---:|---:|---:|
| EPIBTX_TICK plain | 968 | 3735 | 31660 | 36363 |
| EPIBTX_TICK + commit | 883 | 2832 | 40147 | 43862 |
| EPIBTX_TICK_MICRO (inherit) | 941 | 2929 | 30930 | 34800 |
| EPIBTX_TICK_MICRO + commit | 901 | 2706 | 42082 | **45689** |

**Выводы:**
1. **EPIBTX_TICK — слабая база**: 36363 ≪ EPIBTX·TICK 51857. Per-tick reservation
   не помогает на этих картах (рычаг только для Δ>1 corridor-flow на fulfill).
2. **commit стабильно помогает и тут** (+20%, dense 31660→40147) — принцип
   «держать план» подтверждается на любой базе (EPIBTX_TICK +20%, EPIBTX +17%, LNS).
3. **Inheritance (MICRO) сам по себе вредит/плоско** (34800 < 36363); с commit
   лучшая EPIBTX_TICK-конфигурация = **45689** — но это всё равно ≪ adaptive-TICK
   на EPIBTX (60106) и ≪ на EPIBTX_LNS (72249, глобальный максимум).

**Итог валидации:** «умный per-tick планер с поддержанием плана» на базе
EPIBTX_TICK — тупик (45689). База решает: EPIBTX_TICK < EPIBTX < EPIBTX_LNS.
Лучшая реализация замысла = **adaptive-TICK на EPIBTX_LNS = 72249** (commit =
поддержание + LNS = maintain-incumbent-repair-neighborhood).
