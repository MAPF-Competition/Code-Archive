# EPIBTX multi-conflict resolver (bounded multi-dependency backtracking)

> **Статус: реализован, env-gated, default OFF. НЕ помогает warehouse — оставлен выключенным.**
> Порт механизма EPIBT5 во флагман EPIBTX. Дата: 2026-06-02.

## Что это

EPIBTX (как и базовый EPIBT) при выборе операции вызывает `get_used(r)`:
- `-1` → клетка свободна, op принимается;
- `to_r` (один робот) → priority-inheritance push-chain (рекурсивный `build_impl(to_r)`);
- **`-2` → op конфликтует с ≥2 РАЗНЫМИ роботами → op просто ПРОПУСКАЕТСЯ** (`op_multi_conflict_skip_run_++`).

На fulfill (warehouse) **`multi_conflict_skip = 0.61–0.67`** — 2/3 рассматриваемых op режутся
этим случаем (= «паровозики»: в коридоре лид F(X→Y) и хвост F(Z→X) оба претендуют на X на одном
depth → второй reject). Колонна агентов невозможна.

**Резолвер** (порт `EPIBT5` "bounded multi-dependency backtracking"): при `-2` собирает ВСЕ
блокеры (`collect_conflicts`), и если все вытесняемы — реплонирует их совместно
(`build_multi_conflict`: snapshot → remove все блокеры + add r → рекурсивно build каждый блокер →
rollback при неудаче). «Толкает весь поезд».

## Реализация (env-gated, default OFF)

- **`LORR_EPIBTX_MULTI_CONFLICT`** (default **0/OFF**) — мастер-переключатель. При OFF EPIBTX
  байт-в-байт baseline (вставки чисто аддитивны, +417/−0; `journal_*` хелперы no-op при
  `!in_multi_txn_`).
- `LORR_EPIBTX_MULTI_MAX_DEPS` (default 4) — макс. размер dependency-множества (overflow → skip).
- `LORR_EPIBTX_MULTI_MAX_ATTEMPTS` (default 32) — макс. число multi-резолюций на build (bound рекурсии).
- **Инкрементальный undo-журнал** вместо EPIBT5 full-snapshot (тот копирует матрицы used_pos/used_edge
  ~590КБ на попытку → O(матрицы), убивает fulfill). Журнал = O(работы): логирует записи в
  used_pos/used_edge/desires/visited + checkpoint cur_score, reverse-LIFO откат. Ревью PASS 8/8.
- **Точки:** [`epibtx.cpp:894`](../../../src/planner/epibtx/epibtx.cpp) (граф в build_impl :1126),
  `collect_conflicts`/`build_multi_conflict`/`rollback_multi_undo` (там же),
  reference [`epibt5.cpp:243,557`](../../../src/planner/epibt5/epibt5.cpp),
  config [`config.hpp:1189`](../../../src/utils/config.hpp) / [`config.cpp`](../../../src/utils/config.cpp).
- ⚠ В `EPIBTX_LNS::try_build` (LNS-итерации) резолвера НЕТ — там своя функция, тоже skip'ает `-2`.
  При LNS+MC резолвер работает только в baseline-solve (seed). Порт в try_build НЕ сделан (не оправдан, см. ниже).

## Результаты (off-vs-on @10000 ticks, delay enable, STEP)

### Standalone (LNS off):
| карта | off | on | Δ | примечание |
|---|---:|---:|---:|---|
| **fulfill-A** (10k) | 10799 | 10805 | **+0.06%** паритет | wait_share 0.205→0.180, congest 0.931→0.923 |
| **fulfill-B** (5k) | 19589 | 19110 | **−2.3%** | wait_share 0.150→0.138, congest 0.906→0.899 |
| ~~tunnel (sum)~~ | ~~3636~~ | ~~3848~~ | ~~**+5.8%**~~ | ⚠ pre-STEP-fix артефакт — НЕ воспроизводится, см. ниже |
| ~~random (rand-B/C/D)~~ | ~~23200~~ | ~~+2.8% → **+8.3%** (deps=8)~~ | ~~rand-C +14%~~ | ⚠ pre-STEP-fix артефакт — НЕ воспроизводится, см. ниже |
| room-A/B | — | +0.7% / +2.2% | слабо + |
| maze / simple | — | шум ±2% | — |

### С LNS (LORR_ASYNC_STEP_LNS=1):
| карта | LNS-only | LNS+MC | Δ |
|---|---:|---:|---:|
| fulfill-A | 13998 | 13273 | **−5.2%** |
| fulfill-B | 23718 | 23088 | **−2.7%** |

## Вердикт

**MC не помогает warehouse НИ в какой конфигурации** (standalone: A паритет, B −2.3%; с LNS:
A −5.2%, B −2.7%). Во всех случаях **wait_share падает** (механизм реально резолвит паровозики),
но **throughput не растёт / падает, а congestion почти не двигается**. Причина: warehouse-боттлнек
**execution-level**, не plan-level — в STEP исполняется только step-1 многошагового плана, поэтому
разрешение «поездов» в плане контрпродуктивно (план с меньшим wait исполняется хуже). Порт в
`try_build` не оправдан (добавит больше того же вреда).

**⚠ ПОПРАВКА (git `c8931c6`, 2026-06-06):** ранее заявленные **tunnel +5.8% / random +3–8%**
оказались **артефактом pre-STEP-fix поведения** (замеры от 2026-06-02 шли в STEP+неявный LNS, ДО
STEP-фикса `6a3c357`). После ре-валидации в актуальных чемпион-режимах MC **net-negative везде**:
**SYNC tunnel −1.4%, SYNC maze-A/B+room-A/B+rand-A/B/C/D −3.4%, STEP tunnel −6.9%** — ни одного воспроизводимого выигрыша.
Подробности и таблица — `loop_ideas/multi_conflict_champion_modes.md` (pruned, в git-истории).
То есть MC — **подтверждённое не-улучшение**, а не «реальное train-topology улучшение».

**Решение:** оставлен **env-gated default OFF** (`config.hpp:940` `multi_conflict = false`). Флагман
не изменён. Фича сохранена как код-референс резолвера паровозиков + как подтверждение, что
**warehouse требует execution-level фикса** (per-tick reservation D2 / traffic-flow guidance), а не
plan-level multi-conflict resolution.

**Не повторять:** «multi-conflict resolver как выигрыш» — проверено, net-negative во всех текущих
режимах (warehouse, tunnel, maze-A/B+room-A/B+rand-A/B/C/D, random); plan↛throughput при STEP step-1.
