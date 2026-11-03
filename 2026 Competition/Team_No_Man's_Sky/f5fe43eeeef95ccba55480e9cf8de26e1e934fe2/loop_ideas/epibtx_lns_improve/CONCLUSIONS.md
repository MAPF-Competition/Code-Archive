# EPIBTX_LNS / PEPIBTX_LNS — выводы кампании (2026-06-16/18)

## TL;DR

Цель — улучшить **EPIBTX_LNS** (inner solver флагмана **PEPIBTX_LNS**, best-of-N
портфель) на fulfill через изменения **рекурсии `try_build`** (push-chain).

- Пробовали 2 рычага рекурсии: **глубина push-chain (`revisit`)** + **разрешение
  ≥2-агентных коллизий через conflict-граф (`multi-conflict`, идея из статьи)**.
- **Снапшот one-step score: +9.7% fulfill-A / +2.3% dense** — выглядело как win.
- **Lifelong throughput (`numTaskFinished`, реальная метрика): −5.5% fulfill-A** — РЕГРЕССИЯ.
- **ГЛАВНЫЙ ВЫВОД: снапшот-стенд (HM-only, одношаговый objective) — ГЕЙМАБЕЛЬНЫЙ
  прокси, НЕ throughput.** Оба рычага улучшают one-step objective, но снижают
  число финишированных задач. **Валидировать только lifelong.**
- Дефолт **откатан** на safe (`revisit=10`, multi-conflict off). Фича + флаги
  остались в коде **default-off**. Флагман байт-в-байт прежний.

## Результаты — снапшот vs lifelong (полная инверсия)

**Снапшот (one-step EPIBTX-objective, HM-only, 100 сэмпл-тиков), новое vs старое:**

| карта | старое | новое (rev20+multi b10000) | Δ |
|---|--:|--:|--:|
| fulfill-A | 896528 | 983260 | **+9.7%** |
| fulfill-B | 711470 | 743834 | **+4.6%** |
| dense (Σ 8 карт) | 166683 | 170498 | **+2.3%** |
| simple | — | — | ~0 |

**Lifelong (`numTaskFinished`, fulfill-A, 10000 тиков, plan_budget=5000мс):**

| конфиг | --parallel 2 (чисто, load 43) | --parallel 4 (oversub, load 141) |
|---|--:|--:|
| старое (rev10, mc0) | **21099** | 18522 |
| multi-only (rev10, mc1) | 20760 (−1.6%) | 17424 (−5.9%) |
| revisit-only (rev20, mc0) | 20501 (−2.8%) | 18371 (−0.8%) |
| новое (rev20, mc1) | **19947 (−5.5%)** | 17894 (−3.4%) |

**Снапшот +9.7% → throughput −5.5%.** Оба рычага на throughput стэкаются в МИНУС
(на снапшоте — в плюс). На чистом CPU регрессия БОЛЬШЕ (−5.5% vs −3.4%): больше
CPU → планер делает больше вредной работы (глубже цепочки, больше multi-резолюций)
→ хуже throughput.

## Ключевые уроки

1. **Снапшот HM-only one-step score НЕ предсказывает throughput** для этих рычагов.
   План с бóльшим objective ≠ больше финишей: лишняя per-tick работа + multi-
   резолюции создают больше churn/congestion на горизонте.
2. **Глубже revisit вредит throughput** (−2.8% соло), хотя на снапшоте «помогал».
3. **multi-conflict вредит throughput** (−1.6% соло), хотя снапшот давал +большую часть.
4. **Lifelong тайминг:** PEPIBTX_LNS в STEP-режиме НЕ спиннит до полного
   plan_budget — симулятор продвигается, планер делает ограниченную работу за шаг.
   Реально ~24 мин/ячейка fulfill-A (не 14ч, как я ошибочно оценил из budget×ticks).
5. **plan_budget таблицы (eval):** fulfill-A=5000мс/тик, fulfill-B=900мс/тик
   (sim_ticks 30000/20000 — но тест всегда 10000 через --steps).
6. **Снапшот-генерация использует ДЕФОЛТНЫЙ бюджет** (~417/260мс), не табличный
   5000/900 → снапшот ещё и по бюджету не репрезентативен для lifelong.

## Что НЕ работает (не пере-пробовать на fulfill/PEPIBTX_LNS)

| рычаг | снапшот | lifelong throughput | вердикт |
|---|---|---|---|
| revisit 10→20/50 | + | **−2.8%** | вредит |
| multi-conflict (conflict-граф) | + | **−1.6%** | вредит |
| recursive multi (nested) | −10% снапшот | — | сильно вредит |
| annealing / threshold-accept | no-op (нет плато) | — | бесполезен на fulfill |
| op-order randomization | вред (−2.3%) | — | вредит |
| RAND_REVISIT / PRUNE_PROB | шум | — | бесполезен (портфель насыщен) |
| MULTI_CONFLICT в base greedy | −42.8% снапшот | — | сильно вредит (бюджет) |
| portfolio mode-1 shared-dp | +0.8% снапшот, SYNC-only | не доходит до STEP | не шиппится |

## Состояние кода (после кампании)

- **Флагман: `revisit=10`, multi-conflict default-off** (committed 552d39bd +
  откат uncommitted дефолт-правок). Безопасный, прежний.
- В коде остались **default-off** флаги/фичи (для будущих экспериментов):
  `LORR_LNS_MULTI_CONFLICT` (+`_MAX_ATTEMPTS`), `LORR_LNS_ANNEAL_TOL`,
  `LORR_LNS_RAND_OP_ORDER`, `LORR_EPIBT_REVISIT` (config), реплей-поддержка
  PEPIBTX_LNS в `tools/epibtx_replay.cpp`.
- `scripts/epibtx_snapshot_bench.py`: dense-группа расширена до 8 карт (maze-A/B,
  room-A/B, rand-A/B/C/D) — полезно, оставлено.

## Методологический вывод для будущего

**Снапшот-стенд EPIBTX (HM-only, одношаговый objective) — быстрый сигнал качества
поиска, но НЕ прокси throughput для рычагов, меняющих сколько/как глубоко планер
оптимизирует за тик.** Любое «улучшение», поднимающее one-step score за счёт
бóльшей per-tick работы, ОБЯЗАНО проверяться на lifelong `numTaskFinished` ДО
коммита в дефолт. Здесь снапшот соврал на +9.7% при реальных −5.5%.
