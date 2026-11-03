# iter4 — итерация 1: B1 (random revisit) + B2 (stochastic prune), A/B на PEPIBTX_LNS rand-C

## Предусловие (сделано в прошлой сессии)
PEPIBTX_LNS починен в STEP-режиме (4 type-gate'а + рефактор runBackend mode-based + worker
`switch(planner.type)` + ASSERT). rand-C: PEPIBTX_LNS 24888 ≥ EPIBTX_LNS 24831 (flagship цел).
Коммит 22865eb8 (B1+B2 default-off) + 388ab77e (рефактор).

## Методологические находки (исправлено в плане §0 + memory)
1. **`--scenarios` ДЕДУПИТСЯ** (`_resolve_scenarios`→`_dedup`, benchmark.py:2635). Поэтому
   `--scenarios rand-C rand-C rand-C` схлопывается в ОДИН rand-C, а не 3 реплики. План §0 ошибочно
   утверждал обратное. **Реплики даёт дублирование ПЛАНЕРА** (`--planners PEPIBTX_LNS ×3` — planners
   НЕ дедупятся, benchmark.py:2736).
2. **`--env-sweep` split'ит значение по `,`** (benchmark.py:3139). Значение B1 `lo,hi` ломалось
   (распадалось на 2 невалидных арма). **Фикс: разделитель B1 сменён `,`→`:`** (`%d:%d` в
   epibtx_lns.cpp:64), default-off сохранён byte-identical.
3. **Стоимость cell:** PEPIBTX_LNS rand-C 10k тиков ≈ **16 мин** (portfolio-12 каждый tick,
   plan-budget 900ms). N арм × 3 реплики = N×3 cells / 3 параллельных. Build с нуля ≈ 24 мин.
   → держать арм мало (2-3), чтобы укладываться в ~30-50 мин.

## A/B 1: B1 × B2 (4 арма, 1 выборка, within-run / одна сборка)
`--scenarios rand-C --planners PEPIBTX_LNS --env-sweep RAND_REVISIT=off,2:20 --env-sweep PRUNE_PROB=0,0.1`
(4 арма × 1 cell; 1500 агентов, 10k тиков, plan-budget 900ms)

| арм | revisit | prune | finished | vs control | recursion_avg | solve_ms_max |
|---|---|---|---|---|---|---|
| 0 control | off | 0 | **24890** | — | 7.466 | 276 |
| 1 B2 | off | 0.1 | **24928** | +38 (+0.15%) | 6.612 | 278 |
| 2 B1 | 2:20 | 0 | **24799** | −91 (−0.37%) | 7.092 | 278 |
| 3 combo | 2:20 | 0.1 | **24997** | +107 (+0.43%) | 5.806 | 276 |

**Наблюдения:**
- Механизмы работают: prune (B2) и combo снижают `recursion_avg` (7.47→6.61→5.81) — стохастический
  prune реально режет глубину push-chain, как и задумано.
- **Эффект на throughput в пределах шума.** rand-C within-run CV ~0.5% (≈±124 tasks). Разбросы
  38/91/107 — все < 1 CV, неотличимы от шума при одной выборке.
- B1 один слегка в минус (−0.37%): random revisit∈[2,20] с min=2 даёт слишком мелкие правки в части
  инстансов.
- combo (+0.43%) > и B1, и B2 по отдельности — неаддитивное взаимодействие (random revisit +
  stochastic prune вместе дают больше разнообразия portfolio). Лучший арм, но на грани шума.

**Вердикт A/B 1:** нет чёткого выигрыша (всё в пределах ~0.5% шума) при одной выборке. combo —
единственный кандидат. Порог плана (>~1% на стабильном rand-C) НЕ преодолён. → confirming combo
×3 реплики vs стабильный control (~24889, измерен дважды: 24890 здесь + 24888 в refactor-прогоне).

## A/B 2: combo (2:20 / 0.1) ×3 реплики — ЗАВЕРШЕНО
`--scenarios rand-C --planners PEPIBTX_LNS ×3 --env-sweep RAND_REVISIT=2:20 --env-sweep PRUNE_PROB=0.1`
(1 арм × 3 реплики через дублирование планера; сборка закэширована, код не менялся)

| реплика | finished |
|---|---|
| 0 | 24912 |
| 1 | 24897 |
| 2 | 24914 |
| **mean** | **24908** (CV ~0.04%, очень тесно) |

Control ≈ **24889** (24890 в A/B 1 арм0 + 24888 в refactor-прогоне, межсборочно стабилен).
**combo − control = +19 (+0.08%) — в пределах шума.** Одиночный combo из A/B 1 (24997, +0.43%) был
ВЫСОКИМ ВЫБРОСОМ: на 3 репликах combo осел на ~24908 ≈ control.

## ВЕРДИКТ итерации 1
**B1 (random revisit 2:20) + B2 (stochastic prune 0.1) НЕ дают прироста throughput на rand-C**
(combo +0.08% на репликах, B1 один −0.37%, B2 один +0.15% — всё шум). Гипотеза «рандомизация
рекурсии добавит разнообразия best-of-12 portfolio → throughput» НЕ подтвердилась: best-of-12 уже
насыщает выгоду разнообразия; рандомизация revisit/prune меняет search-ландшафт (recursion_avg
7.47→5.81), но выбор max-score члена portfolio не транслируется в больше прибытий.
→ B1/B2 остаются **default-off** (инфраструктура knob'ов сохранена, не откатываю — no silent rollback;
разделитель `:` сделал их env-sweep'абельными). Флаги полезны для будущих экспериментов.

**Ключевой инсайт (объясняет негатив):** throughput rand-C почти НЕ реагирует на LNS-search-tweaks
(B1/B2, изменение recursion_avg). Вероятная причина — либо (а) score↔throughput слабо коррелирует
(подтверждает урок iter3: max одношагового score ≠ max прибытий), либо (б) rand-C throughput
насыщен и planner-quality не является биндящим ботлнеком. → СЛЕДУЮЩИЙ ШАГ: диагностика
чувствительности — насколько throughput rand-C вообще реагирует на качество планера
(EPIBTX greedy vs EPIBTX_LNS single vs PEPIBTX_LNS best-of-12). Если разрыв мал → rand-C насыщен,
менять тест/карту; если велик → reshape objective (track A: A2 arrive-bonus) оправдан.

## A/B 3 (ДИАГНОСТИКА чувствительности): greedy vs single-LNS vs portfolio
`--scenarios rand-C --planners EPIBTX EPIBTX_LNS PEPIBTX_LNS` (3 планера ×1, within-run)

| планер | finished | vs greedy | vs single |
|---|---|---|---|
| EPIBTX greedy (без LNS-цикла) | 20156 | — | — |
| EPIBTX_LNS single | 24818 | **+4662 (+23.1%)** | — |
| PEPIBTX_LNS best-of-12 | 25027 | +4871 (+24.2%) | +209 (+0.84%) |

**ВЫВОД (решающий для стратегии iter4):**
1. rand-C СИЛЬНО planner-чувствителен: LNS-цикл даёт +23% над greedy. Карта НЕ насыщена на уровне
   greedy — есть огромный headroom, который забирает LNS.
2. НО объектив почти выжат уже single-pass LNS: portfolio-12 (12× компьют) добавляет лишь +0.84%
   (а реплики дают ~24890-25027, т.е. +0.5% mean над single). Поиск НАСЫЩЕН.
3. → B1/B2 (разнообразие поиска поверх portfolio) дали ноль ИМЕННО потому, что поиск насыщен:
   12 инстансов уже находят near-optimum ТЕКУЩЕГО объектива. Больше/разнообразнее поиск того же
   объектива упирается в его потолок ~24940.
4. **Единственный рычаг пробить потолок — ОБЪЕКТИВ** (track A): сделать так, чтобы max(score)
   соответствовал max(throughput). Эмпирически обосновывает тезис пользователя
   «чем лучше метрика, тем лучше throughput». → СЛЕДУЮЩАЯ ИТЕРАЦИЯ: A2 (arrive-bonus) и др.
   objective-reshape, тест на PEPIBTX_LNS rand-C.
