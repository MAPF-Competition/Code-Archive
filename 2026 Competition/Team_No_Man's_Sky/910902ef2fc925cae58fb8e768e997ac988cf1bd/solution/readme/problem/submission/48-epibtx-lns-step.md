[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #48 — `a7dc968` «submission: флагман planner.type EPIBTX → EPIBTX_LNS (тест в eval)» — **🏆 НОВЫЙ ФЛАГМАН 9.258 (1-е); 2 NEW LH fulfill-B 72729 + rand-A 17240; iron LH потерян конкуренту**

- **Конфиг:** planner.type с plain **EPIBTX** на **EPIBTX_LNS** (single-thread LNS destroy/repair), режим STEP, на дефолтном plan-budget. Локально LNS дал **+15-16% над plain EPIBTX на fulfill** (A 22853 vs 19732, B 34908 vs 30185), **+19% малые** (simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D).
- **🏆 Total: 9.258 (1-е) — НОВЫЙ ФЛАГМАН**, обогнал #41 (актуализ. 9.197 после iron-обрушения) и #44 (9.151). Рекорд относительного score; tasks 214996 (2-й по tasks после #41 215311).
- **🏆🏆 2 NEW LH: fulfill-B 72729** (побил #46 70153; fulfill-B LH #46→#48) **+ rand-A 17240** (побил #39 14593, **+18%**; rand-A LH #39→#48). LNS-в-STEP резко поднял warehouse-B и random-open vs прошлого LNS-флагмана #41 (rand-A 11860→17240, fulfill-B 69980→72729).
- **🚨 iron LH ПОТЕРЯН:** #48 iron 76739/0.845 → конкурент рванул iron-max 81835→≈90815 (+11%, побил наш #47-рекорд). **iron-скоры ВСЕХ наших сабов −10%** (#47 1.000→0.901, #41 0.971→0.875, #43 0.996→0.898) → именно это просадило прошлого флагмана #41 с 9.454 до 9.197. iron #48 (76739) ниже plain-рекорда #47 (81835) — LNS медленнее на 10K-агентной карте.
- **★ NEW best (не LH):** maze-A 189 (побил #45 186), room-B 909 (побил #45 897). bos 7279/0.594, fulfill-C 8353/0.479 — слабые (#43/#28 держат ★).
- **⚠ LNS budget-bound** (выжигает plan-budget каждый call) → на крупнейших eval-картах под лимитом риск не успеть. Откат: type=EPIBTX (plain) или PEPIBTX_LNS (портфель). `[Invalid Schedules]` orz; `[Invalid Actions]` 10/11 (чисто maze-A).
- **Verdict:** **EPIBTX_LNS в STEP — текущий оптимум по combined total** (warehouse-B/rand-A LH перевешивают потерю iron). Апсайд: добрать iron (конкурент 90815 — нужен plain-режим/больше budget) + fulfill-A/C/bos. **POTENTIAL = 10.259.**

## Сводка «что принёс»

Что принёс #48 (EPIBTX → EPIBTX_LNS, mode STEP, дефолтный budget — новый флагман):
- **Конфиг:** planner.type с plain **EPIBTX** на **EPIBTX_LNS** (single-thread LNS destroy/repair) в режиме STEP, на дефолтном plan-budget. Локально LNS дал +15-16% над plain EPIBTX на fulfill (A 22853 vs 19732, B 34908 vs 30185), +19% на малых (simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D).
- **🏆 НОВЫЙ ФЛАГМАН: Total 9.258 (1-е место)** — обогнал #41 (актуализ. 9.197), #44 (9.151). Рекорд по относительному score; tasks 214996 (2-й после #41 215311). Прорыв за счёт rand-A + fulfill-B LH.
- **🏆🏆 2 NEW LH:** **fulfill-B 72729** (побил #46 70153 → fulfill-B LH #46→#48) + **rand-A 17240** (побил #39 14593, **+18%** → rand-A LH #39→#48). LNS-в-STEP резко поднял warehouse-B и random-open vs prior LNS-флагмана #41 (rand-A 11860→17240, fulfill-B 69980→72729).
- **🚨 iron LH ПОТЕРЯН:** #48 iron 76739/0.845 → конкурент рванул iron-max 81835→≈90815 (+11%, побил наш #47-рекорд). Это **обрушило iron-скоры ВСЕХ наших сабов на ~10%** (#47 1.000→0.901, #41 0.971→0.875, #43 0.996→0.898) — именно это просадило прошлого флагмана #41 с 9.454 до 9.197. iron у #48 ниже plain-рекорда (#47 81835) — LNS медленнее на 10K-агентной карте.
- **★ NEW best (не LH):** maze-A 189 (побил #45 186), room-B 909 (побил #45 897). bos 7279/0.594 и fulfill-C 8353/0.479 — слабые (#43/#28 держат ★).
- **⚠ LNS budget-bound** (выжигает plan-budget каждый call) → на крупнейших eval-картах под лимитом риск не успеть. Откат: type=EPIBTX (plain) или PEPIBTX_LNS (портфель). Профиль warning'ов: `[Invalid Actions]` 10/11 (чисто maze-A); `[Invalid Schedules]` orz.
- **Вывод: EPIBTX_LNS в STEP — текущий оптимум по combined total** (LNS-выигрыши warehouse-B/rand-A перевешивают потерю iron). Следующий апсайд: добрать iron (конкурент 90815 — нужен plain-режим или больше budget) + fulfill-A/C/bos. **POTENTIAL = 10.259.**

---
**Пересборка:** `git checkout a7dc968 -- solution/src/ && ./compile.sh`
