[← Журнал сабмитов](../submission.md)

# Выводы и следующие шаги

> ⚠ **Этот раздел — накопленные «выводы по итерациям» (снимки на момент сабмитов #22…#36), НЕ актуализированы под #37…#44.** Актуальное состояние — в шапке и главной таблице выше: **combined-флагман — #41 EPIBTX_LNS(single-thread) = 9.563 (актуализ. с 9.722 после bos-рывка конкурента 9538→≈11235); #44 (LNS re-run) = 9.512; #43 (plain, iron NEW LH 81538) = 9.276; источник актуализации — #43; bos LH ПОТЕРЯН конкуренту; в портфеле 5 LH (iron #43, fulfill-B/rand-A #39, room-A #37, orz #25); POTENTIAL = 10.422. E-track: #42 PRIORITY_TPG 4.591 = 1-е.** Утверждения ниже вида «#25/#36/#37/#40/#41 — flagship», «POTENTIAL 10.034 / 10.571 / 10.572», «6 LH», «bos LH наш» и т.п. верны ТОЛЬКО на свою дату и заменены #43/#44.

> Все Total и Score — после пересчёта на текущий `current_max_global` из **#31 EPIBTX(3) STEP GG=ENABLE iron=true 2026-06-09** (101012 tasks / 7.142 на сервере = 7.141 sum-then-round). См. шапку и [`scripts/recompute_submission_scores.py`](../../../../scripts/recompute_submission_scores.py). #25 после пересчёта = 7.263 (остаётся лидером). **POTENTIAL 8.793 → 8.727** (iron ★ best упал 0.593→0.562 из-за рывка iron max у конкурента 58940→70351).

**🏆 #36 COMBINED + dijkstra HM (9.187, +1.288 vs #34) — был лидером до #37; 2 NEW LH, POTENTIAL >10** (актуализ. 8.869 после рывка #37). COMBINED стек (EPIBTX STEP + GG + PRIORITY_TPG executor + TOPK BG+reassign + **DynamicHeuristicMatrix dijkstra**) дал прорыв везде: **fulfill-A 21156 🏆 LH, room-A 921 🏆 LH** (отвоевали лидерборд), fulfill-B +92% (→0.844 ★), iron →0.804 ★, bos →0.978 ★, room-B →0.924 ★. **6 ★/LH одним сабмитом.** Затем **#37 (EPIBTX_LNS поверх #36) забрал лидерство — 9.542, 4 LH** (fulfill-A/B, rand-A, room-A).

**Pinned-конкурент S-track 2026-05-06 = 6.117 (под current_max после #28). Gap #25 vs pinned-конкурент = −1.381 в нашу пользу.** Pinned-конкурент чуть просел из-за роста max на bos/fulfill-C/maze-B (анонимные конкуренты улучшаются). **NB: реальный конкурент** активен на iron, rand-A, bos, fulfill-C, maze-B.

**Главное после актуализации (источник: #28 fix stale iron comment 2026-05-18):**
- **🏆🏆🏆 3 одновременных LH (потеряли maze-B):**
  - **orz 🏆 у #25** (12015/1.000) — #28=0 catastrophic.
  - **room-A 🏆 у #23** (777/1.000) — #28=722/0.929 не побил.
  - **room-B 🏆 у #23** (848/1.000) — #28=817/0.963 не побил.
  - **maze-B LH потерян анонимному** (max 228→235). Best наш #19 = 228/235 = 0.970 (★, не LH).
  - **rand-A LH у анонимного** (max=10219). #17 = 8316/10219 = 0.814.
- **🎯 IRON NEW max в MSEPIBTX-семействе** у #28 (6481 tasks, +4% vs #24=6218). Breakthrough улучшен.
- **bos max +236** (9204→9440) у анонимного. Лидер #2 среди наших (7702/0.816, был 0.837).
- **fulfill-C max +321** (17113→17434) у анонимного. **Но #28 NEW ★ best fulfill-C** (13215/0.758).
- **На warehouse #22 ★★** держится (fulfill-A/B). #28 забрал ★ best fulfill-C.
- **#25 SYNC STEP остаётся flagship**. #28 — debug-сабмит с orz=0 (commit message объясняет).

**Кто на каких картах сильнее всего по нашей истории** (★ best, актуализировано на #47):
- **#41** EPIBTX_LNS(single-thread) — **TOP по total (9.454)**, рекорд tasks 215311. **0 LH** (флагман по балансу).
- **#44** EPIBTX_LNS (=#41 re-run) — № 2 (9.402). 0 LH (≈#41).
- **#47** EPIBTX чистый STEP + f_edge_mask=51 — № 3 (9.177). **🏆 LH iron** (81835, NEW рекорд); orz 10501 / rand-A 14008 высокие. Plain-уровень < LNS.
- **#45** PEPIBTX_LNS портфель — № 4 (9.176). **🏆 LH room-A** (952); ★ maze-A (186), room-B (897).
- **#43** PEPIBTX_LNS→EPIBTX plain — № 5 (9.165). **★ bos** (9595); iron LH → #47.
- **#46** «iron-crash-todo» ран — № 11 (8.670; регрессный). **🏆 LH fulfill-B** (70153, NEW).
- **#39** EPIBTX_LNS + op-inheritance — № 7. **🏆 LH rand-A** (14593); + ★ fulfill-A (0.999).
- **#25** 🏆 LH **orz** (12015); **#28** ★ **fulfill-C** (13215); **#19** ★ **maze-B** (228/0.905).
- _Карты, где лидируем (🏆 LH):_ iron (#47) + fulfill-B (#46) + rand-A (#39) + room-A (#45) + orz (#25) = **5 LH** (bos потерян конкуренту 9538→≈12247, дважды).

**POTENTIAL** (best-of-each-map sum по нашим сабмитам): **10.331** (было 10.401; bos-потолок вырос 11248→12247, наш best bos 9595 = 0.783 вместо 0.853 → −0.07). Сейчас #41 на 0.877 ниже. (#47 держит iron LH; #46 — fulfill-B LH; #39 — rand-A LH + fulfill-A ★; #45 — room-A LH + maze-A/room-B ★; #43 — bos ★; #28 — fulfill-C; #19 — maze-B; #25 — orz LH.) **NB:** 5 LH-карт + 6 ★ best распределены по сабмитам.

**#24 vs #22 — extreme trade-off:**
- #24 лучше на 5 картах: orz (+0.480, близко к LH), bos (+0.282), iron (+0.106 BREAKTHROUGH), room-A (+0.090), maze-A (+0.011).
- #24 хуже на 6 картах: fulfill-A (−0.641 ⚠ −97%!), fulfill-C (−0.634 ⚠), room-B (−0.387), fulfill-B (−0.352), maze-B (−0.320), rand-A (−0.256).
- Net Δ = **−1.621** — худший trade-off в истории.

**Главный вывод:** **#22 — flagship по total (7.076)**. **#24 hotfix — debug-сабмит**: iron breakthrough доказал, что iron-fix возможен в MSEPIBTX-семействе, но цена слишком высока (полная ломка warehouse + invalid actions на 11/11). **Следующий step — локализовать iron-fix без warehouse-damage**.

**iron breakthrough в #24 (6218 tasks).** Если бы #22 имел iron как #24 → total 7.18. Если бы стабилизировать на уровне #15 (17697) → total 7.38. Если бы как pinned-конкурент (27173) → 7.54.

**Дополнительная проблема — анонимный конкурент очень активен**:
- **rand-A:** max 8316 → 10035 (+21%) после #20.
- **orz:** max 7680 → 9479 (+23%) у анонимного, **#23 отвоевал → 9670** 🏆.

**Следующие шаги после #47:**
1. **Флагман — LNS single-thread (#41 9.454 ≈ #44 9.402).** #47 (plain EPIBTX + f_edge_mask=51) = 9.177 — plain-уровень (≈#45/#43), ниже LNS. **Кандидат: f_edge_mask=51 ПОВЕРХ LNS** (маска помогла orz/rand-A/iron на plain — может дать +поверх LNS-флагмана).
2. **f_edge_mask=51 — держать** (нейтрально-плюс по total vs прошлого plain, + iron-рекорд 81835 + orz 10501 / rand-A 14008). swap критичен. SYNC_STEP per-map гейт `LORR_STEP_SYNC_MAP_GATE` default-off (=1 возвращает SYNC_STEP на FULFILL_C/RAND_A/MAZE_B).
3. **🚨 bos LH ПОТЕРЯН — конкурент рванул ДВАЖДЫ 9538→11248→≈12247** (+28%). Наш best #43 9595 (0.783). Самая большая дыра (−0.20 от потолка). guidance/HM-тюнинг для boston.
4. **🚨 iron-краш Signal11** (см. #46 commit-todo) — всё ещё блокер стабильности (#47 iron сработал на 81835, но Invalid Schedules на iron/orz).
5. **Держим:** iron NEW рекорд 81835 (#47), fulfill-B 70153 (#46), room-A 952 (#45). Конкурент держит maze-A(≈197), fulfill-A(≈23150), maze-B(≈252).
6. **Добрать почти-LH:** orz (#25 LH 12015 vs #47 10501 — близко!), rand-A (#39 LH 14593 vs #47 14008), fulfill-C (#28 ★ 13215).

В коде уже **9 кастомных scheduler'ов** (см. [solution/src/scheduler/greedy/](../../../src/scheduler/greedy/)):
- GREEDY (heap), MULTI_GREEDY (queue lookahead), CONGESTION_GREEDY (zone-stamp штрафы),
- HUNGARIAN_GREEDY ✅ submission #13, **TOPK_HUNGARIAN_GREEDY ★ next** (sparse Hungarian),
- AUCTION_GREEDY (Bertsekas + ε-scaling), SSP_GREEDY (min-cost-flow),
- JV_SPARSE_GREEDY, LNS (persistent state + warm start + smart top-K worst).

## Прочие заметки (снимки)

**#41 EPIBTX_LNS(single-thread) — флагман (актуализ. 9.563 после bos-рывка конкурента 9538→≈11235).** #44 — re-run #41-конфига (9.512, ≈флагман, run-variance); #43 — plain-EPIBTX hedge от iron-краша (9.276), взял **iron NEW LH 81538** (наш рекорд). **bos LH потерян конкуренту.** Иерархия по score: LNS (#41/#44 ~9.5) > plain (#43 9.28). Следующий апсайд — вернуть bos (нужно ~11235) + добрать orz/fulfill-C/room-A до LH. **POTENTIAL = 10.422.**

⚠ **`[Invalid Actions]` warning на 10/11 у #31** (чисто только maze-A) — чуть хуже #30 (9/11, там orz отсутствовал).

## Веха 2026-05-10: появился новый сильный конкурент

> Историческая веха (снимок на момент [#20](20-merge-main.md)). Актуальное состояние конкурентного ландшафта — в [groups-analysis.md](groups-analysis.md) и шапке [журнала](../submission.md).

На лидерборде появился новый конкурент с total **9.507** (vs наш 7.344, gap **−2.163**). Доминирует именно на больших картах с большим N агентов:

| Map | Наш #20 | Конкурент | Δ score | Δ tasks |
|---|---|---|---|---|
| iron | 0 / 0.000 | 53827 / 0.934 | **−0.934** | mega |
| fulfill-B | 23244 / 0.345 | 67322 / 1.000 | **−0.655** | −44k |
| bos | 4676 / 0.511 | 8409 / 0.919 | −0.408 | −3.7k |
| fulfill-A | 11723 / 0.624 | 18774 / 1.000 | −0.376 | −7k |
| fulfill-C | 12813 / 0.754 | 16983 / 0.999 | −0.245 | −4k |
| rand-A | 6125 / 0.737 | 7687 / 0.924 | −0.187 | −1.5k |
| maze-A | 166 / 0.897 | 174 / 0.941 | −0.044 | −8 |
| maze-B | 221 / 0.969 | 211 / 0.925 | +0.044 | (наш win) |
| room-A | 633 / 0.868 | 545 / 0.748 | +0.120 | (наш win) |
| orz | 4909 / 0.639 | 3022 / 0.394 | +0.245 | (наш win) |
| room-B | 823 / 1.000 🏆 | 595 / 0.723 | +0.277 | (наш LH) |
| **Total** | **65 333 / 7.344** | **177 549 / 9.507** | **−2.163** | |

**Главные must-fix области:**
1. **iron** — у нас 0, у конкурента 53k. Корневая причина — PMSEPIBTX_LNS падает на 10K agents/1.8M cells (hypothesis: HM ALT init + 30-thread constructor).
2. **fulfill-B** — 23k vs 67k, разрыв **2.7×**. Структурный cap MSEPIBTX-семейства, требует per-tick reservation и/или GGO offline-оптимизации guidance.
3. **fulfill-A/C** — комбинация warehouse-проблем.
4. **bos** — нет dedicated GG (set_city() bare).

Журнал #1..#20 актуален как историческая справка, но **флагман #20 НЕ конкурентоспособен против 9.507** — нужен новый flagship.
