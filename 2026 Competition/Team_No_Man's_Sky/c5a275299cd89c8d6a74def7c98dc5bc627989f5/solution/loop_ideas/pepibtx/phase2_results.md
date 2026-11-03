# PEPIBTX2 Фаза 2 (кооперативный shared-state MT над plain EPIBTX) — результаты (planning-25)

Ветка `planning-25/pepibtx2-shared-mt`. Идея #1 из SUMMARY: master строит baseline один
раз plain `EPIBTX::solve()`, K воркеров кооперативно улучшают ОДНО общее состояние
push-chain'ом (не делят задачу, как Фаза 1 → не страдают от потери глобальной координации).

## Что реализовано

`PlannerType::PEPIBTX2` (default-off) переиспользует MT-машинерию `PEPIBTX_LNS2`
([pepibtx_lns2.cpp:solve_mt](../../src/planner/pepibtx/pepibtx_lns2.cpp)):
- master `EPIBTX::solve()` (plain greedy baseline) → used_pos/used_edge/desires;
- K воркеров `worker_loop_mt`: каждый берёт агента, `run_chain` (single-agent push-chain
  через `ChainOverlay` copy-on-touch над shared-состоянием), CAS-claim агентов,
  validated commit под mutex (`verify_consistency` гард), budget-гейт.

Отличие от PEPIBTX_LNS2 — `set_mt_mode(plain_base, region_diversity)`:
1. `plain_base`: K≤1 fallback на `EPIBTX::solve()` (не `EPIBTX_LNS`).
2. `region_diversity` (env `LORR_PEPIBTX2_REGION_DIVERSITY`, default on): воркер стартует
   цепочки ТОЛЬКО из своей пространственной полосы (eligible-агенты sorted по pos →
   нарезка на K смежных чанков, `build_worker_agent_pools`) вместо глобального uniform
   random → воркеры улучшают непересекающиеся регионы → меньше commit-конфликтов.
   **Это незакрытая рекомендация SUMMARY** (без неё — высокий `commits_failed`).

NB: при K>1 (fulfill p4×t16 → K=16) `PEPIBTX2 div=0` ≡ существующий `PEPIBTX_LNS2`
(master plain + random workers). `div=1` — новизна Фазы 2. Подключён в
planner_is_epibt_family / async_step_lns_enabled_here / диспатч / фабрики / benchmark.py.
PEPIBTX_LNS2 байт-в-байт (флаги default false).

## Smoke (1000 тиков fulfill-A, STEP, p4×t16, реальный pDelay)
Компиляция rc=0 (build 23.8s), без краша. finished: EPIBTX 1132 / EPIBTX_LNS 980 /
PEPIBTX2(div1) 986. На 1000t EPIBTX_LNS тоже < plain EPIBTX (ramp-артефакт — LNS/MT
окупаются на steady-state, исторически LNS>EPIBTX на 10k). PEPIBTX2 ≈ EPIBTX_LNS →
трекает сильный LNS-референс. Решает 10k.

## 10k свип (A+B, EPIBTX / EPIBTX_LNS / PEPIBTX2 div={0,1}) — финальные числа

STEP, p4×t16, depth=3, реальный pDelay. EPIBTX/EPIBTX_LNS ×2 = шум. div0 ≡ PEPIBTX_LNS2.
Архив: `bench_results/pepibtx2_shared_mt_10k_20260629/`.

| | EPIBTX plain | EPIBTX_LNS | PEPIBTX2 div0 | PEPIBTX2 div1 |
|---|--:|--:|--:|--:|
| fulfill-A | 20484 (σ0.3%) | 23639 (σ0.5%) | **24010** | 23789 |
| fulfill-B | 30496 (σ0.2%) | 35664 (σ0.02%) | 35581 | 35607 |

PEPIBTX2 div0: vs plain **A +17.2% / B +16.7%**; vs EPIBTX_LNS A +1.6% / B −0.2% (шум);
region-div div1 vs div0 A −0.9% / B +0.1%.

## Вердикт: смешанный (концепт доказан, но не апгрейд над LNS; region-div негатив)

1. ✅ **Кооперативный MT над plain EPIBTX ДОКАЗАН** (+16-17% над plain на обеих) —
   противоположность Фазе 1 (кластеры −53/−75%). Кооперация над ОДНИМ состоянием не
   теряет глобальную координацию, в отличие от деления задачи.
2. ⚠ **PEPIBTX2 ≈ EPIBTX_LNS** (в шуме) — 16-поточный MT и 1-поточный LNS сходятся к
   ОДНОМУ потолку на fulfill (budget-bound + LNS-качество). Параллелизм не поднимает
   потолок → НЕ submission-апгрейд над EPIBTX_LNS. div0 ≡ PEPIBTX_LNS2 → подтверждает,
   что существующий MT уже ≈ LNS.
3. ❌ **Region-diversity (рекомендация SUMMARY #1) — НЕГАТИВ.** MT-диагностика fulfill-A:
   div1 больше итераций/accept'ов (286k→327k, меньше contention) НО ниже committed_delta
   (2.04M→2.02M) и finished → воркеры в полосах churn'ят на локальных ходах меньшей
   ценности, упуская cross-region улучшения. Commit-конфликты НЕ бутылочное горло
   (accept-rate 82-88% уже при random).

## Выводы
- Кооперативный shared-state MT — правильная архитектура для «параллельного EPIBTX»
  (бьёт plain, не регрессирует как кластеры), но на fulfill упирается в тот же
  budget/quality-потолок, что single-thread LNS → не даёт прироста throughput над ним.
- Region-diversification воркеров вычёркиваем (conflict не лимитирует; локальность вредит).
- Чтобы MT реально побил LNS, нужен источник, поднимающий ПОТОЛОК (не больше итераций
  того же): диверсификация по objective/seed (не по региону), либо more-budget там, где
  LNS его не имеет. На fulfill потолок общий → ниша MT>LNS вероятно на картах, где
  single-thread LNS НЕ успевает свипнуть (очень большие N / iron) — отдельный тест.
