# PEPIBTX2 (cooperative shared-state MT) — fulfill A/B 10k sweep (planning-25, 2026-06-29)

Ветка `planning-25/pepibtx2-shared-mt`. Фаза 2: master plain `EPIBTX::solve()` baseline,
K=16 воркеров кооперативно улучшают ОДНО общее состояние push-chain'ом (ChainOverlay /
CAS-claim / validated commit). Новизна vs существующего PEPIBTX_LNS2: plain K≤1 fallback +
**региональная диверсификация воркеров** (env `LORR_PEPIBTX2_REGION_DIVERSITY`).

## Команда
```
./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners EPIBTX EPIBTX_LNS PEPIBTX2 \
    --env-sweep LORR_PEPIBTX2_REGION_DIVERSITY=0,1 \
    --steps 10000 --parallel 4 --threads 16 --build-jobs 64
```
STEP, depth=3, sched/exec/guid=CONFIG, реальный pDelay. EPIBTX/EPIBTX_LNS гнались ×2
(env игнор) → оценка шума. `div0` ≡ существующий PEPIBTX_LNS2 (random workers); `div1`
= новизна (region pools).

## Результаты (numTaskFinished, 10000 тиков)

| | EPIBTX plain (×2) | EPIBTX_LNS (×2) | PEPIBTX2 div0 | PEPIBTX2 div1 |
|---|--:|--:|--:|--:|
| fulfill-A | 20538/20430 (20484, σ0.3%) | 23762/23516 (23639, σ0.5%) | **24010** | 23789 |
| fulfill-B | 30445/30546 (30496, σ0.2%) | 35672/35655 (35664, σ0.02%) | 35581 | 35607 |

Дельты (PEPIBTX2 div0):
- vs plain EPIBTX: **A +17.2% / B +16.7%** ✓ (кооперативный MT работает!)
- vs EPIBTX_LNS: A +1.6% / B −0.2% (в шуме — MT ≈ single-thread LNS)
- region-diversity (div1 vs div0): A −0.9% / B +0.1% (НЕ помогает)

## Вердикт

1. **Кооперативный shared-state MT над plain EPIBTX baseline ДОКАЗАН** — +16-17% над plain
   EPIBTX на обеих картах (в отличие от Фазы 1 кластеров: −53/−75%). Деление задачи
   (Фаза 1) теряет глобальную координацию; кооперация над ОДНИМ состоянием (Фаза 2) — нет.
2. **НО PEPIBTX2 ≈ EPIBTX_LNS (single-thread LNS)** — в пределах шума (~0.5-1.5%). 16-поточный
   кооперативный MT и 1-поточный LNS сходятся к ОДНОМУ потолку throughput на fulfill
   (budget-bound + LNS-качество solution). Параллелизм не поднимает потолок → НЕ submission-
   апгрейд над EPIBTX_LNS. (NB: div0 ≡ существующий PEPIBTX_LNS2 → это подтверждает, что
   PEPIBTX_LNS2 уже ≈ EPIBTX_LNS на fulfill.)
3. **Region-diversity (рекомендация SUMMARY #1) — НЕГАТИВ.** MT-диагностика: на fulfill-A
   div1 дал больше итераций/accept'ов (286k→327k, меньше claim-contention) НО ниже
   committed_delta (2.04M→2.02M) и finished → воркеры в своих полосах churn'ят на ЛОКАЛЬНЫХ
   ходах меньшей ценности, упуская cross-region улучшения. Commit-конфликты НЕ были
   бутылочным горлом (accept-rate уже 82-88% при random). → region-diversity вычёркиваем.

default-off, флагман EPIBTX/EPIBTX_LNS + PEPIBTX_LNS2 байт-в-байт. Файлы:
`benchmark_results_fulfill-{A,B}.csv`, `raw_combined.csv`.
