# planning-26 PEPIBTX redesign — dense cap4 (2026-06-29)

PEPIBTX/PEPIBTX_LNS = MT-постройка раундами (feasibility-accept, cap 4 раунда) +
MT-LNS. Сравнение с зафиксированным EPIBTX/EPIBTX_LNS baseline (тот же binary).
run_remote.sh --scenario dense --planners PEPIBTX PEPIBTX_LNS --parallel 16 --threads 4 --build-jobs 64

| класс | EPIBTX_LNS base | PEPIBTX_LNS cap4 | Δ% |
|---|--:|--:|--:|
| simple | 1198 | 1240 | +3.5 |
| tunnel | 5541 | 5300 | -4.3 |
| maze | 12549 | 12628 | +0.6 |
| room | 18927 | 16204 | -14.4 (weak) |
| rand | 67236 | 70206 | +4.4 |
| TOTAL | 105451 | 105578 | +0.1 (паритет) |

Прогрессия: -40.9% (consider-gate баг) → -16.5% (feasibility) → +0.1% (cap4).
Вердикт: PEPIBTX_LNS ≈ EPIBTX_LNS (паритет, тот же потолок что phase2). room — слабое место.
