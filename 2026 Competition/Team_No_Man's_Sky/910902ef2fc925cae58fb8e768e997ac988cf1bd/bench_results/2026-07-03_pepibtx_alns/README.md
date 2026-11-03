# PEPIBTX_ALNS A/B — fulfill 10k (planning-33, 2026-07-03)

Конфиг: PEPIBTX_LNS(d3) ST-construct + MT-LNS 16 воркеров, TOPK_HUNGARIAN_GREEDY
(BACKGROUND), executor CONFIG, GG ENABLE, delay real, budget 5000ms (fulfill-A) /
900ms (fulfill-B), 10000 ticks, `--parallel 4 --threads 16`.

Команда (оба прогона идентичны):
```
./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners "PEPIBTX_LNS(3)" \
    --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE \
    --steps 10000 --parallel 4 --threads 16 --build-jobs 64 \
    --env-sweep LORR_PEPIBTX_ALNS=0,1 --env-sweep LORR_PEPIBTX_LNS2_STATS=1
```

## finished (numTaskFinished)

| scen | base r1/r2 (mean) | ALNS r1/r2 (mean) | Δ mean | Δ per-pair |
|---|---|---|--:|--:|
| fulfill-A | 23331/23832 (**23581.5**) | 24252/24190 (**24221**) | **+2.71%** | +3.95% / +1.50% |
| fulfill-B | 35292/35363 (**35327.5**) | 35975/35969 (**35972**) | **+1.82%** | +1.94% / +1.71% |

Разброс между прогонами: base A 2.1% (шумит), ALNS A 0.26%; base B 0.20%,
ALNS B 0.02% (ALNS-ячейки феноменально стабильны). Знак эффекта положительный
во всех 4 парах; B-эффект консистентный (+1.7…+1.9%), A-эффект +1.5…+4.0%.

Сравнение с якорями (2026-07-02): PEPIBTX_LNS(ST) 24078/35311 → ALNS +0.6%/+1.9%;
флагман EPIBTX_LNS 23351/35664 → ALNS +3.7%/+0.9%.

## Внутренние метрики (run 1 ≈ run 2)

| метрика | base | ALNS |
|---|--:|--:|
| mt_committed_delta_avg (A) | 1.03M | 1.49M (+45%) |
| mt_committed_delta_avg (B) | 240k | 306k (+28%) |
| mt_commit_noop_share (A) | 0.9970 | 0.980 |
| mt_commit_noop_share (B) | 0.9998 | 0.998 |
| mt_stale_aborts_avg (A) | 4.3 | 4.0 |

Per-operator (ALNS, avg на boundary, run 1, fulfill-A):
| op | attempts | wrote_rate | delta | time_ms |
|---|--:|--:|--:|--:|
| replace | 16738 | 0.0065 | 103.6k | 169 |
| gap | 38585 | 0.0120 | 592.6k | 683 |
| stuck | 3854 | 0.0023 | 17.1k | 154 |
| hot | 4652 | 0.0038 | 36.9k | 282 |
| cluster | 23706 | 0.0132 | 743.1k | 1428 |

gap+cluster = ~90% закоммиченной дельты; адаптация (delta/time ratio +
warm-up + eps-greedy) корректно придушила stuck/hot до 3-4% попыток.

## История багов (найдены смоуком с LORR_PEPIBTX_LNS2_VERIFY=1)

1. REJECTED-дыра в build_set_variant: WAIT-fallback поверх внутренне сломанной
   цепочки коммитил infeasible-план (~2.5% boundary c pos/edge_mismatch).
   Фикс: fallback только после FAILED. После фикса verify: 0 mismatch на всех
   boundary (197/197).
2. Бинарный EMA-reward адаптации гас к floor 0.05 у всех операторов между
   редкими wrote-событиями → roulette вырождался в uniform. Заменён на
   накопленный ratio «закоммиченная дельта / время оператора».

Сырьё: `run2/` (CSV run 2; CSV run 1 перезаписан pull'ом — числа выше из
контекста сессии), `run3/` — прогон с skip-optimal фильтром replace.
