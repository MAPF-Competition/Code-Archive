# adaptive-TICK на fulfill-A/B — верификация на больших картах

Команда (большие карты → `--parallel 2 --threads 16`, config-default budget, 10k, real delay):
```
PULL_JSON=0 ./scripts/run_remote.sh --kill-running --scenario fulfill-A fulfill-B \
  --planners EPIBTX --env-sweep LORR_PLANNER_MODE=TICK,STEP,SYNC_STEP \
  --env-sweep LORR_TICK_ADAPTIVE_COMMIT=1 --parallel 2 --threads 16 --steps 10000
```
(plain TICK НЕ гнали: re-solve 10000 агентов каждый тик нецелесообразно медленный;
adaptive-TICK — тестируемый новый режим.)

| scenario | adaptive-TICK | STEP (flagship) | SYNC_STEP |
|---|---:|---:|---:|
| fulfill-A (10000 аг) | 13452 | **19294** | 13584 |
| fulfill-B (5000 аг) | 24528 | **29550** | 24755 |

**Вердикт:**
1. **adaptive-TICK ≈ SYNC_STEP** на обеих (13452≈13584, 24528≈24755 — в пределах
   шума fulfill ~1-3%). Подтверждает: adaptive-TICK по конструкции = SYNC, и это
   держится на больших картах. **Новый режим РАБОТАЕТ на fulfill (без крашей)** —
   в отличие от plain TICK (катастрофически медленный, re-solve 10k агентов/тик).
   CPU adaptive-TICK ~comparable со STEP (не залипает в per-tick solve).
2. **Оба проигрывают STEP** (fulfill-A −30%, fulfill-B −17%) — как и
   задокументировано (`step_vs_sync_fulfill.md`): на fulfill async-STEP с
   multi-tick бюджетом бьёт любой синхронный per-tick-budget режим. adaptive-TICK
   использует sync per-tick-budget solve → matches SYNC, проигрывает STEP.

**Итог по режимам (полная картина):** adaptive-TICK = SYNC везде. На мелких
(simple/tunel/dense) SYNC — лучший → adaptive-TICK = лучший (+17% над plain TICK).
На fulfill STEP (async) лучший → adaptive-TICK = SYNC < STEP. Флагман STEP остаётся
оптимальным для fulfill; adaptive-TICK ПОЧИНИЛ TICK (сделал его SYNC-уровневым,
жизнеспособным на больших картах вместо катастрофы). Сырьё:
`bench_results/tick_adaptive_commit_fulfill_20260622/`.
