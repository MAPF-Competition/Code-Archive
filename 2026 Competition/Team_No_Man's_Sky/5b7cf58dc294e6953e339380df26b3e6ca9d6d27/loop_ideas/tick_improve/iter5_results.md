# TICK improvement — iter 5 результат (commit-TICK + STALE_FLUSH) — MATCH SYNC

Флаг `LORR_TICK_COMMIT_STALE_FLUSH` (default ON при adaptive-commit, iter6 default
change): расширяет STEP_STALE_FLUSH (`executor_dispatch.cpp:4289`) на adaptive-TICK
— un-stick отвергнутого committed-F (важно в коридорах tunel + на dense).

Команда (within-run, same build, + SYNC reference):
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel dense --planners EPIBTX \
  --env-sweep LORR_PLANNER_MODE=TICK,SYNC_STEP --env-sweep LORR_TICK_ADAPTIVE_COMMIT=1 \
  --env-sweep LORR_TICK_COMMIT_STALE_FLUSH=0,1 --parallel 16 --threads 1 --steps 10000
```

| config | simple | tunel | dense | TOTAL | vs plain TICK |
|---|---:|---:|---:|---:|---:|
| SYNC_STEP (ref) | 1008 | 4787 | 54198 | 59993 | +15.7% |
| SYNC_STEP (dup, noise) | 999 | 4792 | 54314 | 60105 | +15.9% |
| commit-TICK (no flush) | 998 | 4312 | 49935 | 55245 | +6.5% |
| **commit-TICK + STALE_FLUSH** | 994 | 4784 | 53621 | **59399** | **+14.5%** |

STALE_FLUSH: tunel 4312→4784 (+11%), dense 49935→53621 (+7.4%) — закрыл ровно
предсказанный gap.

**ВЕРДИКТ: WIN. commit-TICK + STALE_FLUSH = 59399 ≈ SYNC_STEP (~60049) в пределах
between-run шума (~1.5%).** TICK поднят с 51857 до 59399 = **+14.5%**, совпадает с
лучшим режимом SYNC_STEP. Дефицит TICK был на 100% = отсутствие whole-fleet
commitment + STALE_FLUSH; дать TICK их (БЕЗ per-agent cherry-pick → joint-opt
сохранён) — и он восстанавливает SYNC-уровень.

## Итоговая лестница кампании (plain TICK = 51857)
| iter | идея | Σ29 | вердикт |
|---|---|---:|---|
| — | plain TICK | 51857 | baseline |
| 1 | executor carryover (stable_plan) | 39406 | −23% провал (joint-break) |
| 2 | solver freeze committed | 49002 | −5% (over-reserve tail, kills joint-opt) |
| 3 | adaptive whole-fleet commit (boundary) | 56382 | **+8.7%** |
| 4 | + early-resolve pct sweep | 55738-57080 | early-resolve тупик; boundary best |
| 5 | + STALE_FLUSH | **59399** | **+14.5% ≈ SYNC** ✅ |

## Победная конфигурация
`LORR_PLANNER_MODE=TICK LORR_TICK_ADAPTIVE_COMMIT=1` (STALE_FLUSH default-on,
RESOLVE_PCT default -1 = boundary-only). Всё default-off у флагмана (STEP) —
байт-в-байт.

## Можно ли ОБОГНАТЬ SYNC?
commit-TICK по сути = SYNC по конструкции (whole-fleet commit на примитив +
STALE_FLUSH), потому совпадает. Чтобы превзойти — нужен рычаг, дающий TICK-
реактивность plain-TICK на simple (1085) без потери commit на dense; early-resolve
(iter4) не сработал. Открытое направление (без map-gate): per-map adaptive period
по рантайм-волатильности, либо incremental joint-replan. Текущий потолок commit-
подхода = SYNC-уровень.
