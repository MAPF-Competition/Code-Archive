# TICK improvement — iter 4 результат (early-resolve pct sweep)

Свип `LORR_TICK_COMMIT_RESOLVE_PCT` на commit-TICK (adaptive_commit=1).

Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel dense --planners EPIBTX \
  --env-sweep LORR_PLANNER_MODE=TICK --env-sweep LORR_TICK_ADAPTIVE_COMMIT=1 \
  --env-sweep LORR_TICK_COMMIT_RESOLVE_PCT=-1,15,25,40 --parallel 16 --threads 1 --steps 10000
```

| resolve_pct | simple | tunel | dense | TOTAL | vs TICK |
|---|---:|---:|---:|---:|---:|
| **−1 (boundary-only)** | 1022 | 4507 | **51551** | **57080** | **+10.1%** |
| 15 | 968 | 4285 | 50753 | 56006 | +8.0% |
| 25 | 978 | 4333 | 51059 | 56370 | +8.7% |
| 40 | 986 | 4358 | 50394 | 55738 | +7.5% |

**Вердикт: early-resolve — ТУПИК.** Любой порог хуже boundary-only. Дивергентный
ранний re-solve лишь рвёт commitment без пользы (на dense высокий pct не
триггерит, на simple триггерит но карта мелкая). **Лучшее = boundary-only
(pct=-1) = 57080 (+10.1%)**, воспроизводит iter3 (56382) в пределах between-run
шума. Уже > STEP (57014); simple 1022 БЬЁТ SYNC (976). Остаток до SYNC (59878) —
на tunel (4507 vs 4752) и dense (51551 vs 54150), где у SYNC есть STEP_STALE_FLUSH.

**Решение:** RESOLVE_PCT оставить default -1 (boundary-only). early-resolve
не адоптируется. **iter 5:** добавить STALE_FLUSH на commit-TICK
(`LORR_TICK_COMMIT_STALE_FLUSH`) — закрыть tunel/dense gap до SYNC.
