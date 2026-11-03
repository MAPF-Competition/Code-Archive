# TICK improvement — iter 3 результат (adaptive whole-fleet commitment) — WIN

Флаг `LORR_TICK_ADAPTIVE_COMMIT` (executor_dispatch.cpp `next_command_tick_adaptive_commit`):
в TICK-режиме коммитим joint-план как SYNC_STEP (re-solve ВСЕГО флота на primitive
boundary `ts % action_cost == 0`, между — GO по закоммиченному staged), плюс
опциональный early-resolve при дивергенции (`LORR_TICK_COMMIT_RESOLVE_PCT`).
process_new_plan_micro НЕ чистит staged для adaptive-TICK (как для STEP/SYNC).
НЕ per-agent cherry-pick → joint-opt сохранён (в отличие от iter1/iter2).

Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel dense --planners EPIBTX \
  --env-sweep LORR_PLANNER_MODE=TICK --env-sweep LORR_TICK_ADAPTIVE_COMMIT=0,1 \
  --env-sweep LORR_TICK_COMMIT_RESOLVE_PCT=-1,2 --parallel 16 --threads 1 --steps 10000
```

| config | simple | tunel | dense | TOTAL | vs TICK |
|---|---:|---:|---:|---:|---:|
| baseline TICK | 1085 | 4469 | 45771 | 51325 | — |
| baseline (dup) | 1089 | 4495 | 45526 | 51110 | noise ~0.4% |
| **commit boundary-only** (pct=-1) | 1005 | 4268 | **51109** | **56382** | **+8.7%** |
| commit + resolve@2% | 954 | 4276 | 46299 | 51529 | −0.6% |

dense per-scenario (baseline → commit boundary): rand-C **15187→19730 (+30%)**,
rand-A 11148→12229 (+10%), room-A +3%; maze-B −8%, room-B −15%, остальные ~flat.

**Вердикт: ПЕРВЫЙ ПЛЮС, +8.7% (51857→56382), dense +11.7%.** Подтверждает
структурную гипотезу: whole-fleet commitment (без per-agent cherry-pick →
joint-opt сохранён) поднимает TICK с 51857 до уровня STEP (57014). Это РОВНО то,
чего не хватало TICK.

Почему пока НЕ дотягивает до SYNC (59878):
1. simple РЕГРЕССИРУЕТ (1005 < 1085): commit на период=action_cost=10 вредит на
   крошечной волатильной 3×3 (SYNC там тоже теряет: 976). Early-resolve должен это
   починить — но pct=2 СЛИШКОМ агрессивен на dense.
2. pct=2 (2% от n) на rand (1500) = 30 reject'ов — тривиально превышается
   стационарным reject (~2-3%), поэтому re-solve КАЖДЫЙ тик → ≈ baseline TICK
   (и медленно). Нужен порог СИЛЬНО выше стационарного reject.
3. commit-TICK не получает STEP_STALE_FLUSH (гейт mode==STEP||SYNC).

**iter 4:** свип высокого pct (15/25/40) — чтобы на dense (стационарный reject
~2-3%) НЕ триггерить, а на волатильной simple (всплески дивергенции) — реактивно
пере-решать → вернуть simple-преимущество + приблизить/обогнать SYNC.
