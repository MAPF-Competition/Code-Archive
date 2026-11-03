# TICK improvement — iter 1 результат

Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel dense --planners EPIBTX \
  --env-sweep LORR_PLANNER_MODE=TICK --env-sweep LORR_MICRO_PLANNER_STABLE_PLAN=0,1 \
  --parallel 16 --threads 1 --steps 10000
```

| TICK | simple | tunel | dense | TOTAL |
|---|---:|---:|---:|---:|
| stable_plan=0 (baseline) | 1086 | 4476 | 45825 | **51387** |
| stable_plan=1 | 995 | 2629 | 35782 | **39406 (−23.3%)** |

**Вердикт: naive executor-level carryover ПРОВАЛ (−23%).** Подтверждает гипотезу
coordination-break: нести непустой staged у части агентов, пока другие
пере-решаются, ломает joint-план (planner посчитал резервы под ОДНО решение, а
исполняется другое → коллизии). tunel −41% (узкие коридоры особенно чувствительны).
Baseline воспроизводится (51387 ≈ кампания 51857) → стенд консистентен.

**Вывод для iter 2:** freezing должен происходить ВНУТРИ солвера — закоммиченные
агенты становятся резервами, вокруг которых планируются свободные (механизм
`skipped_init_`, hook в `init_seed_desires` Pass 1, `epibtx.cpp:2639`). НЕ
post-solve cherry-pick.
