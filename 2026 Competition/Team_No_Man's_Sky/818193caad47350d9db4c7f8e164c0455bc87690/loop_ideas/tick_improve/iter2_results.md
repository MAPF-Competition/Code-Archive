# TICK improvement — iter 2 результат (solver-level freeze)

Флаг `LORR_EPIBTX_FREEZE_COMMITTED` — в `init_seed_desires` Pass 1 помечаем
размещённых mid-primitive агентов `skipped_init_` (их op уже зарезервирован через
add_path) → solve() их не пере-оптимизирует.

Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel dense --planners EPIBTX \
  --env-sweep LORR_PLANNER_MODE=TICK --env-sweep LORR_EPIBTX_FREEZE_COMMITTED=0,1 \
  --parallel 16 --threads 1 --steps 10000
```

| TICK | simple | tunel | dense | TOTAL |
|---|---:|---:|---:|---:|
| freeze=0 (baseline) | 1084 | 4490 | 46137 | **51711** |
| freeze=1 | 1111 | 4227 | 43664 | **49002 (−5.2%)** |

dense per-scenario: rand-A **−16.5%**, rand-B −9.5%, room-B −8.8%, rand-C **+3.6%**
(единственный явный плюс), simple +2.5%.

**Вердикт: НЕГАТИВ (−5.2%), но ближе чем iter1 (−23%).** Причина провала:
1. Замораживаем к ГРИДИ seed op (robot_desires[r][0]) — его tail (depth 1,2)
   неоптимизирован и СПЕКУЛЯТИВЕН (агент пере-решит его, когда освободится). Резерв
   спекулятивного хвоста зря блокирует свободных агентов (rand-A −16.5%).
2. Заморозка ~80% агентов (на dense почти все mid-primitive) убивает joint
   re-optimization — главную силу EPIBTX.

**Сквозной вывод iter1+iter2:** per-agent commitment (executor carryover ИЛИ solver
freeze) ломает/убирает joint-оптимизацию. Единственное, что коммитит БЕЗ потери
joint-opt — commitment ВСЕГО флота на примитив (= SYNC). Флаг оставлен default-off
(негативный результат задокументирован).

**iter 3:** adaptive whole-fleet commitment — коммитим joint-план, но пере-решаем
ВЕСЬ флот РАНО при дивергенции (реактивно на волатильных картах, закоммичено на
стабильных). Не per-agent cherry-pick → joint-opt сохраняется. Потенциал
best-of-both (TICK-реактивность на simple + SYNC-координация на dense).
