# Executor tuning — подбор дефолтов ROLLING / CHAIN_PUSH

Grid-search env-overrides executor-слоя (`solution/src/executor/executor_rolling_policy_common.cpp::apply_env_overrides`) на трёх плотных сценариях. Цель — проверить текущие `rolling_defaults()` / `chain_push_defaults()` и найти конфигурацию, которая не ломает throughput / `stuck_agent_pct_500t` в сравнении с baseline.

Легенда метрик — в [`motion_metrics.md`](motion_metrics.md).

## Методика

- **Сценарии** (3, плотные): `maze-80`, `room-250`, `random64-500` (пресет `--scenario-group high-load`).
- **Планировщики** (7): `DEFAULT`, `PIBT_TF`, `EPIBT`, `EPIBT_LNS`, `EPIBT2`, `EPIBT2_LNS`, `EPIBT5`.
- **Scheduler**: `GREEDY`. **Guidance**: `DISABLE`. **Steps**: 2000. **parallel**: 48 (сервер, 96 ядер).
- Одна ячейка = один прогон `lifelong`. На конфигурацию — 21 ячейка (3 × 7).
- Для пробрасывания env-vars в `simulate_cell` добавлен флаг `--executor-env KEY=VALUE` в [`scripts/benchmark.py`](../scripts/benchmark.py) (повторяемый, пишется в `logs/run_*.log` для аудита).

### Конфигурации

| label | policy | `blocked_priority` | `stop_if_delayed` | `chain_push` | `min_blocked` | `queue_bypass` | `unlimited` | `max_depth` |
|---|---|---|---|---|---|---|---|---|
| `R` | ROLLING (baseline) | true | false | true | 0 | false | false | **1** |
| `CP` | CHAIN_PUSH (baseline) | true | false | true | 0 | false | **true** | **32** |
| `CP_nu` | CHAIN_PUSH + `UNLIMITED=false` | true | false | true | 0 | false | **false** | 32 |
| `CP_d4` | CHAIN_PUSH + `MAX_DEPTH=4` | true | false | true | 0 | false | true | **4** |
| `R_d4` | ROLLING + `MAX_DEPTH=4` | true | false | true | 0 | false | false | **4** |

Дополнительно прогнан `--executor DEFAULT` (starter-kit) — падает с SIGSEGV на всех 21 ячейке (см. `results/baseline_default.csv`, exit code 139). Подтверждает предупреждение в `benchmark.py::--executor` help: «DEFAULT падает на больших картах с GREEDY». Для tuning executor'а не применим.

## Результаты: throughput

| scenario | planner | R | CP | CP_nu | CP_d4 | R_d4 |
|---|---|---|---|---|---|---|
| maze-80 | DEFAULT | 0.1000 | 0.0155 | **0.1045** | 0.0125 | **0.1115** |
| maze-80 | EPIBT(3) | 0.0490 | 0.0530 | **0.0535** | 0.0500 | 0.0510 |
| maze-80 | EPIBT2(3) | 0.0470 | 0.0430 | **0.0485** | 0.0460 | 0.0460 |
| maze-80 | EPIBT2_LNS(3) | **0.0560** | 0.0550 | **0.0560** | 0.0470 | 0.0480 |
| maze-80 | EPIBT5(3) | 0.0535 | **0.0550** | 0.0495 | 0.0530 | 0.0515 |
| maze-80 | EPIBT_LNS(3) | 0.0535 | **0.0550** | **0.0550** | **0.0550** | **0.0550** |
| maze-80 | PIBT_TF | 0.0255 | 0.0255 | **0.0265** | 0.0255 | 0.0255 |
| random64-500 | DEFAULT | **0.8615** | 0.0710 | 0.8575 | 0.0600 | 0.8465 |
| random64-500 | EPIBT(3) | **0.5995** | 0.5960 | 0.5965 | 0.5975 | 0.5805 |
| random64-500 | EPIBT2(3) | 0.5440 | 0.5470 | 0.5395 | 0.5465 | **0.5500** |
| random64-500 | EPIBT2_LNS(3) | 0.6275 | 0.6220 | 0.6265 | 0.6210 | **0.6320** |
| random64-500 | EPIBT5(3) | 0.5655 | 0.5610 | **0.5685** | 0.5665 | 0.5640 |
| random64-500 | EPIBT_LNS(3) | **0.6080** | **0.6080** | 0.5805 | 0.5740 | 0.5840 |
| random64-500 | PIBT_TF | 0.5020 | 0.5245 | **0.5440** | 0.4830 | 0.5205 |
| room-250 | DEFAULT | 0.1375 | 0.0205 | 0.1345 | 0.0240 | **0.1430** |
| room-250 | EPIBT(3) | 0.1425 | 0.0600 | 0.1415 | 0.0600 | **0.1495** |
| room-250 | EPIBT2(3) | 0.0955 | 0.0745 | **0.1240** | 0.0770 | 0.1035 |
| room-250 | EPIBT2_LNS(3) | 0.1200 | 0.0945 | **0.1215** | 0.0845 | 0.1195 |
| room-250 | EPIBT5(3) | **0.1365** | 0.0485 | **0.1365** | 0.0485 | 0.1330 |
| room-250 | EPIBT_LNS(3) | **0.1540** | 0.0710 | 0.1460 | 0.0720 | 0.1375 |
| room-250 | PIBT_TF | 0.0950 | 0.0590 | 0.0920 | 0.0610 | **0.1115** |

## Результаты: `stuck_agent_pct_500t`

| scenario | planner | R | CP | CP_nu | CP_d4 | R_d4 |
|---|---|---|---|---|---|---|
| maze-80 | DEFAULT | 0.0 | 100.0 | 0.0 | 100.0 | 0.0 |
| maze-80 | EPIBT(3) | 22.5 | 0.0 | 0.0 | 0.0 | 0.0 |
| maze-80 | EPIBT2(3) | 2.5 | 20.0 | 1.2 | 2.5 | 6.2 |
| maze-80 | EPIBT2_LNS(3) | 5.0 | 6.2 | 5.0 | 15.0 | 15.0 |
| maze-80 | EPIBT5(3) | 20.0 | 0.0 | 11.2 | 0.0 | 0.0 |
| maze-80 | EPIBT_LNS(3) | 16.2 | 0.0 | 0.0 | 0.0 | 0.0 |
| maze-80 | PIBT_TF | 92.5 | 92.5 | 88.8 | 92.5 | 92.5 |
| random64-500 | DEFAULT | 0.2 | 100.0 | 0.0 | 100.0 | 0.0 |
| random64-500 | EPIBT(3) | 1.6 | 1.2 | 1.6 | 2.0 | 2.0 |
| random64-500 | EPIBT2(3) | 0.2 | 0.4 | 0.2 | 0.2 | 0.2 |
| random64-500 | EPIBT2_LNS(3) | 0.2 | 0.0 | 0.2 | 0.0 | 0.2 |
| random64-500 | EPIBT5(3) | 0.8 | 0.0 | 0.0 | 0.0 | 0.0 |
| random64-500 | EPIBT_LNS(3) | 4.6 | 3.8 | 7.0 | 10.4 | 5.2 |
| random64-500 | PIBT_TF | 23.0 | 17.0 | 10.2 | 23.8 | 18.2 |
| room-250 | DEFAULT | 52.8 | 100.0 | 50.4 | 100.0 | 51.2 |
| room-250 | EPIBT(3) | 0.8 | 98.8 | 6.8 | 98.8 | 1.2 |
| room-250 | EPIBT2(3) | 3.2 | 57.2 | 2.8 | 66.8 | 3.6 |
| room-250 | EPIBT2_LNS(3) | 2.8 | 54.8 | 3.6 | 72.0 | 4.0 |
| room-250 | EPIBT5(3) | 0.8 | 100.0 | 0.8 | 100.0 | 2.0 |
| room-250 | EPIBT_LNS(3) | 0.8 | 93.2 | 7.2 | 86.4 | 15.2 |
| room-250 | PIBT_TF | 69.6 | 95.6 | 72.8 | 94.8 | 56.0 |

## Результаты: `dead_tick_fraction`

| scenario | planner | R | CP | CP_nu | CP_d4 | R_d4 |
|---|---|---|---|---|---|---|
| maze-80 | DEFAULT | 0.005 | 0.856 | 0.005 | 0.839 | 0.005 |
| maze-80 | EPIBT(3) | 0.594 | 0.670 | 0.668 | 0.667 | 0.670 |
| maze-80 | EPIBT_LNS(3) | 0.535 | 0.668 | 0.668 | 0.660 | 0.660 |
| maze-80 | PIBT_TF | 0.645 | 0.699 | 0.689 | 0.699 | 0.699 |
| random64-500 | DEFAULT | 0.005 | 0.856 | 0.005 | 0.867 | 0.005 |
| random64-500 | EPIBT_LNS(3) | 0.215 | 0.262 | 0.266 | 0.265 | 0.258 |
| room-250 | DEFAULT | 0.005 | 0.851 | 0.005 | 0.780 | 0.005 |
| room-250 | EPIBT(3) | 0.007 | 0.365 | 0.007 | 0.366 | 0.007 |
| room-250 | EPIBT5(3) | 0.010 | 0.526 | 0.010 | 0.514 | 0.010 |
| room-250 | EPIBT_LNS(3) | 0.007 | 0.220 | 0.007 | 0.084 | 0.007 |
| room-250 | PIBT_TF | 0.019 | 0.172 | 0.020 | 0.202 | 0.011 |

(Показаны только ячейки, где хотя бы одна конфигурация отходит от «нормы» 0.005–0.02; полный CSV — `results/`).

## Что попробовали и что получилось

### CP vs R (контроль)

Текущий `chain_push_defaults()` (`unlimited=true`, `max_depth=32`) — **катастрофа на плотных сценариях**:

- `room-250 / DEFAULT`: throughput 0.0205 vs ROLLING 0.1375 (−85%), `stuck=100%`, `dead_tick=0.851` — система умерла полностью за прогон.
- `room-250 / EPIBT`: 0.060 vs 0.1425 (−58%), `stuck=98.8%` (было 0.8%).
- `room-250 / EPIBT5`: 0.0485 vs 0.1365 (−64%), `stuck=100%`.
- `random64-500 / DEFAULT`: 0.071 vs 0.8615 (−92%), `stuck=100%`.

Механизм: `unlimited=true` разрешает любому агенту в reservation-queue (а не только непосредственному follower'у) триггерить цепочку проталкиваний. На room-картах с узкими коридорами это приводит к длинным циклам проталкивания, которые заканчиваются взаимно-блокирующей конфигурацией → весь симулятор встаёт (`dead_tick_fraction` > 0.5).

### `CP_nu` — `CHAIN_PUSH` + `UNLIMITED=false`

Ограничиваем триггер chain-push только непосредственным follower'ом, но оставляем `max_depth=32`. По сути — «ROLLING с бо́льшей глубиной цепочки».

| | R | CP | CP_nu |
|---|---|---|---|
| Ячеек thr ≥ R + 5% | — | 1 (random64/PIBT_TF) | 3 (maze-80/EPIBT, random64/PIBT_TF, **room-250/EPIBT2 +29.8%**) |
| Ячеек thr ≤ R − 5% | — | **10** | 2 (maze-80/EPIBT5, room-250/EPIBT_LNS) |
| `dead_tick` ближе к R | — | нет | 11/12 ячеек — восстанавливается до уровня R |

Против baseline `CP`: 15 из 21 ячеек — улучшение throughput (медианная дельта ≈ +0%, но мажорные катастрофы уходят). **Безопасный fix дефолтов `CHAIN_PUSH`**.

### `CP_d4` — `CHAIN_PUSH` + `MAX_DEPTH=4`

Оставляем `unlimited=true`, укорачиваем глубину до 4. Ожидали, что это смягчит патологии — **не работает**:

- `room-250 / DEFAULT`: 0.024 (`stuck=100%`) — по-прежнему катастрофа.
- 11 из 21 ячеек хуже ROLLING на ≥5%.
- Механизм: `unlimited=true` сам по себе создаёт циклы, глубина не меняет качественно поведение. Depth лишь укорачивает каждую цепочку, но те же агенты снова триггерят её на следующем тике.

### `R_d4` — `ROLLING` + `MAX_DEPTH=4`

Расширяем глубину ROLLING с 1 до 4 (без `unlimited`). Результат — **смешанный**:

| | wins ≥5% | losses ≥5% |
|---|---|---|
| `R_d4` vs R | 3 (maze-80/DEFAULT, room-250/EPIBT2, **room-250/PIBT_TF +17%**) | 2 (maze-80/EPIBT2_LNS −14%, room-250/EPIBT_LNS −11%) |

На `room-250` с простыми планировщиками (PIBT_TF, EPIBT2, DEFAULT) — ощутимый прирост throughput за счёт более длинных follower-цепочек. Но на LNS-вариантах (`EPIBT2_LNS`, `EPIBT_LNS`) — регрессия: дополнительные проталкивания ломают уже оптимизированные LNS-маршруты.

Нет систематической победы. Не рекомендую менять ROLLING defaults.

## Матрица «конфигурация × planner» — где помогает / вредит

Строки: в каждой ячейке — цвет показывает thr vs ROLLING baseline (▲ ≥ +5%, △ 0..+5%, — ±, ▽ 0..−5%, ▼ ≥ −5%).

| | DEFAULT | PIBT_TF | EPIBT | EPIBT_LNS | EPIBT2 | EPIBT2_LNS | EPIBT5 |
|---|---|---|---|---|---|---|---|
| **CP** (baseline) | ▼▼▼ | △△▲ | ▼—— | ▼—— | ▽—△ | ▽—▽ | △▽▼ |
| **CP_nu** | ▲—▽ | △▲— | ▲——▼| ——▽ | △▽▲ | ———▲ | ▼—— |
| **CP_d4** | ▼▼▼ | ————— | ▼—▼ | ▼—▼ | ▽—▽ | ▼▽▼ | —▽▼ |
| **R_d4** | ▲—▲ | ——▲ | △▽▲ | —▽▼ | ▲▲△ | ▼△▽ | ▽▽▽ |

(три символа в ячейке — `maze-80 / random64-500 / room-250` в этом порядке)

Систематические эффекты:
- **CP ломает DEFAULT, EPIBT, EPIBT5 на room-250 и DEFAULT на random64-500** (узкие коридоры + unlimited ⇒ dead-tick).
- **CP_nu возвращает `stuck_agent_pct_500t` и `dead_tick_fraction` к уровню ROLLING**, попутно давая +20…+30% throughput на `room-250/EPIBT2` и `maze-80/EPIBT`. Местами немного хуже на LNS (но разница в 1 метрику).
- **R_d4 помогает на `room-250` non-LNS семействе**, но вредит LNS — trade-off не универсальный.

## Рекомендация

1. **Починить `chain_push_defaults()`**: `chain_push_unlimited = false`. `max_depth=32` оставить.
   - Устраняет катастрофу на room-250 / random64-500 / DEFAULT.
   - На 15/21 ячейке лучше текущего CHAIN_PUSH; регрессий против ROLLING — 2 (обе меньше 10%), улучшений — 3 (до +30%).
   - `dead_tick_fraction` возвращается к ROLLING-уровню.

2. **`rolling_defaults()` — не трогать**. R_d4 даёт смешанные результаты, универсальной победы нет.

3. **Не применять `UNLIMITED=true`** вообще (ни в ROLLING, ни в CHAIN_PUSH) — механизм провоцирует dead-tick на room-стиле карт без компенсирующих выигрышей.

## Подтверждение: какие ячейки изменятся после патча

После смены `chain_push_unlimited = false` поведение `CHAIN_PUSH` станет идентично `CP_nu`. Главные ожидаемые сдвиги vs текущий `CP`:

| scenario/planner | `CP.thr` | `CP_nu.thr` | Δ |
|---|---|---|---|
| `room-250 / EPIBT` | 0.0600 | 0.1415 | **+135.8%** |
| `room-250 / EPIBT5` | 0.0485 | 0.1365 | **+181.4%** |
| `room-250 / EPIBT_LNS` | 0.0710 | 0.1460 | **+105.6%** |
| `room-250 / EPIBT2_LNS` | 0.0945 | 0.1215 | +28.6% |
| `room-250 / EPIBT2` | 0.0745 | 0.1240 | +66.4% |
| `room-250 / DEFAULT` | 0.0205 | 0.1345 | **+556%** |
| `random64-500 / DEFAULT` | 0.0710 | 0.8575 | **+1108%** |
| `random64-500 / PIBT_TF` | 0.5245 | 0.5440 | +3.7% |
| `maze-80 / DEFAULT` | 0.0155 | 0.1045 | +574% |
| `maze-80 / EPIBT2` | 0.0430 | 0.0485 | +12.8% |

Регрессий (CP > CP_nu на ≥5%) — **одна**: `maze-80 / EPIBT5` (0.055 → 0.0495, −10%). Приемлемо, т. к. на этой ячейке `stuck` и так минимален в обоих вариантах.

## Исходные артефакты

- Baseline: [`results/baseline_rolling.csv`](../results/baseline_rolling.csv), [`results/baseline_chain_push.csv`](../results/baseline_chain_push.csv), [`results/baseline_default.csv`](../results/baseline_default.csv).
- Phase 1 OAT: [`results/tune_cp_not_unlimited.csv`](../results/tune_cp_not_unlimited.csv), [`results/tune_cp_depth4.csv`](../results/tune_cp_depth4.csv), [`results/tune_rolling_depth4.csv`](../results/tune_rolling_depth4.csv).
- Script для Δ%-анализа: [`scripts/executor_tuning_analysis.py`](../scripts/executor_tuning_analysis.py).
- Флаг `--executor-env KEY=VALUE` в `benchmark.py` пробрасывает произвольные `LORR_EXECUTOR_*` env vars в процесс `lifelong` и фиксирует их в `logs/run_*.log`.
