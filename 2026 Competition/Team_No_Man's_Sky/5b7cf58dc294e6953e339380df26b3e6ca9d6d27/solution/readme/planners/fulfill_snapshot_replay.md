# Snapshot-реплей планеров на fulfill (warehouse) — 2026-06-16

> Консолидировано из корневого `fulfill_snapshot_planner_bench.md`.

Чистый планер (без scheduler/executor) на дампленных снимках состояния. Стенд —
`scripts/epibtx_snapshot_bench.py` через `scripts/run_remote_snapshot_bench.sh`
(см. [`../tooling/epibtx_replay.md`](../tooling/epibtx_replay.md)): env/map/gg/HM
строятся один раз, каждый снимок реплеится выбранным планером, печатается
`replay_score` (одношаговый EPIBTX-objective) и сверяется с `ref_score`.

**Метрика — одношаговый score планера (качество плана на тик), НЕ
`numTaskFinished`.** Это прокси качества планера на конкретном состоянии, а не
end-to-end throughput, поэтому в [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md)
(реестр `finished`) НЕ заносится — другая метрика. **Caveat:** одношаговый score
геймабелен (sacrificial-ходы) и не строго монотонен с `numTaskFinished` — для
окончательного вердикта нужен end-to-end lifelong-прогон (см. fulfill-замеры
`finished` в [`step_vs_sync_fulfill.md`](step_vs_sync_fulfill.md)).

## Конфиг прогона

| ось | значение |
|---|---|
| сценарии | `fulfill-A` (10000 агентов), `fulfill-B` (5000), warehouse 140×500 |
| снимков | 100 на сценарий (каждые ~100 тиков, дамп EPIBTX/STEP, HM-only) |
| pipeline | HM-only (`DIJKSTRA_LAMBDA=0`, `STUCK_LAMBDA=0`, `OP_INHERIT=0`) — кросс-тиковые слои одним снимком невоспроизводимы |
| бюджет/тик | захваченный `t.budget_ms` из снапшота (~520 мс на fulfill-A, ~265 мс на fulfill-B) |
| сервер | 64 потока (2×16 физ.ядер×2), 125 GB RAM |
| дата | 2026-06-16 |

**Threading (честный wall-clock-бюджет, `parallel × внутренние ≤ 64`):**

| планер | внутренняя параллель | `--parallel` | `--threads` / env |
|---|---|---:|---|
| EPIBTX | single (фикс. multi-pass, score инвариантен к parallel) | 16 | — |
| EPIBTX_LNS | single (LNS до бюджета) | 16 | — |
| PEPIBTX_LNS | portfolio из 16 инстансов EPIBTX_LNS (best-of-N) | 1 | `LORR_THREADS=16` |
| PEPIBTX_LNS2 | shared-main MT LNS, 16 воркеров | 1 | `--threads 16` |

## Результаты

### fulfill-A (10000 агентов, `avg_ref = −163557.51`)

| планер | avg_replay | Δ vs EPIBTX_LNS | exact | avg ms | max ms | total ms |
|---|--:|--:|:--:|--:|--:|--:|
| EPIBTX | −163557.51 | −120.8% | 100/100 | 206.5 | 277.6 | 20653.5 |
| EPIBTX_LNS | 787240.52 | baseline | n/a | 422.1 | 432.2 | 42212.8 |
| **PEPIBTX_LNS** | **896528.30** | **+13.88%** | n/a | 416.9 | 423.0 | 41685.5 |
| PEPIBTX_LNS2 | 823962.39 | +4.66% | n/a | 421.1 | 427.5 | 42113.6 |

### fulfill-B (5000 агентов, `avg_ref = 427501.65`)

| планер | avg_replay | Δ vs EPIBTX_LNS | exact | avg ms | max ms | total ms |
|---|--:|--:|:--:|--:|--:|--:|
| EPIBTX | 427501.65 | −38.10% | 100/100 | 108.4 | 174.5 | 10842.1 |
| EPIBTX_LNS | 690596.20 | baseline | n/a | 262.5 | 267.7 | 26249.8 |
| **PEPIBTX_LNS** | **711469.71** | **+3.02%** | n/a | 260.5 | 264.4 | 26052.6 |
| PEPIBTX_LNS2 | 689177.50 | −0.21% | n/a | 262.5 | 267.9 | 26249.5 |

`exact` = бит-в-бит совпадение с `ref_score`. У EPIBTX `100/100` (он же
ref-планер) — валидация харнесса и сборки. У LNS-вариантов `n/a` (replay-планер ≠
ref-планер, дифф ожидаем).

## Выводы

1. **PEPIBTX_LNS — лучший на обоих сценариях.** Best-of-16 портфель независимых
   EPIBTX_LNS уверенно обходит single-thread LNS (+13.9% на A, +3.0% на B).
   Подтверждает выбор флагмана (submission 2026-06-16: `EPIBTX_LNS → PEPIBTX_LNS`).
2. **Portfolio > shared-main MT.** PEPIBTX_LNS2 (16 воркеров, общий main) даёт
   +4.7% на fulfill-A, но на fulfill-B **в ноль/чуть хуже** single-LNS (−0.21%).
   Независимый best-of-N (PEPIBTX_LNS) масштабируется по картам стабильнее, чем
   shared-main MT.
3. **Plain EPIBTX без LNS сильно отстаёт** (на fulfill-A одношаговый score уходит
   в минус). LNS-доработка на warehouse критична.
4. **Тайминг.** Все LNS-варианты упираются в бюджет (~417–422 мс на A, ~260–263 мс
   на B). EPIBTX дешевле (206/108 мс — не budget-bound, фикс. проходы), но платит
   качеством плана.

## Воспроизведение / сырьё

Per-snapshot CSV и `summary.txt` (зеркало сервера, без `--delete` при pull):

| планер | лог-папка |
|---|---|
| EPIBTX | `logs/epibtx_replay_20260616_171405/` |
| EPIBTX_LNS | `logs/epibtx_replay_20260616_171711/` |
| PEPIBTX_LNS | `logs/epibtx_replay_20260616_171913/` |
| PEPIBTX_LNS2 | `logs/epibtx_replay_20260616_172253/` |

Каждая папка: `replay_fulfill_fulfill-{A,B}_<planner>.csv` (строка на снимок:
`tick agents map_type ref_planner replay_planner ref_score replay_score rel_diff_pct solve_ms`).

```bash
./scripts/run_remote_snapshot_bench.sh --scenario fulfill --planner EPIBTX        --parallel 16
./scripts/run_remote_snapshot_bench.sh --scenario fulfill --planner EPIBTX_LNS    --parallel 16
./scripts/run_remote_snapshot_bench.sh --scenario fulfill --planner PEPIBTX_LNS   --parallel 1 --env LORR_THREADS=16
./scripts/run_remote_snapshot_bench.sh --scenario fulfill --planner PEPIBTX_LNS2 --parallel 1 --threads 16
```

## Правки кода (для replay PEPIBTX_LNS)

PEPIBTX_LNS — текущий флагман, но снапшот-реплей его не знал (`run_planner` кидал
`unknown planner`; у класса не было `get_score()`, он не наследует `EPIBTX`).
Минимально и обратимо доведено:

- [`pepibtx_lns.hpp`](../../src/planner/pepibtx/pepibtx_lns.hpp) /
  [`pepibtx_lns.cpp`](../../src/planner/pepibtx/pepibtx_lns.cpp) — поле `best_score`
  + `get_score()` (выносит уже считающийся в `run_portfolio` best-of-N score;
  портфель-путь, decomp default-off).
- [`tools/epibtx_replay.cpp`](../../../tools/epibtx_replay.cpp) — ветка
  `PEPIBTX_LNS` в `run_planner` + учёт `config.threads` в oversubscription-варнинге.
- [`scripts/epibtx_snapshot_bench.py`](../../../scripts/epibtx_snapshot_bench.py)
  — `PEPIBTX_LNS` в choices `--planner`.

**Расширенные throughput-метрики (`--metrics`) для PEPIBTX_LNS недоступны:**
портфель отбрасывает внутренности победителя (`smart_dist_dp` / `robot_desires`),
к которым обращается `compute_replay_metrics(EPIBTX&)`. Доступен только итоговый
score. Поэтому прогон без `--metrics` — единообразное сравнение по score+таймингу.
