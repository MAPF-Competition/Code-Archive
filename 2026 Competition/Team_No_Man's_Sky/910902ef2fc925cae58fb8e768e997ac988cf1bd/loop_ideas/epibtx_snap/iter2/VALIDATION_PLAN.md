# iter2 — план валидации (throughput-корреляция метрик)

Цель: набрать {config → throughput} с РАЗБРОСОМ, посчитать стенд-метрики тех же конфигов,
корреляция Spearman/Pearson каждой метрики vs реальный throughput. Победитель — наибольший
УСТОЙЧИВЫЙ per-scenario Spearman, проходящий anti-gaming (gate ранжируется ниже base).

## Config-набор (6 точек; все воспроизводимы run_remote.sh И стендом)

| имя | флаги (env / planner) | ожидание throughput | стенд-различим? |
|---|---|---|---|
| `base` | (нет) planner EPIBTX | референс (fulfill-B ~29.7k) | да (база) |
| `lns` | LORR_PLANNER=EPIBTX_LNS | высокий (~34.7k, +17%) | да (другой планер) |
| `passes1` | LORR_EPIBTX_SOLVE_PASSES=1 | ниже base (нет multi-pass refine) | да |
| `passes8` | LORR_EPIBTX_SOLVE_PASSES=8 | ≈base / чуть выше | да |
| `depth2` | LORR_EPIBT_DEPTH=2 | ниже (короткий горизонт) | да (⚠ меняет масштаб magnitude-колонок — полагаться на per-scenario Spearman/ранги) |
| `gate` | LORR_EPIBTX_SCORE_GATE=1 | КОЛЛАПС (tunnels −95..−99%, fulfill→2.4k) | да — gold separator anti-gaming |

ВАЖНО: флаг глубины — `LORR_EPIBT_DEPTH` (НЕ `LORR_EPIBTX_DEPTH`; спека ошиблась). default 3.
`congoff` (dijkstra/stuck off) на стенде = base (стенд уже HM-only) → НЕ включён (tie в X).

## Сценарии (3 типа — gate ведёт себя по-разному)

- **fulfill-B** (warehouse, главный; gate-коллапс): `--parallel 1 --threads 16`.
- **tunel** (туннели, gate −99%, sacrificial-ходы критичны): `--parallel 16 --threads 1`.
- **rand-A** (open random, gate нейтрален/+): `--parallel 16 --threads 1` (через dense-группу).

Все 10000 тиков, реальный pDelay (НЕ --delay disable).

## Real-sim throughput (run_remote.sh, серийно; ~15 мин/конфиг на fulfill-B)

```
# base + passes-варианты + depth2 + gate на fulfill-B (по одному; показать команду перед каждым):
./scripts/run_remote.sh --scenarios fulfill-B --planners EPIBTX --threads 16 --parallel 1 --steps 10000
./scripts/run_remote.sh --scenarios fulfill-B --planners EPIBTX_LNS --threads 16 --parallel 1 --steps 10000
./scripts/run_remote.sh --scenarios fulfill-B --planners EPIBTX --threads 16 --parallel 1 --steps 10000 --env-sweep LORR_EPIBTX_SOLVE_PASSES=1
... (passes8, depth2, gate аналогично через --env-sweep)
# tunel / dense (мелкие): --parallel 16 --threads 1
```
throughput из logs/benchmark_results_*.csv колонка `finished tasks` (= numTaskFinished) или out.json.

## Стенд-метрики (run_remote_snapshot_bench.sh, серийно — guard взаимоисключает с real-sim)

```
# per config (--metrics; --env прокидывает флаги, planner через --planner):
./scripts/run_remote_snapshot_bench.sh --scenario tunel dense fulfill --metrics --parallel 16  # base
./scripts/run_remote_snapshot_bench.sh --scenario ... --metrics --planner EPIBTX_LNS           # lns
./scripts/run_remote_snapshot_bench.sh --scenario ... --metrics --env LORR_EPIBTX_SOLVE_PASSES=1 # passes1
... (fulfill отдельной командой --parallel 1)
```
Каждый прогон → logs/epibtx_replay_<ts>/replay_*.csv с доп-колонками.

## Корреляция

```
# для каждого (config,scenario): aggregate per-snapshot CSV → stand_metrics.csv
python3 scripts/epibtx_metric_correlation.py aggregate <replay_csv> --config <C> --scenario <S>
# затем:
python3 scripts/epibtx_metric_correlation.py correlate --stand stand_metrics.csv \
    --throughput throughput.csv --base-config base --bad-config gate
```
throughput.csv заполнить вручную из real-sim CSV: `config,scenario,throughput`.

## Acceptance (объявлено заранее)
- Новая метрика обязана дать перScen-Spearman заметно выше |old_score| (цель: ≥+0.3 абс., особенно
  на warehouse где old_score слаб) И пройти anti-gaming (gate ниже base на tunel/fulfill).
- Если ни одна не бьёт old_score устойчиво — честно сообщить (метрика не найдена), не выдавать шум за успех.
