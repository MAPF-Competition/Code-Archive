# PEPIBTX cluster — fulfill A/B 10k sweep (planning-24, 2026-06-29)

Ветка `planning-24/pepibtx-cluster`. Цель: параллельный plain EPIBTX через
cap-bounded кластеризацию агентов. Acceptance: PEPIBTX `numTaskFinished` ≥ single
EPIBTX вне шума на fulfill-A И fulfill-B.

## Команда
```
./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners EPIBTX PEPIBTX \
    --env-sweep LORR_PEPIBTX_CLUSTER_MAX_AGENTS=100,200,400 \
    --steps 10000 --parallel 4 --threads 16 --build-jobs 64
```
Конфиг: STEP mode (флагман-дефолт), scheduler/executor/guidance = CONFIG (дефолт
TOPK_HUNGARIAN_GREEDY+BACKGROUND / PRIORITY_TPG / DISABLE), реальный pDelay, depth=3.
EPIBTX-строки гнались ×3 (env игнорируется) → оценка within-run шума.

## Результаты (numTaskFinished, 10000 тиков)

| scenario | EPIBTX (×3) | cap100 | cap200 | cap400 |
|---|--:|--:|--:|--:|
| fulfill-A | 20319 / 20534 / 20561 (avg 20471, σ 1.2%) | 5142 (**−74.9%**) | 7459 (**−63.6%**) | 9616 (**−53.0%**) |
| fulfill-B | 30526 / 30465 / 30426 (avg 30472, σ 0.3%) | 18187 (**−40.3%**) | 25090 (**−17.7%**) | 27597 (**−9.4%**) |

## Вердикт: ОТРИЦАТЕЛЬНЫЙ (вне шума на обеих картах)

EPIBTX 3-прогона шум 0.3-1.2% → дельты PEPIBTX (−9.4..−74.9%) ДАЛЕКО вне шума.
Монотонно: больше cap → меньше регресс (меньше кластеров/границ → меньше
маскирования → ближе к single EPIBTX). При cap→N деградирует ровно в baseline.

**Механизм (по данным, НЕ баг):** plannerErr (~1.6M fulfill-A) и schedErr высоки у
ОБОИХ (STEP-артефакт predict vs actual + executor GO/STOP), PEPIBTX не хуже → план
валиден, краша/invalid-actions нет. Регресс = на плотном warehouse весь агент-сет ≈
ОДИН конфликт-компонент; cap-split рвёт его на чанки, теряя cross-cluster push-chains
(которыми EPIBTX разруливает плотный затор), маскирование топит граничных агентов в
WAIT. Каждый кластер локально лёгкий (op_accept↑, solve_ms↓), но глобальная
координация потеряна → меньше движущихся агентов → ниже throughput.

Совпадает с приором линзы C (`solution/loop_ideas/pepibtx/C_cluster_partition.md`):
cluster-decomp на плотных fulfill/iron/tunnel вырождается; ниша — средняя плотность +
budget-bound, не warehouse. Для submission PEPIBTX остаётся default-off; флагман
EPIBTX/EPIBTX_LNS не затронут.

Файлы: `benchmark_results_fulfill-{A,B}.csv` (полная диагностика по ячейкам),
`raw_combined.csv` (объединённый дамп).
