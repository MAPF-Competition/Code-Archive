# Partition-DHM — iter1 (реализация + dense-эксперимент)

Дата: 2026-06-13. Вопрос пользователя: можно ли использовать block/cluster-PDB как DHM
(heatmap, динамически обновляемый), насколько быстро/медленно vs обычный HM. Эксперимент
на dense.

## Что сделано
`PartitionDynamicHeuristicMatrix` (`solution/src/environment/partition_dynamic_heuristic_matrix.{hpp,cpp}`):
congestion-поле на ГРАФЕ ПАРТИЦИЙ (BFS-кластеры ≤size клеток), не на cell-графе (4F).
- Свои BFS-партиции + центроид-rep'ы + CSR-граф смежности (base-вес = manhattan reps).
- congestion из movement_heatmap агрегируется на партицию (mean), penalty=round(λ·norm·scale).
- Per-target-ПАРТИЦИЮ PQ-Дейкстра по графу партиций (дедуп целей по партиции → ≤P Дейкстр).
- `get()` = congestion-EXCESS маршрута (cong−base ≥ 0); планер: `base += excess` (до компрессии).
- base-строка кешируется (статична), cong — каждый пересчёт.
- Флаги `LORR_EPIBTX_DIJKSTRA_PARTITION` (bool, default false) + `_PARTITION_SIZE` (default 16).
- Интеграция: async_step_planner (recompute), epibtx get_smart_dist_IMPL (apply). Все 7
  call-site'ов get_dynamic_hm() ветвятся; default-off → cell-DHM путь байт-в-байт. Код-ревью SHIP.

## Эксперимент (dense, EPIBTX/TOPK_HUNGARIAN/DISABLE, 10k, threads1 parallel16)
3 арма: static-HM (λ=0) / cell-DHM (λ=6, шипнутый флагман) / partition-DHM (λ=6, part=1).

### Качество (finished tasks)
| scenario | static λ0 | partition | cell-DHM |
|---|---|---|---|
| maze-A | 376 | 391 | 380 |
| maze-B | 794 | 807 | 788 |
| rand-A | 8252 | 8941 (+8%) | 10335 (+25%) |
| rand-B | 4181 | 4187 | 4724 (+13%) |
| rand-C | 13702 | 15112 (+10%) | 17254 (+26%) |
| rand-D | 7669 | 8199 (+7%) | 9300 (+21%) |
| room-A | 1526 | 1487 | 1476 |
| room-B | 732 | 719 | 773 |
| **TOTAL** | **37232** | **39843 (+7.0%)** | **45030 (+21.0%)** |

### Скорость (прямой `[DIJKSTRA]` recompute timing, threads=1)
| | recompute avg_ms | rebuilt/pass | покрытие | step overhead (rand-C) |
|---|---|---|---|---|
| partition-DHM | 0.08–6 мс | 246–256 (ВСЕ) | полное, свежее | +0.1 мс (15.4 vs 15.3) |
| cell-DHM | 10–41 мс (budget=40 cap) | 32 из ~1180 | 3%/pass, устаревшее | +2.1 мс (17.4 vs 15.3) |

## Выводы
1. **Partition-DHM работает**: +7.0% над static HM на dense (рост на rand — где congestion важен).
2. **Скорость**: recompute **~7–125× дешевле** cell-DHM + ПОЛНОЕ покрытие (cell-DHM на threads=1
   голодает по budget, обновляет 3% целей). Step-overhead ≈ ноль (как static), у cell-DHM заметный.
3. **Цена — резолюция, не покрытие**: ловит ~1/3 выигрыша cell-DHM (+7% vs +21%). У partition
   покрытие полное, но congestion на партицию (~16 клеток) грубее per-cell → теряет сигнал.
4. **Iron**: cell-DHM невозможен (OOM, строка 54МБ × тысячи целей). Partition-DHM (строка P×4B)
   — единственный feasible динамический вариант → +7%-класс vs 0.

## Следующие рычаги (закрыть gap к cell-DHM)
- Свип `dijkstra_partition_size` 16→8→4: тоньше партиции → тоньше congestion-резолюция → больше
  сигнала (ценой Дейкстры/памяти). Главный рычаг.
- Within-partition градиент (сейчас excess константен внутри партиции).
- Тюнинг λ под partition (масштаб excess иной, чем у cell-DHM).
- Включить на iron (снять iron-гейт для partition-режима) + замер — там cell-DHM=0.
- Параллелить recompute (сейчас single-thread; на threads16 ещё дешевле/полнее).

---

# ★★ FINAL — полное сравнение vs настоящий cell-DHM (2026-06-14) ★★

После iter1 доделана КАЧЕСТВЕННАЯ версия (2 фикса масштаба: нормировка congestion по
max-cell-heat как cell-DHM + congestion масштабируется длиной ребра `base_w × per-cell-penalty`)
+ харнесс сравнения `run_dhm_comparison` (LORR_DHM_COMPARE=1) + iron-gate (partition на iron).
**ИТОГ: partition-DHM ВЫКЛЮЧЕН (default-off, `dijkstra_partition=false`)** — припаркован.

## Скорость (харнесс, dense+fulfill, size=8)
- **get() ручка:** cell ~10ns, partition ~25ns → partition ×2.5 МЕДЛЕННЕЕ (node→cell→partition
  + 2 lookup'а), но обе наносекунды — нерелевантно.
- **постройка 1 строки (обновление):** cell 0.2–21мс, partition 0.002–0.6мс → **~30-85× дешевле**
  (на fulfill cell=20мс/строка, partition=0.6мс). На большой карте экономия абсолютная огромна.
- **recompute (амортизированный):** partition ~7-125× дешевле + ПОЛНОЕ покрытие (cell-DHM на
  threads1 голодает по budget=40мс → обновляет ~3% целей).

## Точность (partition_excess vs cell_excess)
- **corr 0.90-0.99** (ранжирование почти идентично настоящему DHM — это главное для планера).
- **значения НЕ точны:** exact 0-3%, ошибка по величине ±15-40%. На warehouse partition
  НЕДООЦЕНИВАЕТ congestion (~30-40%): mean по партиции размывает резкие пробки в проходах.

## Throughput vs cell-DHM (среднее 2 прогонов где указано)
| набор | guidance | partition vs cell | примечание |
|---|---|---|---|
| dense | DISABLE | **−10.8%** (rand стабильно −11..−13%) | TOTAL simple+tunel+dense −10.2% |
| dense | **GG ENABLE** | **−3.3%** (rand −2..−5%) | GG сокращает разрыв ВТРОЕ (TOTAL −3.5%) |
| tunel | DISABLE/GG | −5% но ШУМНО | редкие катастрофы (tunnel-12/20/22 до −75% в одном прогоне, флуктуации) |
| simple | оба | ≈0 | крошечные карты, congestion не важен |
| **fulfill** (parallel1 threads16) | DISABLE | **−3%** (8256→7966, 6077→5922) | cell-DHM там шипнут (dijkstra_warehouse) → partition не нужен |
| **iron** (parallel1 threads16) | DISABLE | baseline 18761 → **18482 (−1.5%)**, RAM 90ГБ | **единственная ниша**: cell-DHM=OOM (~350ГБ невозможен), partition feasible но нейтрален |

## size-свип (rand, DISABLE, vs cell-DHM) — монотонно
| size | rand Δ vs cell | партиций на iron |
|---|---|---|
| 4 | −5.5% | ~550k (дорого) |
| 8 | −11.3% | ~275k |
| 16 | −19.7% | ~137k |
| 32 | −30.3% | ~69k (дёшево) |
→ **мельче=ближе, но мельче=дороже** (теряет своё преимущество). Догнать cell-DHM нельзя,
только приблизиться (неустранимый разрыв от агрегации congestion на партицию).

## ВЕРДИКТ
**partition-DHM не может «не ухудшать скор» там, где cell-DHM работает** (малые/средние —
он там не нужен, cell-DHM дёшев и точнее). Уникальная ниша — **iron** (cell-DHM физически
невозможен), но там congestion НЕ рычаг (узкое место = навигация/доезд) → нейтрально (−1.5%).
**Чистого score-выигрыша нет нигде.** Это доказательство feasibility динамического HM на
гигантских картах (строка P×4B vs 4F×4B), не score-улучшение. **→ выключен (default-off),
наработки сохранены под флагом на случай «если cell-DHM не влезает».**

(Threading: мелкие карты гнать `--parallel 16 --threads 1`, крупные fulfill/iron —
`--parallel 1 --threads 16`; см. solution/readme/tooling/run_remote.md.)
