# EPIBTX dense-компрессия дистанции + семейство EPIBTXn

> Консолидировано из корневых `EPIBTX_DENSE_COMPRESSION_AND_FAMILY.md` и
> `EPIBTX_FAMILY_RESULTS.md`. Два сюжета: (1) порт concave-компрессии дистанции
> в флагман EPIBTX, (2) семейство `EPIBTXn = EPIBTn + EPIBTX-резервация`.

Прогоны через `scripts/run_remote.sh` (remote build+run). Карты maze-A/B+room-A/B+rand-A/B/C/D:
maze-A/B, room-A/B, rand-A/B/C/D. Метрика — Σ finished tasks. Scheduler=GREEDY,
guidance=ENABLE, executor=PRIORITY_TPG, `--combined-mode`, `--delay enable`,
`--threads 1`.

---

## 1. Compression: concave-сжатие дистанции в EPIBTX (idea 1.3, порт EPIBT24/26/29)

Реализовано в `EPIBTX::get_smart_dist_IMPL`: вместо линейного `dist = base + depth`
— `dist = scale·f(base+depth)`, f ∈ {sqrt, log1p, log2=log1p∘log1p}.

**Текущее состояние (SHIP, верифицировано по `config.hpp`):** компрессия
**ВКЛЮЧЕНА дефолтом, но гейтнута по типу карты**. `kDefaults` в
[`config.hpp:1476-1478`](../../../src/utils/config.hpp): `dist_compress_mode=2`
(log1p), `dist_compress_scale=12.0`, `dist_compress_random_only=true` → активна
**только на `MapType::RANDOM`** (rand), на остальных картах
(maze/room/simple/tunnel/warehouse) — байт-в-байт прежний linear flagship (гейт в
`epibtx.cpp`). Env: `LORR_EPIBTX_DIST_COMPRESS_MODE` (0 lin / 1 sqrt / 2 log1p /
3 log2), `LORR_EPIBTX_DIST_COMPRESS_SCALE`, `LORR_EPIBTX_DIST_COMPRESS_RANDOM_ONLY`
(объявлены в `config.hpp`, парсятся в `config.cpp`). Откат одной строкой:
`dist_compress_mode=0`.

> Рекомендация «включать по типу карты» из §3 ниже **была реализована именно как
> этот гейт** (`dist_compress_random_only=true`). Источник-комментарий в старом
> `EPIBTX_DENSE_COMPRESSION_AND_FAMILY.md` ссылался на `config.hpp:978-980` /
> `epibtx.cpp:649-651` — **номера строк устарели**, фактическое расположение
> kDefaults — `config.hpp:1476-1478`. Содержательно claim верен (проверено по коду).

A/B на maze-A/B+room-A/B+rand-A/B/C/D (8 сценариев, 10000 тиков), Σ finished по всем 8 картам:

| режим | baseline (lin) | лучший вариант | прирост |
|---|--:|---|--:|
| **SYNC_STEP** | 31163 | log1p, scale 12 → **33068** | **+6.1%** |
| **STEP** | 25738 | log2, scale 16 → **30126** (log1p@8 → 28768) | **+17.1%** (log1p@8 +11.8%) |

Лестница SYNC_STEP: sqrt@8 +3.5%, **log1p@12 +6.1%**, log1p@16 +3.9%; log2 в SYNC
коллапсирует (−35…−77%). В STEP всё семейство в плюсе (sqrt +5–8%, log1p +7–12%,
log2 +10–17%).

**Эффект map-зависимый** (per-scenario, SYNC_STEP, log1p@8 vs baseline):

| карта | rand-A | rand-B | rand-C | rand-D | maze-A | maze-B | room-A | room-B |
|---|--:|--:|--:|--:|--:|--:|--:|--:|
| Δ | **+18%** | +1% | +2% | +7% | −29% | −35% | −39% | −47% |

Вывод: log1p давит доминирование «дальних» агентов в заторе → помогает на
открытых rand, вредит в узких коридорах maze/room. Net по сумме положительный
(rand даёт основную массу задач). Рекомендация: включать по типу карты (ON для
random/открытых, OFF для maze/room) — **реализовано** как `random_only` гейт.

---

## 2. Семейство EPIBTXn = EPIBTn + EPIBTX-резервация

### Что сделано

Для каждой версии линейки EPIBT создан вариант **EPIBTXn = алгоритм EPIBTn +
EPIBTX-style резервация** (по образцу существующего EPIBTX2 = EPIBT2 + резервация).
Резервация: `primitive_lock_allows` (in-progress агент выбирает только
консистентный op), `init_seed_desires` (forced seeding in-progress/in-delay),
`init_used_pos_edge_and_order`, conflict-aware `get_used`/`add_path`/`remove_path`
с directed-edge6 моделью.

**Созданы и интегрированы 32 солвера: EPIBTX5, EPIBTX6, EPIBTX7, EPIBTX8,
EPIBTX10…EPIBTX37** (EPIBTX2 уже существовал; EPIBT3/4/9 в коде нет). Новые файлы
`solution/src/planner/epibtxN/epibtxN.{hpp,cpp}`, зарегистрированы в `info.hpp`
(enum), `info.cpp` (строки+map), `shared_env_bridge.cpp` (×2 диспатча),
`executor_dispatch.cpp` (run_micro_solver), `benchmark.py` (EPIBT_FAMILY),
`CMakeLists.txt` (glob+target). **Все 32 компилируются и работают** (удалённая
сборка rc=0). Поправлено при интеграции:
- **EPIBTX7** — 4-арг конструктор (stuck_counter, как EPIBT7) → спец-диспатч в
  bridge+micro.
- **EPIBTX14** — использует EPIBT14-специфичный operations-pool
  (`get_operations14`), который bridge инициализирует только для типа EPIBT14 → у
  EPIBTX14 пул был пуст → 0 throughput. Добавлена ленивая инициализация пула в
  конструкторах EPIBTX14.

### Результаты: EPIBTXn vs EPIBTn, режим STEP (Σ finished, 10000 ticks, GG on)

| семейство | EPIBTXn обогнал EPIBTn | заметное |
|---|---|---|
| simple-1..8 | **21 / 32** | EPIBTX23 +10%, EPIBTX26/28/7/15 +6-7% |
| tunnel-2..24 | **17 / 32** | EPIBTX26 **+20%**, EPIBTX22 +17%, EPIBTX16 +15%, EPIBTX36/37/17/33 +9-12% |
| maze-A/B+room-A/B+rand-A/B/C/D (maze/room/rand) | **16 / 32** | EPIBTX27 +5%, EPIBTX35 +5%, EPIBTX16/34 +4%; регрессии до −6% |

**Вывод:** правильный порт резервации (через EPIBTX2-паттерн) даёт прирост у
большинства версий на simple/tunnel и паритет на maze-A/B+room-A/B+rand-A/B/C/D — в отличие от наивного
графта резервации в базовый EPIBT (который ранее коллапсировал SYNC_STEP −66%).
Гипотеза «EPIBTX-резервация лучше» подтверждена для STEP у большинства версий, но
не универсально (часть версий регрессирует −1..−6%, выигрыш зависит от версии и
карты).

**Лучшие EPIBTXn по STEP:** tunnel — EPIBTX26 (3932), EPIBTX22 (3999), EPIBTX33
(3981); maze-A/B+room-A/B+rand-A/B/C/D — EPIBTX34 (33461), EPIBTX27 (33065), EPIBTX26 (33257).

### Семейство на maze-A/B+room-A/B+rand-A/B/C/D-STEP — единая `/max` шкала (отдельный прогон)

Один прогон, 39 планировщиков × 8 maze-A/B+room-A/B+rand-A/B/C/D = 312 ячеек. `SYNC_STEP` у
EPIBTX-семейства мёртв (см. оговорки), поэтому общая честная площадка — STEP.
**MAX = 26140 (EPIBTX5)**, флагман EPIBTX = 25674.

| планировщик | Σ maze-A/B+room-A/B+rand-A/B/C/D | cur/max | vs EPIBTX |
|---|--:|--:|--:|
| EPIBTX5 ★ | 26140 | 1.00 | +1.8% |
| EPIBTX35 | 26136 | 1.00 | +1.8% |
| EPIBTX7 | 26038 | 1.00 | +1.4% |
| EPIBT20 (база) | 25953 | 0.99 | +1.1% |
| EPIBTX22 | 25931 | 0.99 | +1.0% |
| EPIBTX29 | 25862 | 0.99 | +0.7% |
| EPIBTX26 | 25858 | 0.99 | +0.7% |
| EPIBT27 (база) | 25800 | 0.99 | +0.5% |
| EPIBTX28 | 25737 | 0.98 | +0.2% |
| **EPIBTX (флагман)** | 25674 | 0.98 | +0.0% |
| EPIBTX20 | 25639 | 0.98 | −0.1% |
| EPIBTX30 | 25626 | 0.98 | −0.2% |
| EPIBTX34 | 25605 | 0.98 | −0.3% |
| EPIBTX18 | 25587 | 0.98 | −0.3% |
| EPIBTX21 | 25573 | 0.98 | −0.4% |
| EPIBTX36 | 25559 | 0.98 | −0.4% |
| EPIBTX15 | 25528 | 0.98 | −0.6% |
| EPIBTX19 | 25516 | 0.98 | −0.6% |
| EPIBT (база) | 25506 | 0.98 | −0.7% |
| EPIBTX16 | 25494 | 0.98 | −0.7% |
| EPIBTX6 | 25471 | 0.97 | −0.8% |
| EPIBTX14 | 25425 | 0.97 | −1.0% |
| EPIBTX27 | 25393 | 0.97 | −1.1% |
| EPIBTX10 | 25378 | 0.97 | −1.2% |
| EPIBTX2 | 25307 | 0.97 | −1.4% |
| EPIBTX37 | 25305 | 0.97 | −1.4% |
| EPIBTX32 | 25235 | 0.97 | −1.7% |
| EPIBTX8 | 25155 | 0.96 | −2.0% |
| EPIBTX33 | 25099 | 0.96 | −2.2% |
| EPIBTX25 | 25000 | 0.96 | −2.6% |
| MSEPIBTX | 24996 | 0.96 | −2.6% |
| EPIBTX17 | 24943 | 0.95 | −2.8% |
| EPIBTX23 | 24884 | 0.95 | −3.1% |
| EPIBTX24 | 24772 | 0.95 | −3.5% |
| EPIBTX11 | 24751 | 0.95 | −3.6% |
| EPIBTX31 | 24690 | 0.94 | −3.8% |
| EPIBTX13 | 24595 | 0.94 | −4.2% |
| EPIBTX12 | 24592 | 0.94 | −4.2% |
| EPIBT26 (база) | 24543 | 0.94 | −4.4% ⚠maze-B miss |

- Обгоняют флагман: **7/33** — EPIBTX5 (+1.8%), EPIBTX35 (+1.8%), EPIBTX7 (+1.4%),
  EPIBTX22 (+1.0%), EPIBTX29 (+0.7%), EPIBTX26 (+0.7%), EPIBTX28 (+0.2%).
- Медиана Δ = **−0.8%**, разброс от +1.8% до −4.2%.
- **Всё в пределах ±2% = зона 1-run шума** (variance ~1–3%). Системного выигрыша
  порта резервации над флагманом на maze-A/B+room-A/B+rand-A/B/C/D нет — паритет.

### Оговорки

- **SYNC_STEP у EPIBTX-семейства мёртв** (≈0, как показал пилот EPIBTX6):
  компактная EPIBTX-резервация в micro-пайплайне (где много in-progress агентов)
  форсит их в невозможные op'ы → idle. Рабочий режим семейства — **STEP**. DEFAULT
  слабее.
- Сравнение проведено 1-run (variance ~1-3%); для шиппинга нужен 3-run median.
- CSV maze-A/B+room-A/B+rand-A/B/C/D-сравнения: `logs/epibtx_vs_epibt_dense_STEP.csv`.
- Числа §1 (compression) и §2 (family) — **РАЗНЫЕ прогоны/baseline** (компрессия
  мерилась только на EPIBTX, отдельным прогоном); напрямую не складываются.

---

## Итоговые выводы

1. **Чемпионы (SYNC_STEP-эпоха, GREEDY):** maze-A/B+room-A/B+rand-A/B/C/D — EPIBT27 (concave-компрессия);
   simple/tunnel — EPIBTX. Причина maze-A/B+room-A/B+rand-A/B/C/D-преимущества EPIBT26/27/29 — concave-сжатие
   дистанции, которой у EPIBTX не было.
2. **Порт компрессии в EPIBTX** даёт системный выигрыш на maze-A/B+room-A/B+rand-A/B/C/D (+6% SYNC /
   +12–17% STEP, вне шума), особенно на открытых rand → зашит дефолтом под
   `random_only` гейтом.
3. **Семейство EPIBTXn** на maze-A/B+room-A/B+rand-A/B/C/D-STEP — паритет с флагманом (±2%, в шуме); порт
   EPIBTX-резервации в базовые EPIBTn системного плюса на maze-A/B+room-A/B+rand-A/B/C/D не даёт.
