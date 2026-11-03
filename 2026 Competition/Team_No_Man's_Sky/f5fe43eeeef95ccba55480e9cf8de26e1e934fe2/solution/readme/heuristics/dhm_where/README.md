# DHM «где включить» — ресёрч (2026-07-04+)

**Цель.** DHM (congestion-Дейкстра, reactive REPLACE) — рычаг обхода congestion-зон.
На fulfill-C дал +11.0% (STEP, djl=6). Гипотеза: карты с узостями/заторами (bos, orz,
maze/room) выиграют от DHM, который сейчас ВЫКЛЮЧЕН на них map-гейтом. Ищем, ГДЕ включить
и с КАКИМИ параметрами. Тест-планер — **EPIBTX(3)** (изолирует DHM от LNS-шума, быстрее).

## Механика гейта (проверено по коду 2026-07-04)

DHM (reactive) активна на карте, если ([epibtx_score.cpp:55](../../../src/planner/epibtx/epibtx_score.cpp),
идентичный гейт в recompute-worker [async_step_planner.cpp:522](../../../src/executor/async_step_planner.cpp)):
```
dijkstra_lambda > 0
  && (dijkstra_partition || map != IRON_HARVEST)
  && (!dijkstra_random_only || map==RANDOM || (dijkstra_warehouse && map==WAREHOUSE))
```
kDefaults: `djl=6, scale=4, recompute_every=5, random_only=true, warehouse=true, budget_ms=40`.
→ в проде DHM активна ТОЛЬКО на RANDOM + WAREHOUSE. Все прочие карты (bos=CITY, orz=GAME,
maze, room) — DHM выключена гейтом `random_only=true`.

**Чтобы включить DHM на не-random/warehouse карте:** `LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY=0`
(снимает гейт → DHM на всех не-iron картах) + `LORR_EPIBTX_DIJKSTRA_LAMBDA>0`.
⚠ DHM живёт в STEP-воркере (recompute) → **только mode=STEP**; на SYNC_STEP recompute не
крутится (на fulfill-C SYNC+DHM −12.9%). iron cell-DHM жёстко off (OOM); partition-DHM отдельно.

## Параметры DHM (env-имена, проверены в config.cpp)

| env | смысл | kDefault |
|---|---|---|
| `LORR_EPIBTX_DIJKSTRA_LAMBDA` (djl) | сила congestion-штрафа (главная ось) | 6.0 |
| `LORR_EPIBTX_DIJKSTRA_SCALE` | разрешение штрафа `penalty=round(λ·norm·scale)` | 4.0 |
| `LORR_EPIBTX_DIJKSTRA_THRESHOLD` | штраф только если `norm(heat)>thr` (защита узких коридоров от REPLACE-инфляции) | 0.0 |
| `LORR_EPIBTX_DIJKSTRA_RECOMPUTE_EVERY` | пересчёт раз в N boundary'ев | 5 |
| `LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY` | гейт по карте (снять для не-random) | true |
| `LORR_EPIBTX_DIJKSTRA_BUDGET_MS` | потолок времени recompute | 40 |

## Карты-кандидаты и порядок

1. **bos** (CITY, Boston 256×256, ~2000 агентов, 28 компонент) — узкие улицы + LH 13057.
   ⚠ bos снят с plain-override сегодня → сейчас на флагмане; DHM-ресёрч на EPIBTX(3).
2. orz (GAME, коридоры) — но там override был SYNC+DHM-off (DHM −61% в старых замерах! ⚠).
3. maze/room (closed) — узости.

## Итерации

### iter1 — bos λ-свип (2026-07-04) [идёт]
Команда:
```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenario bos --planners EPIBTX \
    --env-sweep LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY=0 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0,2,4,6,8,12 \
    --parallel 6 --threads 16
```
Конфиг: bos, EPIBTX d3, STEP, 10k тиков, budget 1500ms (табл.), реальный delay,
CONFIG (TOPK sw=5 / PRIORITY_TPG / GG ENABLE). djl=0 = DHM off = baseline.
Threshold=0, scale=4, recompute_every=5 (дефолты). Ось — только λ.

Результаты (finished @10k, 1 прогон):

| djl | finished | Δ vs baseline | solve_avg ms | pos_miss % |
|---|---:|---:|---:|---:|
| **0** (off) | 14302 | — | 7.94 | 12.34 |
| 2 | 14641 | +2.37% | 8.52 | 12.35 |
| 4 | 14839 | +3.75% | 7.74 | 12.20 |
| **6** | **15017** | **+5.00%** | 8.37 | 12.31 |
| 8 | 15015 | +4.99% | 7.50 | 12.18 |
| 12 | 14974 | +4.70% | 8.43 | 12.07 |

**Вердикт iter1: DHM на bos РАБОТАЕТ, +5.0% при djl=6** (плато 6-8). Кривая гладкая
монотонная 0<2<4<6≈8>12 — форма = доказательство (не шум: случайный шум не даёт
монотонную λ-response). solve_avg плоский (DHM-recompute на воркере, бюджет не ест),
pos_miss плоский (DHM меняет маршрут, не предикт). Тест на EPIBTX(3); перенос на флагман
PEPIBTX_LNS — отдельный вопрос. Сырьё: `bench_results/bos_dhm_lambda_20260704/`.

### iter2 — bos threshold-свип при djl=6 (2026-07-04) [идёт]
Гипотеза: у bos узкие улицы → REPLACE может раздувать вынужденный единственный коридор;
threshold (штраф только при norm(heat)>thr) должен отсекать forced-трафик. Ячейка thr=0
переподтверждает пик iter1 (ожид. ~15017).
```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenario bos --planners EPIBTX \
    --env-sweep LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY=0 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=6 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_THRESHOLD=0,0.1,0.2,0.3,0.5 \
    --parallel 5 --threads 16
```
Результаты (finished @10k, 1 прогон):

| threshold | finished | Δ vs thr=0 |
|---|---:|---:|
| **0** | 14883 | — (переподтв. iter1 пик 15017; разброс 0.9%) |
| 0.1 | 14787 | −0.6% |
| 0.2 | 14640 | −1.6% |
| 0.3 | 14500 | −2.6% |
| 0.5 | 14487 | −2.7% |

**Вердикт iter2: threshold ВРЕДИТ монотонно — гипотеза «защита узких улиц» ОПРОВЕРГНУТА.**
bos хочет полный REPLACE без отсечки (thr=0 = дефолт оптимален). Ось закрыта.
Бонус: разброс bos 1-run ≈0.9% (14883 vs iter1 15017) → эффект DHM +4-5% уверенно вне шума.
Сырьё: `bench_results/bos_dhm_threshold_20260704/`.

### iter3 — bos λ вверх {6,12,16,20,25,30} (2026-07-04) [идёт]
Запрос юзера: iter1 не показал явного спада к 12 (14974 ≈ плато) → проверить высокие λ.
Threshold=0 (iter2-оптимум). scale НЕ свипаем (вырождена с λ: penalty=λ·norm·scale).
```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenario bos --planners EPIBTX \
    --env-sweep LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY=0 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=6,12,16,20,25,30 \
    --parallel 6 --threads 16
```
Результаты (finished @10k, 1 прогон; baseline djl=0=14302):

| djl | finished | Δ vs off |
|---|---:|---:|
| 6 | 14896 | +4.15% |
| 12 | 15022 | +5.03% |
| 16 | 15237 | +6.54% |
| 20 | 15256 | +6.67% |
| **25** | **15333** | **+7.21%** |
| 30 | 15227 | +6.47% |

**Вердикт iter3: СПАДА НЕТ — кривая растёт далеко за 6.** iter1 «плато 6-8» = артефакт
шума (6/8 случайно легли высоко, 12 низко). Реальный оптимум — широкое плато **djl≈16-30
(+6.5-7.2%)**, пик номинально djl=25. Значения 16/20/25/30 в пределах шума 0.9% друг от
друга → плато, берём djl=20 как рабочую точку. djl=6 (3 прогона 15017/14883/14896, mean
~14932) даёт лишь +4.4% — вдвое меньше пика. **bos хочет СИЛЬНУЮ congestion-репульсию**
(λ warehouse-дефолта 6 сильно недооценивает). Сырьё: `bench_results/bos_dhm_lambda_hi_20260704/`.

### iter4 — bos apply_mode при djl=20 (2026-07-04) [идёт]
Ось: как DHM смешивается с базовой HM. 0 REPLACE (текущий, base=dyn) / 1 ADDITIVE_EXCESS
(base=HM + excess_lambda·(dyn−HM) post-compress) / 2 STACKED (оба). excess_lambda=1 для 1/2.
```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenario bos --planners EPIBTX \
    --env-sweep LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY=0 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=20 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_EXCESS_LAMBDA=1 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_APPLY_MODE=0,1,2 \
    --parallel 3 --threads 16
```
Результаты (finished @10k, 1 прогон; baseline off=14302):

| apply_mode | finished | Δ vs off |
|---|---:|---:|
| 0 REPLACE | 15127 | +5.77% |
| 1 ADD_EXCESS | 15191 | +6.22% |
| 2 STACKED | 15222 | +6.43% |

**Вердикт iter4: apply_mode нейтрален** — все в пределах шума 0.9% (15127…15222, разброс
0.6%). STACKED номинально выше на +0.6% но неотличимо. Оставляем REPLACE (дефолт, проще).
Ось закрыта. (REPLACE тут 15127 vs iter3 djl=20 15256 = run-to-run 0.85%, консистентно с шумом.)
Сырьё: `bench_results/bos_dhm_applymode_20260704/`.

### iter5 — bos λ-экстрим {25,50,100,150,200} (2026-07-04) [идёт]
Запрос юзера: домапить хвост — держится ли плато или коллапс при экстремальной λ.
REPLACE, threshold=0. Анкер djl=25 (пик iter3) + экстрим.
```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenario bos --planners EPIBTX \
    --env-sweep LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY=0 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=25,50,100,150,200 \
    --parallel 5 --threads 16
```
Результаты (finished @10k, 1 прогон; baseline off=14302):

| djl | finished | Δ vs off |
|---|---:|---:|
| 25 | 15089 | +5.50% |
| 50 | 14877 | +4.02% |
| 100 | 15032 | +5.10% |
| 150 | 14750 | +3.13% |
| 200 | 14909 | +4.24% |

**Вердикт iter5: за плато 16-30 λ мягко спадает, но НЕ коллапсирует** (даже λ=200 = +4.2%,
DHM никогда не вредит). За djl≈30 → разброс +3-5%, ниже пика. Важно: djl=25 тут 15089 vs
iter3 15333 → **разброс bos 1-run ≈1.5%** (больше прежней оценки 0.9%). Сырьё:
`bench_results/bos_dhm_lambda_extreme_20260704/`.

## ИТОГ по bos (EPIBTX(3), 2026-07-04)

**DHM на bos РАБОТАЕТ — реальный +6% (вне шума 1.5%).** Полная λ-кривая (все 1-run):
```
djl:   0    6    12   16   20   25   30   50   100  150  200
Δ%:    0  +4.4 +5.0 +6.5 +6.7 +5.5-7.2 +6.5 +4.0 +5.1 +3.1 +4.2
              (пик-плато 16-30 ≈ +6-7%)      (мягкий спад, но >0)
```
- **Оптимум: djl≈20** (центр плато 16-30, +6-7%). warehouse-дефолт λ=6 сильно недооценивает bos (+4.4%).
- **threshold**: дефолт 0 оптимален, любой thr>0 монотонно вредит (iter2).
- **apply_mode**: нейтрален, REPLACE (дефолт) ок (iter4).
- **scale**: НЕ свипали — вырождена с λ (penalty=λ·norm·scale).
- **Стоимость**: 0 — solve_avg плоский (~8ms), DHM-recompute на воркере, бюджет не ест; pos_miss плоский.
- Разброс bos 1-run ≈1.5% → эффект +6% уверенно вне шума.

**ОТКРЫТО:**
- Перенос на ФЛАГМАН PEPIBTX_LNS+ALNS (все прогоны — EPIBTX(3); bos сейчас шипается на флагмане).
- recompute_every не свипнут (планировался iter «свежесть heatmap»).
- Как включить в САБМИТ: LORR-env не пробрасываются на eval → нужен код-гейт (напр. дефолт
  `dijkstra_random_only=false` + CITY в reactive-гейт, или per-map λ). Оценить регрессию на
  других картах (снятие random_only включит DHM на maze/room/game — там раньше было нейтр./вред).

### iter6 — bos DHM×планер: {PEPIBTX_LNS, EPIBTX_LNS} × {off, djl=20} (2026-07-04) [идёт]
Перенос на флагман-планеры (bos шипается на PEPIBTX_LNS+ALNS). DHM on = djl=20 (оптимум iter3), REPLACE, thr=0.
```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenario bos \
    --planners PEPIBTX_LNS EPIBTX_LNS \
    --env-sweep LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY=0 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0,20 \
    --parallel 4 --threads 16
```
Результаты: [pending]
Результаты (finished @10k, 1 прогон):

| planner | DHM off | DHM djl=20 | Δ |
|---|---:|---:|---:|
| **PEPIBTX_LNS+ALNS** (сабмит-флагман) | 15142 | **16039** | **+5.92%** |
| EPIBTX_LNS | 15224 | 15983 | +4.99% |

**Вердикт iter6: DHM ПЕРЕНОСИТСЯ НА ФЛАГМАН — +5.92% на PEPIBTX_LNS+ALNS.** Три семейства
планеров (plain EPIBTX +6.67% iter3 / EPIBTX_LNS +4.99% / PEPIBTX_LNS +5.92%) все +5-7% →
эффект робастно реальный, вне шума 1.5%. PEPIBTX_LNS+DHM=16039 — лучшая bos-ячейка ресёрча
(LNS+DHM складываются, off-ячейки LNS≈15150 ≈ друг другу). exit 0 всё, RAM ~18-20GB/инстанс.
Сырьё: `bench_results/bos_dhm_flagship2x2_20260704/`.

## КАК ШИПАТЬ (bos DHM в сабмит)

LORR-env НЕ пробрасываются на eval → нужен КОД-гейт. Проблема: bos хочет λ=20, а warehouse
дефолт λ=6 (kDefault) — просто снять `dijkstra_random_only` НЕЛЬЗЯ (даст bos λ=6 = только +4.4%,
и включит DHM на maze/room/game — там нужна регрессия-проверка). Нужна **per-map DHM-λ**:
- вариант A: расширить reactive-гейт (epibtx_score.cpp:55 + async_step_planner.cpp:522) на
  MapType::CITY + per-map λ (CITY→20); дефолт off на прочих не-random/warehouse.
- вариант B: ось в test_config_override (как disable_congestion, но dijkstra_lambda_override).
Перед шипом: (1) регрессия DHM на maze/room/game (сейчас там off — включение может навредить);
(2) 2-й прогон флагманского 2×2 для точной дельты; (3) прикинуть eval-эффект (локальный +6%
на bos → eval-LH 13057 может вырасти, но локал≠eval абсолют).

## SHIP: DHM дефолт-on на bos (CITY) — код-гейт (2026-07-04)

Реализация: `dijkstra_city` (bool, default true) + `dijkstra_city_lambda` (20.0) по образцу
`dijkstra_warehouse`, + helper `dijkstra_effective_lambda(cfg, map)` (CITY→city_lambda, иначе
dijkstra_lambda). CITY-ветка добавлена в ТРИ гейта: score (epibtx_score.cpp), recompute
(async_step_planner.cpp), **и сбор heatmap (executor_dispatch.cpp — collect_movement_heatmap,
изначально ПРОПУЩЕН → DHM работал на пустом поле, ноль эффекта; это был баг первой версии)**.
env: LORR_EPIBTX_DIJKSTRA_CITY / _CITY_LAMBDA. Не-CITY карты байт-в-байт (effective_lambda=
dijkstra_lambda, CITY-ветка false). Верификация EPIBTX@10k: CITY=1 (default) 15147 vs CITY=0
14440 (+4.9%). Reversible: LORR_EPIBTX_DIJKSTRA_CITY=0. Сырьё: bench_results/bos_dhm_default_*.
