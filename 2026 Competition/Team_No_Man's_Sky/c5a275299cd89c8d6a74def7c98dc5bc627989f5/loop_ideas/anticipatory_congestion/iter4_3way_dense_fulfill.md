# 3-way: без DHM / обычный DHM / anticipatory-only — dense + fulfill-A/B

**Дата:** 2026-06-20. **Запрос пользователя:** выяснить как работает **без DHM**, **с обычным DHM**, и
**с anticipatory-only DHM** на трёх группах: dense, fulfill-A, fulfill-B.

## Режимы (env поверх флагмана CONFIG: EPIBTX·STEP / TOPK_HG·BG / PRIORITY_TPG / GG ENABLE)

| режим | конфиг | что значит |
|---|---|---|
| без DHM | `dijkstra_lambda=0, anticipatory_lambda=0` | чистый HM, без congestion-эвристики |
| обычный DHM | `dijkstra_lambda=6, anticipatory_lambda=0` | reactive — штраф по накопленному movement_heatmap («прошлое») |
| ant-only | `dijkstra_lambda=0, anticipatory_lambda=6` | adaptive DHM-поле ТОЛЬКО из guide-русла TrafficFlow («будущее») |
| both (бонус) | `dijkstra_lambda=6, anticipatory_lambda=6` | reactive + anticipatory суммарно |

`anticipatory_radius=0` (в прошлой итерации radius>0 оказался вредным для anticipatory). DHM во всех
режимах адаптивный (пересчёт каждые 5 boundary) — НЕ статика (статику проверяли в Фазе 3, регрессировала).

## Команды

dense (мелкие карты, `--parallel 16 --threads 1`):
```bash
./scripts/run_remote.sh --scenario dense \
    --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0,6 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_LAMBDA=0,6 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_RADIUS=0,2 --threads 1 --parallel 16
```
fulfill (warehouse, `--parallel 2 --threads 16`):
```bash
./scripts/run_remote.sh --scenario fulfill-B fulfill-A \
    --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0,6 \
    --env-sweep LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_LAMBDA=0,6 --threads 16 --parallel 2
```
10000 ticks, реальный pDelay, 1 прогон/ячейку. dense — radius=0 slice прошлого 3D-свипа.

## Результаты (finished = numTaskFinished)

| режим (dj, ant) | dense Σ8 | fulfill-B (5000 агентов) | fulfill-A (10000 агентов) |
|---|---|---|---|
| без DHM (0,0) | 62592 | 28011 | 18253 |
| **обычный DHM (6,0)** | 62525 | **34539** | **21033** |
| **ant-only (0,6)** | **63043** | 29876 | 17792 |
| both (6,6) | 62802 | 31816 | 19144 |
| **обычный-DHM прирост vs без DHM** | −0.1% | **+23.3%** | **+15.2%** |
| **ant-only vs обычный DHM** | **+0.83%** | **−13.5%** | **−15.4%** |

dense per-map (ant-only vs обычный DHM): rand-A +0.7%, rand-B +0.3%, rand-C +0.9%, rand-D +1.0%,
maze-A +7.8%, maze-B −2.0%, room-A +0.7%, room-B +3.7%.

## Выводы

**Congestion-сигнал нужен РАЗНЫЙ по типу карты — чёткий map-split:**

1. **warehouse (fulfill-A/B): обычный reactive DHM ДОМИНИРУЕТ.** +23.3% (fulfill-B) / +15.2% (fulfill-A)
   над без-DHM — дельты огромные, ВНЕ шума (warehouse 1-run ~1-3%). Anticipatory-only сильно хуже
   (−13.5% / −15.4%); на fulfill-A ant-only (17792) даже ХУЖЕ чем вообще без DHM (18253). `both` хуже
   чистого reactive (−7.9% / −9.0%) — anticipatory добавляет шум к точному reactive.
   **Причина:** на warehouse есть реальные bottleneck-заторы (узкие проходы между стеллажами), которые
   reactive heatmap точно ловит (накопленный опыт застреваний). guide-русла TrafficFlow — идеализированные
   кратчайшие пути без учёта конфликтов → не отражают где агенты РЕАЛЬНО встают.

2. **dense/random: ant-only лучший** (+0.83% vs reactive Σ8; per-map согласованно положительно — все
   random, room, maze-A; теряет только maze-B). В пределах between-run шума (~2.5%), но согласованность
   убедительна. На open-картах нет явных bottleneck → reactive heatmap размыт/шумный, guide-русла дают
   более чистый congestion-сигнал без двойного счёта.

3. **без DHM хуже везде** — congestion-эвристика нужна на обоих типах карт, просто разного вида.

4. **both ≠ сумма выгод** — на warehouse both хуже reactive, на dense both (+0.44%) хуже ant-only
   (+0.83%). Слагаемые reactive и anticipatory НЕ ортогональны (двойной счёт, подтверждено с Фазы 2).

## Следствие для flagship

Текущий flagship = reactive `dijkstra_lambda=6` на всех картах → **оптимален для warehouse** (главные
eval-очки), чуть subopt на dense (−0.83% vs ant-only, в шуме). Anticipatory-only имеет смысл ТОЛЬКО под
`*_RANDOM_ONLY`-гейтом: ant-only на random/dense, reactive держать на warehouse. Глобально ant-only
включать НЕЛЬЗЯ (warehouse −13…−15%).

## Возможные следующие шаги (не сделаны)

- Интегрировать map-split в flagship под флагом (ant-only random/dense + reactive warehouse) + коммит.
- 3-run median на dense для подтверждения ant-only +0.83% вне шума.
- Докрутить anticipatory-сигнал для warehouse (directed flow `traffic_in_`? учёт реальных конфликтов?) —
  хотя фундаментально guide-русла там проигрывают reactive.

## История итераций anticipatory congestion
- iter1 — Фаза 1 MVP (anticipatory поверх reactive), dense нейтрально.
- iter2 — Фаза 2 изоляция (развязка reactive/anticipatory): ant-only ≈ reactive, стэк = двойной счёт.
- iter3 — anticipatory-only (прошлое off): dense +0.83%, radius вреден.
- **iter4 (этот) — 3-way dense+fulfill: map-split (reactive=warehouse, ant-only=dense).**
- (смежно) static_congestion_hm/iter1 — heatmap→GG→single-HM без DHM: регрессировал (статика).
