# EPIBTX_LNS / PEPIBTX_LNS2 — кампания «идеи из статей MAPF-LNS» (старт 2026-07-08)

Цель: улучшить destroy/repair самого LNS (не objective-веса — та ось насыщена)
идеями из статей (AD-DRESS 2408.02960, bandit-LNS 2312.16767, MAPF-LNS Li 2021).
Инструмент: снапшот-стенд (`epibtx_replay.md`). **Победитель ОБЯЗАН быть подтверждён
lifelong `numTaskFinished`** (стенд-score геймабелен).

## Развилка (решена юзером 2026-07-08): СТЕНД-СКРИНАБЕЛЬНЫЕ ИДЕИ ПЕРВЫМИ

**Находка (10/10 по коду):** идея A (delay-based destroy-seed, AD-DRESS) **невидима
на снапшот-стенде**:
- `delay_accum` (навигационный delay Σ(dt−progress) ≈ len−shortest) живёт в
  `AgentWeightModel`, заполняется в `observe()` — а она зовётся только при
  `ap_*_lambda>0 || awm_gamma≠0` (оба default-off) и **копит по РЕАЛЬНЫМ тикам**.
- Снапшоты дампят `node/target/targets/priority/delay_prefix_ticks`, но **НЕ
  `delay_accum`**; replay-тул `AgentWeightModel` **не реконструирует**; тики раз в
  100 → `same_task` рвётся → delay ресетится. ⇒ на стенде `delay_accum ≈ 0`.
- `recompute_order_and_power`→`observe()` есть в `clear()` ⇒ на **lifelong** для
  PEPIBTX_LNS2 сигнал доступен (если включить `ap_*`). Т.е. A — чисто lifelong-ставка.

**План:** быстро скринить на стенде то, что он ВИДИТ (random-walk neighborhood =
ядро A/D, Thompson-бандит B, adaptive size C, tabu E) → --metrics ранжирование →
lifelong победителей. Идею A — параллельно как lifelong-ставку.

## Инструмент: фиксы/добавления (2026-07-08)

1. **replay-тул: `--planner PEPIBTX_LNS2` не работал** — `run_planner` знал только
   `PEPIBTX`/`PEPIBTX_LNS`, `PEPIBTX_LNS2` → `throw "unknown planner"` → 0 строк.
   Доку/argparse-choices это противоречит (код=истина). **Фикс:** алиас
   `PEPIBTX_LNS2` → build+MT-LNS (`tools/epibtx_replay.cpp`). **Для MT на стенде:
   `--planner PEPIBTX_LNS --threads N` ИЛИ (теперь) `PEPIBTX_LNS2`.**
2. **MT op-статистика на стенд** (`LORR_EPIBTX_REPLAY_MT_STATS=1`): агрегат
   `get_mt_diag` по тикам → stderr (`MT_STATS` + `MT_OP` строки: attempts/wrote%/
   delta/time_ms/delta_per_ms на оператор + noop_share). DEBUG-сборки не требует.
   Прокинуто через `epibtx_snapshot_bench.py` (surface stderr).

## BASELINE (2026-07-08, dense, снимки HM-only, avg по 100 тиков/сценарий)

Команды (снимки генерятся 1 раз, дальше reuse на сервере):
```
# single-thread ladder + throughput-метрики:
run_remote_snapshot_bench.sh --scenario simple tunnel dense --lns-budgets 10 50 200 --parallel 16 --metrics
# MT (8 потоков) @50ms:
run_remote_snapshot_bench.sh --scenario dense --planner PEPIBTX_LNS2 --budget-ms 50 --threads 8 --parallel 8 --metrics
```

### Score: EPIBTX(multipass) vs EPIBTX_LNS@{10,50,200} vs MT@50(8thr)

| scen | agents | EPIBTX | LNS@10 | LNS@50 | LNS@200 | **MT@50** | MT vs base |
|---|--:|--:|--:|--:|--:|--:|--:|
| maze-A | 50 | 10943 | 556 | 5575 | 11072 | **11135** | +1.7% |
| maze-B | 50 | 9174 | 78 | 5562 | 9422 | **9439** | +2.9% |
| room-A | 200 | 8888 | 1696 | 4276 | 9956 | **10266** | **+15.5%** |
| room-B | 200 | 7515 | 2757 | 4393 | 7845 | **7944** | +5.7% |
| rand-A | 1500 | 34768 | 6489 | 15163 | 36947 | **37156** | +6.9% |
| rand-B | 1500 | 20029 | 5080 | 9176 | 21274 | **21427** | +7.0% |
| rand-C | 1500 | 21665 | 1615 | 8404 | 22978 | **23114** | +6.7% |
| rand-D | 1500 | 21076 | 3562 | 7743 | 22320 | **22468** | +6.6% |

### Выводы Step-1

1. **LNS@10/@50 (single) НИЖЕ multipass-baseline** везде — cold-start: EPIBTX_LNS
   стартует с 1 прохода (не multipass), и малого бюджета не хватает отыграть.
   **Это артефакт стенда** (op_inherit=0 форсирован; на lifelong флагман warm-start).
2. **LNS@200 (single) обгоняет baseline** — реальный LNS-headroom: rand +6%, room
   +4-12%, maze +1-3%.
3. **MT@50 (8 потоков) ≥ single-LNS@200 ВЕЗДЕ** — параллелизм закрывает cold-start
   на lifelong-релевантном бюджете (~50ms per boundary). ⇒ MT — правильный флагман,
   и «MT хуже single» на dense НЕ подтверждается (MT доминирует по wall-clock).
4. **Насыщение:** maze полностью насыщен (LNS +2%, короткие цепочки). Headroom =
   **room-A +15.5% / rand +7%**. Открытые/плотные карты (rand) + room — рычаг.
5. **Throughput-метрики** (LNS@200 & MT@50 vs EPIBTX): выигрыш идёт от **goal_arrival
   (+16% rand), proximity_weighted_progress (+20% rand), forward_commit** — т.е. от
   КАЧЕСТВА forward-прогресса. `unproductive_wait_share` LNS **НЕ снижает** (не
   разблокирует waiter'ов). `spin_share`≈0 везде.

### Гипотеза о слабом месте (для выбора идеи #1)

Текущие neighborhood'ы совместных операторов (hotspot/cluster) — **Chebyshev-box**
(изотропный). На ОТКРЫТОЙ rand (где headroom) box хватает много НЕ-взаимодействующих
агентов (в открытом поле расходятся сами) → set-repair впустую. **Path-walk /
path-intersection neighborhood** (Li 2021 agent-based, ядро A/D) берёт агентов,
реально блокирующих друг друга вдоль пути seed'а → repair точнее → выше commit-rate
→ эффективнее бюджет. Целит И headroom (rand), И эффективность (prior: budget-reclaim
работал, deeper-search регрессировал). **Кандидат идеи #1.**

### Op-распределение MT@50 (LORR_EPIBTX_REPLAY_MT_STATS, dense)

| scen | noop_share | replace | gap | stuck | hot | cluster |
|---|--:|--|--|--|--|--|
| maze-A | 0.995 | wr 0.13% dpm 0.57 | wr 0.14% dpm 0.38 | **wr 0 (dead)** | wr~0 dpm 1.6 | wr 0.002% **delta 13782** dpm 0.66 |
| room-A | 0.998 | dpm 5.1 | dpm 5.3 | **dead** | dpm 1.2 | wr 0.09% **delta 55850** dpm 3.5 |
| rand-A | 0.939 | share .27 dpm 11.9 | **share .46 dpm 21.4 delta 110k** | dpm 1.6 | dpm 1.8 | share .16 delta 88k dpm 9.0 |
| rand-C | 0.936 | dpm 8.8 | **share .44 dpm 11.5** | dead | dpm 1.5 | delta 50k dpm 5.4 |

`wr`=wrote_rate, `dpm`=delta_per_ms. Выводы:
1. **noop_share 0.93–0.995** — почти все коммиты пустые (re-place в тот же op). Доминанта.
2. **`gap` = MVP на rand** (within-tick op-gap = стенд-видимый delay-seed). `cluster` — 2-й
   (редкие, но большие set-дельты). `replace` — рабочий 3-й.
3. **`stuck` МЁРТВ** (wrote≈0) — а это ровно path-blocker neighborhood ⇒ путь-конфликтные
   окрестности (ядро path-walk) НЕ работают тут; box (cluster) лучше. **Path-walk как идея
   #1 — плохая ставка (данные против).**
4. **`hot` почти мёртв на стенде — АРТЕФАКТ** (`g_epibtx_congestion` пуст при dijkstra_lambda=0);
   на lifelong congestion есть → hot может быть жив. Прунить hot по стенду НЕЛЬЗЯ.
5. `gap` (single, dpm 11-21) **эффективнее** `cluster` (set, dpm 5-9) per-ms на rand → крупные
   neighborhood'ы дороже своей дельты.

### ⚠ МЕТА-ВЫВОД: стенд видит КАЧЕСТВО оптимума, не ЭФФЕКТИВНОСТЬ

На длинных стенд-solve (50-200ms = миллионы итераций) ALNS **полностью сходится** → стенд
меряет качество ДОСТИЖИМОГО локального оптимума (форма neighborhood / repair / objective).
**Selection-эффективность (бандит/Thompson/tabu/warmup) на 50ms СХОДИТСЯ к одному → стенд-
невидима.** А historical prior (CONCLUSIONS): quality-рычаги (глубже/лучше оптимум) РЕГРЕССИРУЮТ
lifelong throughput; efficiency-рычаги (budget-reclaim) переносятся. **⇒ стенд-скринабельные
идеи (quality) имеют плохой transfer-prior; хорошо-переносимые (efficiency) стенд-невидимы на
50ms.** ЧАСТИЧНЫЙ обход: тестировать efficiency-идеи на НИЗКОМ MT-бюджете (5-10ms), где ALNS
делает мало итераций → транзиент (какой оператор выбран рано, как быстро растёт) виден.

### Выбор идеи #1 (по данным)

Path-walk отвергнут (stuck-dead). Selection-идеи стенд-невидимы на 50ms. Остаётся стенд-видимое
QUALITY-направление с шансом на transfer: **размер/структура productive-окрестности.**
Первый ход — **zero-code свип `LORR_PEPIBTX_ALNS_SET_CAP`** (default 6) на dense, ранжирование по
throughput-метрикам (goal_arrival/proximity), НЕ по score. Локализует, рычаг ли размер, до кода.

### iter-0 свип set_cap (dense MT@50) — размер НЕ рычаг

set_cap=12 vs 6: maze flat, room/rand **−0.4…−0.6% score, goal_arrival −1%, proximity −1.2%**
(крупнее чуть хуже). noop_share не сдвинулся. ⇒ dense при MT@50 насыщен, размер neighborhood
не лечит. Свип вниз не гоняю (12 хуже + noop не меняется → 6 на плато). **Пивот на fulfill.**

### fulfill — untested frontier (budget-starved, где качество LNS бьётся)

Снимки fulfill-A/B (10000/5000 агентов, WAREHOUSE, guidance=on) уже на сервере (reuse).
Захваченный per-boundary budget_ms=37 (реальный STEP-бюджет), но тестим на {50,100,200}
(«нормальные числа» по указанию юзера). **Threading fulfill: `--parallel 4 --threads 16`**
(крупная карта; threads только для MT-планера, single-thread лестница игнорит). Прогоны:
1. single-thread: `--scenario fulfill --lns-budgets 50 100 200 --parallel 4 --metrics`
2. MT: `--scenario fulfill --planner PEPIBTX_LNS --threads 16 --parallel 4 --budget-ms {50,100,200} --metrics --env LORR_EPIBTX_REPLAY_MT_STATS=1`

### fulfill single-thread (2026-07-08): score раздут ×15, goal_arrival +2% — ЛОВУШКА

| scen | cfg | score | **goal_arrival** | fwd_commit | unprod_wait |
|---|---|--:|--:|--:|--:|
| fulfill-A | EPIBTX | −59864 | 105.5 | 0.59 | 0.32 |
| fulfill-A | LNS@50 | −746486 | 91.3 (cold-start!) | 0.49 | 0.37 |
| fulfill-A | LNS@100 | 588389 | 106.4 | 0.58 | 0.33 |
| fulfill-A | **LNS@200** | **891881** | **108.2 (+2.6%)** | 0.59 | 0.33 |
| fulfill-B | EPIBTX | 485004 | 84.5 | 0.74 | 0.22 |
| fulfill-B | **LNS@200** | **747257 (+54%)** | **86.2 (+2%)** | 0.74 | 0.22 |

**score раздувается ×15-1590%, а goal_arrival (честный throughput-прокси) двигается +2-2.6%.**
Ровно та ловушка, что потопила старую кампанию (fulfill snap +9.7% → lifelong −5.5%). LNS@50
cold-start-сломан. forward_commit/unprod_wait **flat** — LNS на fulfill не меняет качество forward,
только «дорисовывает» горизонт (score), почти не добавляя финишей.

### 🎯 Step-1 ГЛАВНЫЙ ВЫВОД: LNS у ПОТОЛКА throughput-метрик на стенде

Честный headroom (goal_arrival лучший-LNS vs multipass-EPIBTX): **rand(dense) +16%** (макс),
room малый, maze ~0, fulfill +2-2.6%. MT@50 на rand уже выбирает почти весь headroom
(66.7≈LNS@200 66.5). set_cap-свип: крупнее neighborhood НЕ помогает. ⇒ **ALNS destroy/repair
близок к потолку throughput-метрик; QUALITY-рычаги стенд-видимы, но headroom мал + плохой
transfer-prior (score-геймабельность на fulfill доказана заново).** Реалистичные рычаги на
lifelong-win: (1) **эффективность** (та же near-ceiling работа за меньший бюджет — важно на
малых per-boundary бюджетах lifelong; стенд-тестить на НИЗКОМ MT-бюджете 5-10ms); (2)
**delay-seed lifelong-ставка (A)** — re-targeting, не quality. НЕ гнаться за score/neighborhood.

### MT vs single на fulfill (ответ на вопрос задачи «где MT хуже»)

| scen | EPIBTX | LNS@200 (1thr) | MT@100 (16thr) | MT iter/lns_ms |
|---|--:|--:|--:|--:|
| fulfill-A (10000) goal_arrival | 105.5 | **108.2** | **105.4 (≈base, ХУЖЕ single!)** | 77k iter / 92ms lns TOTAL |
| fulfill-B (5000) goal_arrival | 84.5 | 86.2 | 86.2 (≈single) | 4.1M iter / 5132ms lns |

**На fulfill-A (10000 агентов) MT ХУЖЕ single-thread**: MT-конструкция 10000-агентного seed
съедает ~99% бюджета (LNS-фаза 0.93ms/тик) → goal_arrival застревает на baseline. На fulfill-B
(5000) конструкция дешевле → LNS-фазе достаётся бюджет → MT@100≈single@200. **Слабость MT =
стоимость конструкции на огромных картах голодит LNS-фазу.** Это ЭФФЕКТИВНОСТЬ-рычаг с хорошим
transfer-prior (старый «budget-reclaim» работал) — reclaim construction-бюджета на fulfill/iron.

### Идея #1 (по данным + выбор юзера «stand-first + A параллельно»)

Quality near-ceiling → низкий EV squeeze'а neighborhood. Веду ДВА трека:
- **lifelong-ставка (A): delay-seed destroy** (flag default-off) — genuinely different lever
  (re-targeting), стенд не видит → сразу lifelong A/B. Оригинальный приоритет юзера.
- **стенд-трек (cheap): low-budget MT (5-10ms) selection/efficiency-свипы** (alns_orders, warmup,
  бандит) — где транзиент виден; + construction-reclaim на fulfill-A.
