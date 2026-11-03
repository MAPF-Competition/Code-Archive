# DHM ← AgentField/BadField (TrafficFlow) — iter1 design

**Ветка:** `planning-50/dhm-agentfield-badfield-source`  **Дата:** 2026-07-16
**Цель (юзер):** DHM должен строить congestion-ДИСТАНЦИИ по полям `presence_`
(AgentField) / `bad_` (BadField) из TrafficFlow — «вместо пути через TrafficFlow
строим расстояния». Настроить масштаб, чтобы DHM реально менял маршрут (не тонул
в GG-весах). Карты: bos, fulfill-A, fulfill-B, orz.

## Что нашли (разведка по коду)

- DHM (`DynamicHeuristicMatrix::build_row`) сейчас питается ТОЛЬКО из
  `movement_heatmap` (WAIT-stuck executor'а). presence/bad из TrafficFlow как
  **источник дистанций DHM — НИКОГДА не пробовали** (белое пятно). Они заводились
  лишь как аддитивный score-penalty (`tflow_congestion_penalty_lambda`).
- GG-веса (agent-разведка): along-FW = 1-2 (wh) / 20 (bos-CITY) / 1 (orz-GAME);
  against = 5-100 (wh) / 200 (city) / 8 (orz). DHM-penalty `round(λ·norm·scale)`
  уже ДОМИНИРует над along-backbone (0..24 wh при λ6; 0..80 bos при λ20), тонет
  только против одиночной contraflow-стены (100/200). Значит для реального обхода
  нужен накопленный штраф ПО КОРИДОРУ (backward-Дейкстра суммирует) + бо́льший λ.
- Дефолты DHM: bos(CITY) λ20 ON, fulfill(WH) λ6 ON, orz(GAME) OFF, всё на
  movement_heatmap. presence populated дефолтом на bos(λ1)/fulfill-A(λ4) через
  override, OFF на fulfill-B/orz. bad — нигде (нужен `tflow_bad=1`).
- **История-негатив (не повторять «в лоб»):** DHM(movement) на orz −61%;
  presence-score на orz −14.6%; presence-score fulfill-A λ4 на EVAL −30.6%
  (todo/56, калибровка file-GG≠v2-GG). presence>bad>traffic как score-сигнал
  (fulfill-A: presence +3.75%, bad +1.86%, traffic вредит).

## Реализация (default-off, env-gated, reversible)

Расширил СУЩЕСТВУЮЩИЙ anticipatory-слой DHM новым полем-источником — минимум кода,
переиспользует протестированный pipeline (feed в recompute + consume-гейт
`anticipatory_dhm_on` в epibtx_score, оба source-агностичны).

- **`EpibtxConfig::dijkstra_anticipatory_source`** (uint, default 0):
  0=TRAFFIC (best-response, прежнее), 1=PRESENCE, 2=BAD, 3=PRESENCE+BAD.
  Env `LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_SOURCE`.
- `build_anticipatory_penalty` (async_step_planner): source 0 → `get_traffic_flow().traffic_at`;
  source 1/2/3 → `get_epibtx_tflow().active()` snapshot `presence_at`/`bad_at`
  (раздельная MAXNORM, сумма) → λ·scale → geodesic-разлёт. Пустой снимок → 0 (graceful).
- inline best-response compute НЕ гоняется при source≥1 (поле из фонового
  presence-сервиса, не из inline traffic_).
- snapshot (epibtx_tflow_service) публикует presence/bad, когда field-DHM их
  запрашивает (даже при score-penalty λ=0).
- Потребление: `base=dyn` REPLACE (уже есть). Consume-гейт source-агностичен.

Default source=0 + anticipatory_lambda=0 (kDefaults) → флагман байт-в-байт.

## План прогона (iter1) — serial, threading по размеру карты

Baseline-ячейка = anticipatory_lambda=0 (флагман). Field-ячейки = source=1
(presence) × λ-свип. presence-score-penalty ГЛУШИМ (`CONGESTION_PENALTY_LAMBDA=0`)
на bos/fulfill-A — изолируем «presence в DHM» от «presence в score» (на fulfill-A
это ещё и todo/56-фикс). Общие env всех field-ячеек: `TFLOW_FOLLOW=1 TFLOW_PRESENCE=1`.

- **fulfill-A/B** (`--parallel 2 --threads 16`): source=1, λ∈{0,8,16,24},
  scale=4, CONGESTION_PENALTY_LAMBDA=0.
- **bos** (`--parallel 1 --threads 30`): source=1, λ∈{0,16,32}, CONGESTION_PENALTY_LAMBDA=0.
- **orz** (`--parallel 1 --threads 30`): 1 подтверждающая ячейка source=1 λ16
  (история резко негативна → низкий приоритет, гоним последней/пропускаем).

Порог: дельта вне шума (fulfill 1-run ~1-3%). Гипотеза: presence→DHM даёт обход
плотных зон, где score-penalty штрафует лишь клетку приземления.

## Открытые под-вопросы (iter2+)
- λ·scale достаточно ли велик против contraflow-стен (bos 200 / wh 100)? если
  плато не бьёт — поднять λ ещё (scale 8, cap для Dial-ring).
- source=2 (bad) и source=3 (both); radius-разлёт; replace-reactive (master λ=0).
- fulfill-A presence на v2-GG (todo/56): field-DHM может быть переносимее score-penalty.
