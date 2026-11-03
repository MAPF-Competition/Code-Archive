# TrafficFlow — единый алгоритм (3 поля: прошлое / настоящее / будущее)

**Дата:** 2026-07-14. Синтез видения юзера + агентского код-ревью. Всё сверено с кодом.

## Концепция

TrafficFlow строит для каждого агента **guide-путь** до цели через **A\*** (параллельно, N потоков =
`config.threads`). Ключ — **какой edge-cost** берёт A\*. Cost складывается из **3 полей-карт** (по клеткам),
покрывающих время: **прошлое** (где ходили плохо), **настоящее** (где стоят сейчас), **будущее** (куда
планируют идти). Затем **Frank-Wolfe** итерирует (A\* → обновить пути → A\*) до равновесного распределения
агентов по путям. Агент **следует** guide-пути (или штрафуется за загруженные клетки).

## Три поля (каждое — float-карта по клеткам, параметры decay/radius/falloff/deposit/weight)

| Поле | Время | Что значит | Источник deposit | В коде |
|---|---|---|---|---|
| **AgentField** | настоящее | плотность агентов (след, где стоят/едут) | позиции агентов каждый boundary | ✅ `presence_` (update_presence: decay×d + diamond-kernel radius/falloff + deposit) |
| **TrafficField** | будущее | загрузка guide-путей (сколько путей через клетку) | агрегат `paths_` после A\* | ⚠ `traffic_` + `add_path_to_traffic` (traffic_flow.cpp:440) РЕАЛИЗОВАН, но в presence-режиме `traffic_.clear()` (1008) → пуст (баг: карта путей вычислена и стёрта) |
| **BadField** | прошлое | где агенты ходили плохо (WAIT/stuck/крутился/не улучшал dist) | «плохие» клетки по тикам | ❌ НОВОЕ. Источник: stuck-collect канал (есть, async_step_planner:213) + `move_phase==WAIT` (robot.hpp:38) + `consecutive_stuck` (executor_series:35); non-improving (HM-dist до/после) — добавить детектор |

**Параметры каждого поля (по образцу `presence_*` в config):**
- **decay** (0.95): затухание/тик — «свежесть следа» (AgentField), «как давно тут было плохо» (BadField).
- **radius** (0=клетка, 1=+4 соседа, diamond-kernel): размытие — «если тут плохо, рядом тоже».
- **falloff** (вес кольца по радиусу), **deposit** (сила вклада), **weight** (вклад в A\* edge-cost).

## Обновление полей (каждый boundary, в TrafficFlow bg-потоке)

1. **AgentField**: `presence_ *= decay_agent`; для каждого агента deposit в diamond(radius_agent). [есть]
2. **BadField**: `bad_ *= decay_bad`; для каждой «плохой» клетки (агент WAIT/stuck/non-improving в прошлом
   тике) deposit в diamond(radius_bad). [новое поле + deposit из stuck-collect]
3. **TrafficField**: после A\*-барьера — `traffic_.assign(0)`; для каждого непустого `paths_[a]` вызвать
   `add_path_to_traffic(paths_[a])` (traffic_[pos]++). [оживить: убрать безусловный clear]

## A\* guide-построение (compute_one_path — расширить edge_cost)

Сейчас (presence-режим, traffic_flow.cpp:316-328): `edge_cost = 1 + round(presence_weight·presence[next])`
— ОДНО поле. **Заменить на сумму трёх:**
```
edge_cost = 1                                   // базовый ход (согласован с HM-эвристикой)
          + round(w_agent   · AgentField[next])  // огибать текущие скопления
          + round(w_bad     · BadField[next])    // огибать исторически-плохие зоны
          + round(w_traffic · TrafficField[next])// распределяться по путям (не в один коридор)
```
Только для FORWARD (rotate/wait клетку не меняют). Веса w_* = поле weight (0 → поле выключено).

## Frank-Wolfe (равновесное распределение путей)

`iter_multiplier` уже задаёт число итераций best-response (traffic_flow.cpp), но presence-режим их
**обходит** (1 проход). Унифицировать: **iterated A\* с 3 полями**:
1. Итерация 0: A\* всех агентов (TrafficField пуст).
2. `TrafficField = агрегат paths_` (add_path_to_traffic).
3. Итерация k: A\* заново с обновлённым TrafficField → усреднение **Frank-Wolfe**:
   `TrafficField = (1-α)·TrafficField_old + α·new_aggregate`, α=2/(k+2) (классический FW-шаг).
4. Повтор до `iter_multiplier` итераций или deadline. Сходимость → агенты НЕ штурмуют один коридор.
AgentField/BadField при этом фиксированы (реактивны, обновляются раз/boundary); итерируется только Traffic.

## Потребление (агент следует guide-пути) — ДВА канала, разный результат по данным

- **congestion-штраф** (epibtx_score.cpp:512-525): `dist += fleet_norm · Σ w_i·field_i[end_cell]` при
  выборе op. Штрафует загруженные клетки. **Работал: presence-only +3.4% fulfill-A / +5.4% tunnel.**
  Расширить на 3 поля (сейчас тернарник берёт одно — баг). Вне stale-guard.
- **follow** (alignment reward по guide-пути): агент предпочитает op вдоль `paths_[r]`. **Вреден на
  fulfill+GG** (закрыт негативом: stale-guard + конфликт с GG). Оставить default-off.
Дизайн-выбор: **основной канал = congestion-штраф по 3 полям** (он работает); follow — опционально.

## Fleet-нормализация (обязательно)

AgentField/BadField растут с ЛОКАЛЬНОЙ плотностью, TrafficField — с РАЗМЕРОМ ФЛОТА. Единицы несопоставимы
→ `fleet_norm = min(1, 5000/max(1,N_agents))` к сумме (как соседний mode4:498). Иначе λ не переносится
между картами разной плотности. ⚠ сдвигает старые presence-baselines — пере-baseline.

## Config-параметры (новые, все default-off/0)

Per-field (agent/bad/traffic): `tflow_<field>_decay`, `_radius`, `_falloff`, `_deposit`, `_weight`
(A\*-cost), `_congest_lambda` (штраф в epibtx_score). AgentField переиспользует существующие
`tflow_presence_*`. Плюс: `tflow_fw_alpha_mode` (FW-шаг), `tflow_congestion_exclude_random` (гейт).
Дефолты: w_bad=0, w_traffic=0, congest λ по полям=0 → **флагман байт-в-байт**.

## Баги к фиксу (verified агентом, попутно)

1. **traffic_ стёрт в presence-режиме** (1008) — оживить (см. TrafficField update).
2. **Тернарник берёт одно поле** (epibtx_score.cpp:519) — заменить на сумму 3 полей.
3. **Нет fleet-норм** в presence-канале (mode4 имеет) — добавить.
4. **off_path_penalty docstring врёт** (traffic_flow.hpp:111, Manhattan→HM) — переписать.
5. (follow-up) decay один проход независимо от зазора тиков; global compute() без tick.

## Гейты / default-off

- Все weight/λ = 0 по умолчанию → поля не влияют, флагман байт-в-байт.
- **map-gate**: congestion помогает на структурных (tunnel/warehouse/maze), вредит на rand → гейт
  `exclude_random` (get_map_type()!=RANDOM). Уже шипнуто: maze-A/B λ=1, fulfill-A λ=4 (presence-only).

## План реализации (порядок)

1. **config**: 3 поля × {decay,radius,falloff,deposit,weight,congest_lambda} + FW-alpha + exclude_random.
   env-parse + kDefaults (все 0/off). AgentField реюзает `tflow_presence_*`.
2. **BadField хранилище + update**: новый `bad_` vector + `update_bad` (decay/kernel/deposit, копия
   update_presence). Deposit-источник: собрать «плохие» клетки (WAIT/stuck) — переиспользовать
   stuck-collect канал (async_step_planner:213) или новый лёгкий сбор из executor.
3. **TrafficField оживить**: убрать безусловный `traffic_.clear()`; после A\*-барьера агрегировать
   `paths_`→`traffic_` (add_path_to_traffic). Вынести add/remove в приватные методы.
4. **A\* 3 поля**: compute_one_path edge_cost = 1 + Σ w_i·field_i[next].
5. **Frank-Wolfe**: iterated A\* + усреднение TrafficField (α-шаг), унифицировать presence/best-response.
6. **Потребление**: epibtx_score.cpp — гейт (Σλ>0), сумма 3 congest-слагаемых + fleet_norm + exclude_random.
7. **snapshot**: копировать все 3 поля в TflowSnapshot когда активны (traffic уже безусловно).
8. **docstring-фикс** (баг #4).
9. **A/B**: compile-smoke → tunnel/dense (p16t1) + fulfill-A/B (p2t16), sweep w_traffic/w_bad при
   фикс w_agent, exclude_random=1, vs флагман. Baseline-сверка (пере-baseline из-за fleet-norm) + results.md.

## Открытые вопросы (обсудить перед кодом)

- **BadField сигнал**: WAIT+stuck дёшево (есть), но non-improving («крутился, обходил, не улучшал dist»)
  требует HM-dist до/после хода — добавлять детектор в executor или взять stuck+WAIT как прокси?
- **Потребление**: только congestion-штраф (работает) или + follow guide (вреден на fulfill, но
  видение юзера — «агент идёт ПО пути»)? Предлагаю congestion-штраф основной, follow опц. default-off.
- **Frank-Wolfe стоимость**: iterated A\* × N путей × iter — на fulfill (5000 агентов) дорого; бюджет
  `tflow_deadline_ms` капит. Сколько итераций реально влезает под real-delay boundary?
