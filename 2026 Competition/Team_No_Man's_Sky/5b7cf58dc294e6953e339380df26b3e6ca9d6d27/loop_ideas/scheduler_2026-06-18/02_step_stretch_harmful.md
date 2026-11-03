# [02] step_stretch — executor ждёт scheduler-worker (ВАЛИДИРОВАН ВРЕДНЫМ, default-off)

## Идея (запрос юзера)
В STEP-режиме executor на boundary блокируется в `wait_until` на ~`period·action_time`, отдавая
wall-время async STEP-планеру. Распространить это на background-**шедулер**: (1) бюджет worker'а =
`period·action_time` вместо фикс. 1000мс, (2) executor ждёт scheduler-worker до общего дедлайна.

## Реализация (флаг `LORR_SCHEDULER_STEP_STRETCH`, default-off)
- `Request.refresh_signal`/`AsyncScheduler::wait_ready` + `step_stretch_budget_ms` helper.
- executor после планерного `wait_until` ждёт scheduler-worker (gate BACKGROUND + флаг).
- При OFF — байт-идентично текущему.

## Результат A/B (dense Σ8, finished off → on)
| scheduler | off | on | Δ |
|---|--:|--:|--:|
| GREEDY | 51627 | 51850 | +0.4% |
| MULTI_GREEDY | 52261 | 52166 | −0.2% |
| CONGESTION_GREEDY | 51563 | 51288 | −0.5% |
| HUNGARIAN_GREEDY | 51636 | 51575 | −0.1% |
| TOPK_HUNGARIAN_GREEDY | 52172 | 51490 | −1.3% |
| SSP_GREEDY | 48748 | 48359 | −0.8% |
| LNS | 47825 | 46998 | −1.7% |
| **LNS2** | 44808 | **37410** | **−16.5%** |
| **TOTAL** | 400640 | 391136 | **−2.37%** |

## Вывод
Быстрые шедулеры — в шуме (бюджет не тратят, stretch ≈ no-op). Бюджет-bound LNS2 рушится −16.5%:
executor блокируется на budget-bound worker'е каждый boundary → потерянные sim-тики
(`process_time ≫ action_time` → `move_all_wait`), хуже всего на rand-C (низкий action_cost →
больше boundary). **Архитектурно неверно**: BACKGROUND существует чтобы увести scheduler С
критического пути; step_stretch ставит его обратно. → остаётся **default-off**.

Корень подтверждён по rand-C LNS2: off fin=17387/wall=222s/solve_avg=75ms →
on fin=10387(−40%)/wall=379s(+70%)/solve_avg=137ms; calls те же (1118≈1123) — дело в блокировке.
