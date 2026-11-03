# iter2 — stuck-selective flatten (поднять вес застрявших хвостов) — НЕГАТИВ (planning-18)

Гипотеза (runner-up #2 из ideas-раунда, переоценён в топ после C1-урока «выигрыш на objective-оси»):
полный `obj_uniform_power` уплощает ВСЕХ (вредит maze/room → random-only). Если уплощать ТОЛЬКО
застрявшие хвосты (`consec_wait_per_agent >= thr` → power=1.0), сохранив exp3-градиент у
прогрессирующих — точечный анлок жертв sacrificial-lock'а БЕЗ collateral → возможно (a) побить
uniform-RO на rand (steadier), (b) **бо́льший приз** — помочь rand без вреда maze/room → снять
random-only гейт → широкий dense-выигрыш.

Флаг `LORR_EPIBTX_OBJ_STUCK_FLATTEN_THR` (uint, 0=off → байт-в-байт) + `_RANDOM_ONLY`.
Реализация: epibtx.cpp recompute_order_and_power — застрявший хвост → robot_power=1.0
(сигнал `epibtx_deadlock_state().consec_wait_per_agent`, тот же, что stuck_tiebreak).

## A/B (rand p32×t1 10k SYNC_STEP, 8-арм: uniform∈{0,1}×stuck_thr∈{0,20,50,100}, uRO random_only=1)
finished tasks (флагман-baseline в ТОМ ЖЕ прогоне → within-run):

| scenario | флагман | uniform-RO (win) | stuck20 | stuck50 | stuck100 |
|---|---|---|---|---|---|
| **rand-A (EVAL)** | 18399 | **19645 (+6.8%)** | 18472 (+0.4%) | 17952 (−2.4%) | 18198 (−1.1%) |
| rand-B | 8493 | 8941 (+5.3%) | 8510 (+0.2%) | 8498 (+0.1%) | 8564 (+0.8%) |
| rand-C | 29634 | 31807 (+7.3%) | 29459 (−0.6%) | 29791 (+0.5%) | 29712 (+0.3%) |
| rand-D | 14762 | 15279 (+3.5%) | 14821 (+0.4%) | 14797 (+0.2%) | 14841 (+0.5%) |
| **TOTAL** | 71288 | **75672 (+6.15%)** | 71262 (−0.04%) | 71038 (−0.35%) | 71315 (+0.04%) |

## Вердикт: НЕГАТИВ (within-noise, НЕ захватывает rand-выигрыш)
uniform-RO чисто воспроизвёл +6.15% total / +6.8% rand-A (within-run vs флагман). **Все stuck-thr
арм нейтральны** (±0.4% total = floor). НИ ОДИН близко к uRO +6%.

## Корень (механистический урок — ВАЖНО)
**stuck-flatten таргетит НЕ ТУ сторону lock'а.** Sacrificial-ход = near-goal агент (БЛОКЕР) ждёт,
чтобы хвосты прошли. Lock держится тем, что БЛОКЕР прогрессирует (consec_wait=0) и под exp3 имеет
ВЫСОКИЙ вес → его WAIT score-дорогой → consider() отвергает. stuck-flatten поднимает вес ХВОСТОВ
(жертв), но БЛОКЕР остаётся high-weight → его wait всё ещё дорогой → sacrificial всё ещё отвергнут.
**Анлок требует СНИЗИТЬ вес БЛОКЕРА** (что и делает полный uniform, опуская ВСЕХ до 1.0, включая
near-goal). Поднятие веса жертвы (= obj_power_floor по сути) этого не делает → потому и floor не был
нетто-выигрышем, и stuck-flatten нейтрален.

## Урок (вычёркиваем)
**OBJECTIVE-ось для rand исчерпана: full-uniform-RO = ЕДИНСТВЕННЫЙ рычаг.** Частичный/selective
flatten со стороны жертвы (floor, stuck-flatten) не анлочит. Снижение веса блокера ≈ uniform по
эффекту (тоже sacrificial → тоже вредит maze/room → random-only, без преимущества над uniform-RO).
Вместе с C1 (search-ось мертва) **rand-пространство тщательно картировано**: full-uniform-RO captured,
всё остальное на rand негатив. Пивот — НЕ очередной rand-вариант, а другая часть задачи
(tunnel/maze/room headroom или greedy-base half). Флаг default-off на planning-18 (не мёржится).
