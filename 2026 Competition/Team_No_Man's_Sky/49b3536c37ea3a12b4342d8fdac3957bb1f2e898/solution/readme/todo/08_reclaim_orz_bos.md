# Вернуть orz (и попробовать bos) — повторить рекордные конфиги

**Цель.** orz — наша единственная карта, где мы когда-либо взяли **full score 1.000 (Line
Honours)**, и сейчас мы его НЕ держим конфигом флагмана. Надо вернуть orz обратно: воспроизвести
конфиг рекордного сабмита и догнать/перебить локально через `run_remote.sh`. Аналогично — попробовать
выжать bos (наш ★ best, но LH уже у конкурента).

> Источник чисел: [`problem/submission.md`](../problem/submission.md) (журнал сабмитов) +
> [`planners/results_orz.md`](../planners/results_orz.md) (кампания orz 2026-06-24). Конфиги ниже
> сверены напрямую по git на рекордных коммитах (`config.hpp`), не по памяти.

---

## 1. orz — рекорд: сабмит #25, коммит `b25abf3` «add SYNC STEP» (12015 tasks / score **1.000** 🏆)

Это абсолютный максимум orz за всю историю; конкурент до сих пор не побил (его max ≈12015 = наш).
Наш второй результат — #47 `82438a1` = 10501 (f_edge_mask=51). Текущий main orz сильно ниже
(~6.7–7.5k под STEP+LNS).

**Что было в коммите `b25abf3` (полный конфиг по `config.hpp`):**

| ось | значение | примечание |
|---|---|---|
| **planner** | `EPIBTX` (plain, без LNS) | `epibt.depth = 3` |
| **planner mode** | **`SYNC_STEP`** | ← главный рычаг orz: синхронный replan по ФАКТИЧЕСКОМУ состоянию |
| **scheduler** | `TOPK_HUNGARIAN_GREEDY` | `source_weight = 5`, `k = 100`, `threshold = 2000` |
| scheduler mode | (нет `SchedulerMode` поля на #25) | синхронный; BACKGROUND/reassign введены позже (#34/#35) |
| **executor** | `PRIORITY_TPG` | — |
| **guidance** | `ENABLE` | — |
| post-#25 фичи | `stuck_lambda` / `dijkstra_lambda` ещё НЕ существовали | введены ПОСЛЕ #25; на orz мягко вредят (см. ниже) |

**Почему сработало (verified, results_orz.md):** доминирующий рычаг — `SYNC_STEP` (+~20% на orz vs
STEP). Коридорная GAME под delays: real ≠ predicted на 4000 агентов, async-STEP промахивается,
синхронный replan по факту выигрывает. planner EPIBTX > LNS на orz (+9–10%). scheduler.mode
DEFAULT vs BACKGROUND ≈ нейтрален.

**Кампания 2026-06-24 (results_orz.md) уже нашла оптимум выше #25-дефолтов:**
`EPIBTX + SYNC_STEP + scheduler.mode=DEFAULT + dijkstra_lambda=0 + stuck_lambda=0 + source_weight=5`
≈ **5805 локально (+38% над main 4210)**. Т.е. **обе post-#25 фичи (stuck, congestion-Dijkstra-DHM)
на orz надо ВЫКЛЮЧИТЬ** — они тюнились на RANDOM/maze/room и orz не валидировались. source_weight=5
на orz ОПТИМАЛЕН (sweep: sw5 > sw3 > sw1, кривая выпуклая — НЕ путать с текущим main sw=1).

### Что пробовать (orz), всё через run_remote.sh:

1. **[обязательно] `SYNC_STEP`** — главный пункт. Прогнать на orz `mode=SYNC_STEP` vs текущий
   `STEP`. Env: `LORR_PLANNER=EPIBTX LORR_PLANNER_MODE=SYNC_STEP`.
2. **[обязательно] Без DHM / congestion-штрафов планера** — `LORR_EPIBTX_DIJKSTRA_LAMBDA=0`
   (congestion-Dijkstra-DHM off) + `LORR_EPIBTX_STUCK_LAMBDA=0` (stuck-penalty off). По данным
   both-off = +3.9% над control на orz.
3. **[настроить DHM иначе] scheduler-DHM** — отдельный congestion-DHM в TOPK_HUN
   (`LORR_TOPK_HUNGARIAN_DHM_LAMBDA`, default 0 = off). Попробовать λ>0 на orz, или явно держать 0.
   Не путать с планерным `DIJKSTRA_LAMBDA`. Также planner-DHM можно не выключать совсем, а
   пере-тюнить (другой λ/scale/recompute_every) — посмотреть, есть ли λ, дающий плюс именно на orz.
4. **[параметр] `source_weight=5`** на orz (НЕ 1 как сейчас в main): `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT=5`.
5. **[уже найдено] f_edge_mask=51** (#47) дал orz 10501 (наш 2-й) — проверить поверх SYNC_STEP-базы.

**⚠ Конфликт с флагманом.** orz-оптимум (`EPIBTX+SYNC_STEP`) и fulfill/bos-оптимум (`STEP`,
доказано: STEP≫SYNC на fulfill, на LNS sync рушит −50%) конфликтуют по **mode** (и planner-type).
Единого конфига нет → либо map-гейт по типу карты (нарушает «один флагман» — нужно решение юзера),
либо шиппать только флагман-совместимый кусок: на самом LNS-флагмане `dijkstra0+stuck0` через
`*_RANDOM_ONLY` даёт orz **+11.4%** без смены planner/mode (results_orz.md Phase 5, регрессия
maze/room/fulfill нейтральна — осталось добить simple/tunel/iron).

---

## 2. bos — наш ★ best: сабмит #43, коммит `1611f23` (9595 tasks / score ~0.783)

bos LH потеряли (конкурент ≈12247), наш максимум — #43. Прорыв bos пришёл на #40 `bd4cac8`
(bos 9538, NEW LH), #43 добил до 9595.

**Что было в коммите `1611f23` (по `config.hpp`):**

| ось | значение | примечание |
|---|---|---|
| **planner** | `EPIBTX` (plain single-solver, откат с портфельного `PEPIBTX_LNS`) | `depth = 3` |
| **planner mode** | **`STEP`** | (НЕ SYNC — bos/warehouse предпочитают STEP) |
| **scheduler** | `TOPK_HUNGARIAN_GREEDY`, `mode = BACKGROUND` | `source_weight = 5`, `k = 100`, `threshold = 2000` |
| **executor** | `PRIORITY_TPG` (fallback, при STEP policy не зовётся) | — |
| **guidance** | `ENABLE` | — |
| прочее | `stuck_lambda = 3.0`, `dijkstra_lambda` активны | — |

**Почему сработало:** ключ к bos — **split connectivity-verify** (введён на #40 `bd4cac8`):
`verify_agents_connected` (раз) + `verify_new_tasks_connected` (каждый call, база = крупнейшая
физическая компонента). bos = **28 физических компонент**; старый код брал базой агента 0, который
мог сидеть в изоляте → ASSERT/обвал. Plain `EPIBTX` (без LNS) на bos лучше портфеля/LNS.

### Что пробовать (bos):
1. Подтвердить, что split connectivity-verify включён в текущем коде (это чистый багфикс, должен
   быть всегда).
2. **plain `EPIBTX` (без LNS) vs текущий LNS-флагман на bos** — #43 plain дал bos-максимум; LNS его
   просаживает.
3. По аналогии с orz — попробовать на bos `dijkstra_lambda`/`stuck_lambda` варианты и
   scheduler-DHM, замерить, помогает ли что-то поверх #43-базы.

---

## Протокол замера (оба)

- Всё гнать **только через `scripts/run_remote.sh`**, 10000 тиков, реальный pDelay.
- orz/bos — крупные карты: `--parallel 4 --threads 16` (или меньше parallel, если RAM; orz HM
  ~69 GiB → серийно). Конфиг переключать env-флагами (`LORR_PLANNER`, `LORR_PLANNER_MODE`,
  `LORR_SCHEDULER_MODE`, `LORR_EPIBTX_DIJKSTRA_LAMBDA`, `LORR_EPIBTX_STUCK_LAMBDA`,
  `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT`, `LORR_TOPK_HUNGARIAN_DHM_LAMBDA`), бинарь не пересобирать
  под каждый.
- Локальные orz/bos-числа ≠ eval (другая машина), но КОРРЕЛИРУЮТ — оптимизируем относительную дельту
  над текущим main; baseline-строку и вывод писать в [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md)
  + [`planners/results.md`](../planners/results.md).
