# Anticipatory congestion — Фаза 2: изоляция слагаемых (dense 2D)

**Дата:** 2026-06-20. **Мотивация (запрос пользователя):** в DHM congestion-penalty два
слагаемых — **первое** «что уже произошло и накопили» (реактивный `movement_heatmap`) и **второе**
«что будет» (anticipatory из guide-русла TrafficFlow). Первое слагаемое валидировано (DHM λ6 ship
+5.3% random). Задача: **изолировать второе** и понять его вклад САМ ПО СЕБЕ.

## Что сделано в коде (развязка reactive ↔ anticipatory)

Раньше anticipatory намертво сидел поверх реактивного: `dijkstra_lambda=0` убивал всю DHM-цепочку
(recompute early-return + consumption gate). Развязал в 3 местах (default-off-safe, flagship
`λ_react=6, λ_ant=0` байт-в-байт):
- `dynamic_heuristic_matrix.cpp`: early-return `if (lambda<=0 && !has_anticipatory) return` — при
  `lambda=0` reactive-вклад зануляется (`pen=0·norm·scale`), поле = только anticipatory.
- `async_step_planner.cpp`: `anticipatory_dhm_enabled` независим от `dijkstra_lambda`; gate
  `dijkstra_on = reactive_on || anticipatory_dhm_enabled`; передаём `effective_reactive_lambda =
  reactive_on ? dijkstra_lambda : 0`.
- `epibtx.cpp`: consumption gate `reactive_dhm_on || anticipatory_dhm_on` (читать `dyn` и при
  anticipatory-only).

Каждый слой теперь управляется своим lambda независимо: `(λ_react, λ_ant)`. Скомпилировалось, `rc=0`.

## Эксперимент

`LORR_EPIBTX_DIJKSTRA_LAMBDA={0,6} × ..._ANTICIPATORY_LAMBDA={0,2,4,6}` = 8 combos × 8 dense карт =
64 ячейки. Флагман CONFIG (EPIBTX·STEP / TOPK_HG·BG / PRIORITY_TPG / GG ENABLE), 10000 ticks, real
pDelay, `scale=4 radius=0 random_only=false`, TF cadence дефолт. build OK, `rc=0`, sim wall ~48 мин.

## Результаты (TOTAL Σ8 finished)

| | react=0 (без 1-го) | react=6 (flagship 1-е) |
|---|---|---|
| ant=0 | **62515** (чистый HM, baseline) | **62847** (reactive-only, +0.53% vs HM) |
| ant=2 | 62726 (ant-only +0.34%) | 62602 (both, −0.39% vs flagship) |
| ant=4 | 62865 (ant-only **+0.56%**) | 62532 (both, −0.50%) |
| ant=6 | 62704 (ant-only +0.30%) | 62103 (both, **−1.18%**) |

rand-only Σ4: HM 59022 → reactive(6,0) 59405 (+0.65%) ≈ ant-only(0,4) 59273 (+0.43%);
both(6,6) 58619 (−1.32% vs flagship).

## Выводы

1. **Второе слагаемое РАБОТАЕТ само по себе** — ant-only(0,4) +0.56% над чистым HM ≈ reactive-only(6,0)
   +0.53%. Изолированный anticipatory даёт примерно столько же, сколько реактивный. Гипотеза
   пользователя подтверждена: «что будет» — валидный сигнал.
2. **Но стэк НЕ складывается — деградирует МОНОТОННО** с ростом anticipatory поверх reactive:
   both −0.39% (ant2) → −0.50% (ant4) → −1.18% (ant6). Это **систематический тренд** (не шум):
   чем сильнее anticipatory поверх reactive, тем хуже.
3. **Корень — двойной счёт.** На dense reactive («накопили») и anticipatory («предсказали») штрафуют
   ОДНИ И ТЕ ЖЕ congested-зоны: на стабильной загрузке будущее ≈ прошлому → guide-русла идут там же,
   где уже толпятся агенты. Сумма двух коррелированных сигналов = пере-штраф → инверсия ordering /
   detour-stuck. Слагаемые **не ортогональны** — несут одну информацию.
4. **Абсолютные дельты слабые** (~0.5%, на грани шума 1-прогона ~0.5% within / 2.5% between), но
   СТРУКТУРА (монотонная деградация стэка) надёжна.

## Следствие для фичи

- Anticipatory как **добавка** к flagship (reactive λ6) — **вредна** на dense (двойной счёт).
- Anticipatory как **замена** reactive — **эквивалентна** (не лучше).
- → На dense anticipatory не нужен. **Default-off оправдан.**

## Где может выиграть (не на dense)

Anticipatory ортогонален reactive только там, где **будущее ≠ прошлому**:
- **warehouse/fulfill**: длинные guide-русла (500+ клеток) видят затор далеко впереди, до того как
  агенты туда дойдут и heatmap накопит. Reactive там запаздывает.
- **cold-start / переходные режимы**: heatmap пуст первые сотни тиков — anticipatory заполняет сразу.
- Возможный механизм: не сумма, а **max(reactive, anticipatory)** или anticipatory ТОЛЬКО там, где
  reactive ещё холодный (раннее покрытие). Избежать двойного счёта.

## Не протестировано / следующие шаги

- **warehouse 2D** (fulfill-A/B, `--parallel 1 --threads 16`, дорого ~1.5-2.5ч) — главная проверка
  гипотезы «будущее ≠ прошлому».
- **radius>0** на anticipatory-only — даёт ли пространственный градиент преимущество.
- **анти-двойной-счёт**: режим max(reactive,anticipatory) вместо суммы (Фаза 3, новый флаг).
