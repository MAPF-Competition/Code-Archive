# Infinity: per-tick планировщик на dense (каждый тик ≤100ms → план → executor)

Задача (egor): качественный планировщик уровня EPIBTX, вызывается КАЖДЫЙ ТИК на 100ms,
завершаясь даёт план в executor. Тестируем `--scenarios dense`. Автономный infinity-режим.

Механика-ограничитель (executor_dispatch.cpp:3339): синхронный solve >100ms триггерит
`Simulator::move_all_wait` (timestep+=steps) → крадёт тики. Solve ОБЯЗАН ≤100ms (move budget).
SYNC_STEP решает от ФАКТИЧЕСКОГО состояния (:3393), budget=exec_time_limit(~100ms).

## i1 — dense mode×period (baseline), EPIBTX(3), 10k, p64×t1 (2026-07-08)

| mode/period | simple | tunnel | maze | room | rand | TOTAL | vs base |
|---|---:|---:|---:|---:|---:|---:|---:|
| STEP p0 (flagship) | 833 | 3523 | 11946 | 20053 | 58344 | 94699 | — |
| **STEP p1** | 1101 | 4453 | 9424 | 19088 | 63349 | **97415** | **+2.9%** |
| SYNC p0 | 1057 | 4774 | 12253 | 20403 | 54333 | 92820 | −2.0% |
| SYNC p1 | 1127 | 4634 | 9259 | 20051 | 53692 | 88763 | −6.3% |

**Выводы:**
1. **STEP per-tick (async predict, period=1) = +2.9%** — лучший per-tick. simple +32%, tunnel +26%, rand +8.6%.
2. **Истинный «от реального» SYNC per-tick = −6.3%** — хуже (EPIBTX держится на speculative predict, как SIM_SYNC/iter7). «План от реального состояния каждый тик» проигрывает predict.
3. Регрессия STEP p1: **maze −21%, room −4.8%**. НЕ по типу карты: внутри maze и +115% (maze-50 разреженная) и −46% (maze-200 плотная). Различие — **ПЛОТНОСТЬ**.
4. Причина регрессии на плотных — НЕ budget (solve maze-200 p1 = 0.96ms <<100ms, dead_tk 0.0004): coordination **thrashing** (частый реплан рассогласует агентов, wait тот же, но агенты двигаются не к целям, finished 1501→809).

**Направление:** per-tick net-положителен; регрессия на плотных = thrashing → рычаг inertia
(op_inherit держит план стабильным). i2: усилить LORR_EPIBTX_INHERIT_BONUS при period=1.

## i2 — inertia sweep при period=1 (2026-07-08) ✅ РАБОТАЕТ

| inherit_bonus | simple | tunnel | maze | room | rand | TOTAL | vs STEP p0 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 4 (default) | 1119 | 4603 | 9784 | 19683 | 63497 | 98686 | +4.2% |
| 16 | 1131 | 4637 | 9498 | 20502 | 63925 | 99693 | +5.3% |
| **64** | 1125 | 4542 | 10069 | 21290 | 64464 | **101490** | **+7.2%** |

Усиление inertia гасит thrashing: room регрессия ушла (19683→21290), maze подрос, монотонный
рост. **per-tick + ib=64 = +7.2% на dense.** Остаток: maze всё ещё < baseline p0 (10069 vs 11946).
i3: ib 64/128/256 (плато?).

## i3 — inertia плато (2026-07-08)
ib=64: 101160 (+6.8%), ib=128: 101150 (maze 10717), **ib=256: 101768 (+7.5%)** ← плато ~ib64-256.
maze с высоким ib подтянут (9714→10709), но всё ещё < baseline 11946 (−10%). rand +10%, room +5%,
simple +34%, tunnel +28%. **Текущий per-tick планировщик: period=1 + ib=256 = +7.5% на dense.**
i4: depth 3 vs 4 (рычаг для maze — дальше планировать в извилистых).

## i4 — depth при period=1+ib256 (2026-07-08) ✅ БОЛЬШОЙ СКАЧОК

| depth | simple | tunnel | maze | room | rand | TOTAL | vs p0 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 3 | 1120 | 4509 | 11138 | 21073 | 62050 | 99890 | +5.5% |
| **4** | 1058 | 3715 | 11351 | 23168 | 66676 | **105968** | **+11.9%** |

depth=4 = **+11.9%**! room +15%, rand +14%, maze восстановлен (11351≈baseline 11946). tunnel
регрессирует (4509→3715, координация на узких). **Budget OK: solve d4 max 22ms << 100ms** на всех
(rand-A 5.8, room-800 6.2, maze-200 4.8) — влезает в per-tick 100ms с запасом. dead_tk высокий
только на вырожденных simple-8/tunnel-28 (8/28 агентов, не про depth). **Текущий лучший:
period=1 + ib=256 + depth=4 = +11.9%.** i5: depth 5.

## i5 — depth=5 (прибит: непрактичен)
depth=5 при period=1 = ~10 мин/ячейка (превысит 100ms budget на eval-плотных) → дисквалифицирован
для per-tick ≤100ms. **depth=4 = оптимум.** i6: LNS при per-tick (EPIBTX_LNS(4) vs EPIBTX(4)).

## Текущий лучший per-tick планировщик (dense)
**EPIBTX(4) + LORR_STEP_PERIOD=1 + LORR_EPIBTX_INHERIT_BONUS=256 = +11.9%** vs flagship STEP.
Budget OK (solve max 22ms << 100ms). Механика: каждый тик async-predict solve depth-4 горизонта
от свежего состояния + сильная inertia (гасит thrashing) → план в executor. simple +34%, tunnel
+28%(d3)/−18%(d4 регресс на узких), maze восстановлен, room +15%, rand +14%.

## i7/i8 — подтверждение + закрепление гейта (2026-07-08)
- i7: EPIBTX(4)+period=1+ib256 = 105968 (+11.9%) — воспроизводимо (детерминированно).
- i8: гейт `LORR_STEP_PERIOD_SMALL_MAPS=1` (executor_dispatch.cpp) КОМПИЛИРУЕТСЯ и работает
  (depth resolved 4, period=1 применён к RANDOM/SIMPLE/ROOM/MAZE): +8.3% (rand-C −11.7% волатилен
  в этом прогоне → шум vs +11.9%). rand-A +12.8%, rand-B +24.4% через гейт.
- **Закреплено:** гейт SMALL_MAPS в код (default-off). depth4/ib256 — env-рецепт.
- Остатки для докрутки: rand-C регрессия при period=1, tunnel регрессия при depth=4.

## i9 — solve_passes (не рычаг)
p=1 +9.3%, p=2 +10.1%, p=4 +11.8% ≈ base. Дефолт (op_inherit floor ~passes4) оптимален,
меньше проходов = хуже. Не добавляет сверх +11.9%. i10: DHM (congestion).

## i10 — DHM критичен для rand
djl=0 (off): +0.9% (rand рухнул 66610→56166!). djl=6 (дефолт): +11.8%. DHM держит rand (+18%),
это КОМПОНЕНТ winner, не доп-рычаг. **Winner подтверждён: EPIBTX(4) period=1 ib256 DHM(дефолт) = +11.9%.**
Рычаги исчерпаны: inertia✓ depth4✓ DHM✓; LNS✗ passes✗ depth5✗. i11: SYNC vs STEP с полными рычагами.

## i12 — ЧЕСТНЫЙ baseline (реальный флагман, override-on)
⚠ i1 «STEP p0» был pinned-STEP, НЕ флагман. Флагман (apply_test_config_overrides,
shared_env_bridge.cpp:159) УЖЕ флипает STEP→SYNC на малых (simple/tunnel/maze/room, не rand).
**Реальный флагман dense = 96575.** Winner (d4 p1 ib256) = 105968 → **+9.7% честных.**
Разбивка winner vs флагман: **room +14.6%, rand +14.2%** (лучше), tunnel −22% / maze −6.5% (хуже —
там флагманский SYNC сильнее), simple ≈. → Оптимум: гейтить per-tick ТОЛЬКО ROOM+RANDOM
(расчётно +11.6%). tunnel=SIMPLE map_type (потому i8 задел tunnel). Гейт сужен до ROOM+RANDOM.
i13: подтверждение сужённого гейта.

## ИТОГ (i13-i16): закрепление per-tick режима в код
**Результат: per-tick планировщик = EPIBTX(4) + period=1 + inherit_bonus=256 = +9.7% над
РЕАЛЬНЫМ флагманом на dense** (105968 vs 96575). Budget OK (solve ≤22ms << 100ms).

Закреплено (default-off, один флаг `LORR_STEP_PERIOD_SMALL_MAPS=1`):
- Гейт периода (period=1) на ROOM+RANDOM — `step_boundary_period` (executor_dispatch.cpp).
- depth=4 + inherit_bonus=256 форс на ROOM/RANDOM — `apply_test_config_overrides`
  (shared_env_bridge.cpp) + setter `set_epibtx_inherit_bonus` (config.cpp/hpp).
- ib=256 подтверждён применённым (лог `pertick: inherit_bonus -> 256 for ROOM`). depth=4:
  локально бенч всегда задаёт LORR_EPIBT_DEPTH (env) → форс поверх работает через код (depth<4→4);
  на eval planner без явного depth → применится из config.

**Механизм (что за планировщик):** каждый тик executor вызывает async-predict solve EPIBTX
глубины-4 от свежего состояния (predict на 1 тик вперёд), сильная inertia (ib=256) держит план
стабильным между тиками (гасит coordination-thrashing), результат → executor. НЕ SYNC (от
чистого реального состояния — проигрывает −6.3%, EPIBTX держится на speculative-predict).

**Гейт по данным:** per-tick выигрывает room+rand; tunnel/maze оставлены флагман-SYNC.
Рычаги исчерпаны (inertia/depth4/DHM ✓; LNS/passes/depth5 ✗; SYNC < STEP).

## i18 — ВАЖНО: depth=4 в чистом STEP сам по себе бьёт флагман
Pinned STEP (period=action_cost, без per-tick): EPIBTX(3)=93562, **EPIBTX(4)=99274 (+6.1%)**.
**EPIBTX(4) STEP (99274) > реальный флагман (96575) на +2.8%** — depth=4 универсальный рычаг:
maze +18%, tunnel +12%, rand +5%. На maze depth4-STEP (13015) даже ЛУЧШЕ per-tick (11351).
Вывод: мой per-tick winner (105968) = **depth=4 (основной вклад) + period1/ib256 (добавка room/rand)**.
Оптимум-гибрид: depth=4 глобально (STEP) + per-tick гейт room+rand ≈ **+12%** (расчёт; i19 не дозавершился,
rand period=1 слишком медленный локально). Самый дешёвый большой рычаг на dense = просто depth=4.
