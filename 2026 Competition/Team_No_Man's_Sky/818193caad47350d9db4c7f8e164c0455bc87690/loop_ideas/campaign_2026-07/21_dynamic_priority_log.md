# Task 21 — dynamic agent priority log (campaign 2026-07)

Отправная точка: статический PROGRAM intersection-field ×10 = fulfill-A **+12.80%** /
fulfill-B +7.82% vs DISABLE (planning-27, 2-run вне шума). Бары для ВСЕГО: (1) DISABLE,
(2) статический PROGRAM (динамика обязана бить статику).
Фрейм: EPIBTX d3, TOPK BG, GG ENABLE, 10k, p4×t16 (fulfill), real delay.

## Part A — код готов: PriorityField-порт на iron/orz/maze/room

`priority_field.cpp` расширен: intersection-детектор (4 орто free + ≥3 диаг walls) для
WAREHOUSE/IRON/MAZE/ROOM; bottleneck-детектор (free<threshold% в Chebyshev R) для GAME
(orz). Env: `LORR_PRIORITY_FIELD_INTERSECTION_MULT` (10), `_GAME_RADIUS` (3),
`_GAME_THRESHOLD` (0.30). default priority_field.type=DISABLE → байт-в-байт. Bridge не
гейтит по WAREHOUSE (shared_env_bridge.cpp:619) → порт активен под PROGRAM/ENABLE.

### A1 — multiplier-свип на fulfill (mult=1 = within-run DISABLE-бейзлайн) ✅

| mult | fulfill-A | vs m1 | fulfill-B | vs m1 |
|---|--:|--:|--:|--:|
| 1 (≈DISABLE) | 20402 | — | 30537 | — |
| 3 | 22512 | +10.3% | 31946 | +4.6% |
| 10 (проверенный) | 22850 | +12.0% | 32963 | +7.9% |
| 30 | 22761 | +11.6% | 33272 | +9.0% |
| 100 | 22792 | +11.7% | 33367 | +9.3% |

Проверенный mult=10 воспроизведён (+12.0%/+7.9% ≈ planning-27 +12.8%/+7.82%). **fulfill-A
насыщается на mult≥10** (~22800 flat); **fulfill-B монотонно растёт до 100** (+9.3%).
mult=30 = компромисс (A +11.6% / B +9.0%). Небольшой tuning-вин mult 10→30 на fulfill-B
(+1.1%, within-run). Поле — сильный рычаг (+9-12% на обеих fulfill), робастен к mult.

### A2 — detector-порт на iron + orz (NEW карты)

**iron: marked=0** — intersection-детектор (width-1 tunnel crossing: 4 орто free + ≥3 диаг
walls) НЕ срабатывает на iron (широкие коридоры) → PROGRAM = пустое поле = no-op (=DISABLE).
iron нужен другой (heatmap-driven) детектор. Прогон убит (подтверждён no-op по marked=0).

**orz: marked=292, ПОМОГАЕТ +2.9%** (bottleneck-детектор free<30% Chebyshev R=3 отметил 292
узкие входа; EPIBTX d3 SYNC_STEP guidance ENABLE=FILE, p1×t16):

| priority_field | orz finished |
|---|--:|
| DISABLE | 5853 |
| **PROGRAM (mult=10)** | **6020 (+2.9%)** |

Прайоритет ×10 агентам в узких входах. 1-run → подтверждаю + mult-свип.

**Confirm (4 ячейки, DISABLE×2 + PROGRAM mult10/30) — +2.9% был ШУМ:**

| cell | orz finished |
|---|--:|
| DISABLE (mult=10) | 6389 |
| DISABLE (mult=30) | 5963 |
| PROGRAM mult=10 | 5944 |
| PROGRAM mult=30 | 6325 |

**Два ИДЕНТИЧНЫХ DISABLE-cell разошлись 6389 vs 5963 = 7.1% within-run** — orz дико шумит
(планер SYNC_STEP + GG недетерминированы run-to-run). PROGRAM (5944/6325) полностью внутри
DISABLE-диапазона (5963-6389). **Вердикт: orz priority-field = WITHIN NOISE, не вин.**
Первый +2.9% — артефакт 7% orz-дисперсии.

### ИТОГ Part A
- fulfill: field — **сильный проверенный рычаг** (+9-12%), mult=30 чуть лучше mult=10 на
  fulfill-B (+1.1% within-run, монотонный тренд) — minor tuning.
- **iron: marked=0** (детектор не срабатывает, широкие коридоры) → no-op.
- **orz: within noise** (7% дисперсия хоронит +2.9%) → не генерализуется.
- **Field — fulfill-специфичный.** Порт на iron/orz не окупается (детектор/шум).

## Part B — покрыт AgentWeightModel (задача 24)
Per-agent динамика power = AWM (задача 24, код готов). AWM — структурное обобщение 21B.

## Part C — BACKGROUND-обновляемая зона (most code, по результатам A/B)
