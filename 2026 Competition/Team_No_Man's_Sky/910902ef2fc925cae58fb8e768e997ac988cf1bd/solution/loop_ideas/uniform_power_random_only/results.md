# obj_uniform_power RANDOM-ONLY — EPIBTX[_LNS] +2.8-4.9% на dense (planning-16)

Флаг `LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY` (default-off → флагман байт-в-байт).

## Корень (почему работает)
rand-плато EPIBTX_LNS = **objective sacrificial-lock**: `consider()` принимает ход iff
power-взвешенный distance-progress не падает (`cur_score = Σ progress·robot_power[r]`,
robot_power exp=3.0 → вес хвоста ~0.001). Escape-ходы на открытом rand **сacrificial**
(near-goal high-power агент ждёт, чтобы ≥2 tail-агента прошли) → score-негативны → отвергаются.
Поэтому LNS застревает в coordination local optimum (single/cluster destroy, swap, ILS — все
через тот же consider() — не escape'ят, верифицировано 4 ideas-раундами).

`obj_uniform_power` (вес=1 всем активным) делает sacrificial unblock net-positive → **rand
+5-8%**. НО на тесных maze/room sacrificial ВРЕДЕН (агент должен прогрессировать, не уступать):
full-gate uniform даёт maze −16%/room −14% → net −0.9% → потому obj_uniform_power **default-off**
(прошлая кампания OBJ_SPEC.md тестила гейт на {SIMPLE,RANDOM,ROOM,MAZE} — включая вредные карты).

## Фикс: RANDOM-ONLY гейт
Новый флаг сужает гейт obj_uniform_power до MapType::RANDOM → захват rand-выигрыша БЕЗ
maze/room-вреда (на них флагман-exp3 нетронут). Паттерн `*_RANDOM_ONLY` (как dist_compress).

## Результаты (dense d3 10k p64×t1 SYNC_STEP, within-run A/B `=0,1` + random_only=1)
| planner | base | uRO | TOTAL | rand |
|---|---|---|---|---|
| **EPIBTX** | 94,237 | 96,918 | **+2.84%** | +3.42% |
| **EPIBTX_LNS** | 109,751 | 114,259 | **+4.11%** | +5.55% |

EPIBTX_LNS — 3 прогона: TOTAL +3.73% / +5.98% / +4.11% (rand +5.01/+8.33/+5.55), все >+3.7%.
**Оба планера > 1.5% noise floor → EPIBTX3 > EPIBTX И EPIBTX3_LNS > EPIBTX_LNS вне шума.**

## Конфиг submit-кандидата
`LORR_EPIBTX_OBJ_UNIFORM_POWER=1 LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY=1`. Default-off,
reversible, флагман байт-в-байт. Только rand тронут (eval rand-A +6%). NB: для submit нужна
валидация на крупных картах (fulfill/iron/orz) — uniform на них НЕ применяется (random-only
гейт), значит байт-в-байт; но прогнать smoke на подтверждение.

## ⚠️ КОРРЕКЦИЯ по 4 прогонам (честная картина)
Per-rand-scenario вскрыл высокую дисперсию rand-C (900ms-клон). 4 прогона EPIBTX_LNS uniform-RO:
| run | total | rand | rand-A (eval) |
|---|---|---|---|
| #1 | +3.73% | +5.01% | +6% |
| #2 | +5.98% | +8.33% | ~+6% |
| #3 | +4.11% | +5.55% | ~+6% |
| #4 | +1.15% | +0.85% | **+6.6%** |
| **avg** | **+3.74%** | **+4.94%** | **~+6.3% (4/4 робастно)** |

run#4 per-scenario: rand-A +6.6%, rand-B +6.9%, rand-D +3.7%, **rand-C −5.9%** (выброс).
- **rand-A (EVAL-карта): +6-6.6% во ВСЕХ 4 прогонах — реальный вне-шума выигрыш на eval.**
- dense-TOTAL EPIBTX_LNS: +3.74% 4-run avg (выше ~1.5% floor в среднем; но 1 прогон +1.15% в
  шуме из-за rand-C дисперсии).
- **EPIBTX base (greedy): +2.84% / −1.50% → avg +0.67% = WITHIN-NOISE** (greedy не эксплуатирует
  flatten как LNS-свипы; EPIBTX3 > EPIBTX НЕ подтверждён).

**ЧЕСТНЫЙ ВЕРДИКТ:** EPIBTX3_LNS > EPIBTX_LNS — реальный выигрыш (eval rand-A +6.3% робастно 4/4;
dense-total +3.74% 4-run avg), dense-total шумит (rand-C). EPIBTX3 > EPIBTX within-noise.
Submit-ценность: EPIBTX_LNS на eval rand-A (+6.3% робастно). Перед submit — ещё 1-2 прогона
для устойчивости dense-total + large-map smoke (логически байт-в-байт, гейт исключает non-RANDOM).
