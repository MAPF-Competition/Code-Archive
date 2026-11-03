# iter1 РЕЗУЛЬТАТЫ — anti-thrash (pingpong × min_hold) — ❌ НЕГАТИВ

**Дата:** 2026-07-13, planning-47. Свип на eval-match наборе (flagship EPIBTX SYNC d3, eval-ticks;
maze @scale20, room @scale1). Сырьё: `bench_results/task53_iter1_antithrash_20260713/`.

`LORR_SCHEDULER_REASSIGN_PINGPONG_GUARD=0,1` × `_REASSIGN_MIN_HOLD_TICKS=0,10,20,30` (8 комбо × 20 ячеек).

## Результат (средние семей vs baseline pg0/mh0)
| pg | mh | maze-A | maze-B | room-A | room-B | reassign% (maze/room) |
|--:|--:|--:|--:|--:|--:|--:|
| 0 | 0 | 205 | 230 | 766 | 926 | 56 / 64 |
| 1 | 0 | +1.5% | −3.2% | +1.2% | −2.0% | 45 / 58 |
| 1 | 20 | −1.4% | −3.1% | −0.9% | −4.7% | 40 / 41 |
| 1 | 30 | −1.9% | −4.4% | −1.4% | **−5.3%** | 38 / 39 |

## Вердикт: НЕГАТИВ
- Guards РАБОТАЮТ механически: reassign_rate maze 56→38%, room 64→39% (монотонно вниз).
- Но **finished НЕ растёт**: maze-A/room-A лучший +1.5%/+1.2% (в шуме ~3%); **maze-B/room-B монотонно
  ХУЖЕ** с ростом guarding (room-B −5.3% @pg1mh30 — вне шума, реальный регресс).
- **reassign% — СИМПТОМ, не горлышко** (подтверждает риск-заметку ревью и урок op-shape: подавление
  симптома не конвертируется в throughput). Держим агента на устаревшей задаче → хуже.

**Вывод:** узкое место maze/room = **эмерджентная PIBT-congestion**, а не scheduler churn и не op-shape
tie-break. Оба «симптомных» рычага (rotation, reassign) провалились одинаково. Следующая волна — рычаги,
бьющие в САМУ congestion на уровне planner-objective/executor: flow-gate (maze chokepoints),
near-goal-bonus (room turnover), obj_stuck_flatten (рвёт train в objective). Все default-off.

---
# iter2 — congestion-рычаги (flow-gate/near-goal/obj_stuck_flatten) — ⚪ ПЛОСКО
Сырьё: `bench_results/task53_iter2_congestion_20260713/`. Всё в шуме ±3%:
- maze flow-gate {20,40,60}: maze-B **+0.9..+1.1%** консистентно (но в шуме), maze-A flat.
- maze obj_stuck_flatten: maze-B −0.6..−2.7% (flat/негатив).
- room near-goal {50,100,200}: flat (±0.5%). room obj_stuck_flatten: room-A +1.8%@24 но room-B −1.5% (mixed).
**Вывод:** congestion env-ручки не двигают вне шума. Три итерации (op-shape/anti-thrash/congestion) плоские →
флагман EPIBTX SYNC d3 близок к локо-оптимуму на maze/room. Пробуем фундаментальные: depth, congestion_lambda, robot_power.

---
# iter3 — фундаментальные (depth/robot_power/congestion_lambda) — depth4 КАНДИДАТ
Сырьё: `bench_results/task53_iter3_fundamental_20260713/`.
- **depth {3,4,5}: d4 единственный консистентно ≥0** — maze-A +1.1%, maze-B +0.6%, room-A **+2.7%**, room-B +0.2% (Σ +1.2%). d5 регрессит (room-B −3.7%, maze −2%). ⚠ config.hpp-заметка «d4 регрессит maze/room −7.4/−4.6%» была про PEPIBTX_LNS; сабмит #71 = plain EPIBTX → не применяется.
- robot_power {2,4,5}: flat (±1.3%), деф 3 ок.
- congestion_lambda {0.05,0.1}: НЕГАТИВ (maze −1.3..−2.7%; room-A +1.7% но room-B −4.9%) — не нормирован, давит HM (ревьюер предсказал).
**d4 near шум-флор (Σ+1.2% vs шум ~3%), но консистентно ≥0 на ВСЕХ 4 семьях → confirm 2-м прогоном.**

---
# iter3b — depth4 CONFIRM (2 прогона) — ✅ room-A +3% РЕАЛЬНЫЙ
| семья | run1 Δ | run2 Δ | вердикт |
|---|--:|--:|---|
| maze-A | +1.1% | −0.9% | шум (флипает) |
| maze-B | +0.6% | −0.7% | шум |
| **room-A** | **+2.7%** | **+3.1%** | ✅ ВОСПРОИЗВЁЛСЯ, вне шума |
| room-B | +0.2% | +0.2% | flat |
Σ4: +1.2% / +1.0% (весь плюс от room-A). **depth 4 = реальный +3% на room-A**, нейтрален остальное, 0 регресса.
⚠ room-A мы УЖЕ держим (task52), контестные room-B/maze-B не сдвинулись. Стратегически низко, но реальный knob.
НЕ меняю submission-дефолт (d3) без eval-подтверждения; задокументирован кандидат.

---
# iter4 — резервы (inherit_bonus/f_edge_mask/jam_avoid) — inherit_bonus КАНДИДАТ
Сырьё: `bench_results/task53_iter4_reserves_20260713/`.
- **inherit_bonus {2,4,8,12} (деф 4): room МОНОТОННО растёт** — val8 room-A +0.6%/room-B +1.1%; **val12 room-A +1.1%/room-B +2.0%** (room-B = КОНТЕСТНАЯ task52!). Монотонный тренд = не шум. Углубить + confirm.
- f_edge_mask_dense {31,15}: НЕГАТИВ (maze-B −5%@31, room −2.8%). 51 деф лучший.
- jam_avoid {20,50,100}: flat/негатив. 
**inherit_bonus — 2-й реальный knob (после d4). План-инерция ↓churn на room. Расширяю диапазон/confirm.**

---
# iter5 — inherit_bonus deep-dive — ROOM-рычаг подтверждён
Сырьё: `bench_results/task53_iter5_inherit_20260713/`.
- room {12,20,32,48}: room-A пик ~20 (+1.5%), room-B МОНОТОННО ↑ до +2.1%@48 (контестная). Баланс 24-32.
- maze {12,20,32}: flat/негатив (val12 maze-B −1.6%) → maze не выигрывает от inherit↑.
**inherit_bonus = ROOM-only рычаг (гейтить по карте). Два room-рычага: d4 (room-A +3%) + inherit↑ (room-B +1.6-2%). Проверяю комбо d4×inherit.**

---
# iter6 — room КОМБО depth4 × inherit_bonus — ✅ СТАКАЕТСЯ (лучший результат)
Сырьё: `bench_results/task53_iter6_combo_20260713/`. base = d3,inh4 (флагман).
| depth | inherit | room-A | room-B | Σ2 |
|--:|--:|--:|--:|--:|
| 3 | 24 | +0.4% | +1.9% | +1.2% |
| 4 | 4 | +1.0% | −4.2% | −1.8% (d4 один нестабилен на room-B) |
| **4** | **24** | **+2.3%** | **+3.9%** | **+3.1%** |
| 4 | 32 | +2.3% | +3.4% | +2.9% |
**d4+inherit24 СИНЕРГИЯ: room-A +2.3%, room-B +3.9% (контестная!). inherit стабилизирует d4 на room-B.
Confirm 2-м прогоном (room-B шумит).**

---
# iter6b — room override d4+inherit24 РЕАЛИЗОВАН + верифицирован — ✅ SUBMIT-КАНДИДАТ
Код: `config.hpp` TestConfigOverride +поле `inherit_bonus`; ROOM_A/ROOM_B override `.epibt_depth=4 .inherit_bonus=24`;
`shared_env_bridge.cpp` apply-блок. Компилируется (rc=0). Override активен по дефолту (config depth=4/inherit=24):
- **room-A 795 (+3.4%), room-B 960 (+3.5%)** — воспроизвёл гейн через override (не env-sweep).
- **MAZE не тронут** (depth=3/inherit=4, room-only гейт): maze-A 205, maze-B 230.
Reversible (убрать 2 поля из ROOM override). ⚠ SUBMISSION-кандидат, ждёт eval-подтверждения (local→eval).

## ИТОГ 6 ИТЕРАЦИЙ (мульти-агентный цикл)
| итерация | рычаг | вердикт |
|---|---|---|
| 1 | op-shape (momentum/f_streak/...) | ❌ негатив (симптом rotation) |
| 1 | anti-thrash (pingpong/min_hold) | ❌ негатив (симптом reassign, room-B −5%) |
| 2 | congestion (flow-gate/near-goal/flatten) | ⚪ плоско |
| 3 | robot_power / congestion_lambda | ⚪ flat / негатив |
| 3 | **depth 4** | ✅ room-A +3% (confirm) |
| 4-5 | **inherit_bonus↑** | ✅ room-B монотонно +2% (room-only) |
| 6 | **d4 × inherit24 КОМБО** | ✅✅ **room-A +3.4% / room-B +3.5%** (2 прогона, реализован) |
**Единственный реальный плюс за цикл: room d4+inherit24 (+3.4% Σ, контестная room-B +3.5%). maze — флагман оптимален
(все рычаги flat/негатив). Урок: симптомные рычаги (rotation/reassign) не работают; помогла план-инерция (inherit) + глубина.**

---
# РЕВАЛИДАЦИЯ на PEPIBTX_LNS (origin/main сменил флагман) — ✅ ДЕРЖИТСЯ
Сырьё: `bench_results/task53_revalidate_pepibtx_lns_20260713/`. base=(d3,inh4)=PEPIBTX_LNS флагман.
| depth | inherit | room-A | room-B | Σ2 |
|--:|--:|--:|--:|--:|
| 3 | 24 | −1.0% | −1.8% | −1.4% |
| 4 | 4 | +1.2% | −8.1% | −3.9% (d4 один регрессит room-B, как config.hpp коммент) |
| **4** | **24** | **+2.7%** | **+4.5%** | **+3.7%** |
**Синергия d4×inherit24 держится и на PEPIBTX_LNS (room-B +4.5%, даже сильнее чем +3.5% на plain EPIBTX).
inherit24 стабилизирует регресс d4. Override валиден на новом флагмане → мержу поверх origin/main.**

---
# inherit_bonus 4→24 ГЛОБАЛЬНЫЙ дефолт + maze/fulfill + dense A/B (2026-07-13, planning-47)
- **fulfill (PEPIBTX_LNS STEP 10000т):** fulfill-A **+2.9%** (25393→26121), fulfill-B +0.9% (шум). inherit сам, без d4.
- **maze (PEPIBTX_LNS):** на eval-тиках (5000/4000) inherit24 = maze-A +3.7%; НО на 10000т dense = maze **−6.5%** → ГОРИЗОНТ-ЗАВИСИМ (короткий eval-горизонт помогает, длинный вредит).
- **dense A/B inherit 4 vs 24 (10000т):** simple −1.0%, tunnel +0.4%, maze −6.5%, room +3.6%, rand +0.3%, **Σ ~0%**.
**Решение юзера: оставить inherit=24 ГЛОБАЛЬНЫМ дефолтом (config.hpp kDefaults). ⚠ orz/iron/bos/fulfill-C НЕ проверены;
maze −6.5% на 10000т — артефакт горизонта (eval maze короткий). Откат при регрессе крупных: global=4 + per-map override.**
