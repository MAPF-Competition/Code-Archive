# iter1 — Приоритет агентов и push-разбор (robot_power / obj_* / inherit)

**Фокус:** поднять `finished` на maze-A/B + room-A/B (flagship = plain EPIBTX,
SYNC_STEP override, depth 3, eval-ticks). Все идеи — env-gated, reversible, unset = флагман.
**Боль (BASELINE.md):** maze — едет 62-67%, но **61-69% (eval) / ~97% (task53) ожидания = congestion**
(PIBT-push паровозики); room — едет 44-50%, reassign 64-66%, plan_err десятки тысяч (per-tick churn).

## Механизм push-разбора (источник истины — код)

`recompute_order_and_power` ([epibtx.cpp:943-983](../../solution/src/planner/epibtx/epibtx.cpp)) строит
`robot_power[r]`. Бэктрекер максимизирует `cur_score += diff·robot_power[r]` (diff = снижение HM агента r
за выбранную op). Базовая сила `power0 = (max_weight − rank[r]) / max_weight ∈ (0,1]` (1.0 — топ-приоритет
near-goal, ~0 — хвост очереди), затем `power = power0 ^ robot_power_exponent`.

**Ключ к congestion:** при exp=3 хвост очереди имеет `power≈power0^3≈0.001` → оптимизатор НЕ ценит их
прогресс → в коридоре near-goal агент проталкивается, а хвост ждёт = **паровозик**. Уплощение веса
(меньше exp / floor / stuck-flatten / uniform) заставляет ценить прогресс большего числа агентов ≈
throughput (сам комментарий epibtx.cpp:945-946: «LNS максимизирует ЧИСЛО продвигающихся ≈ throughput»).
→ на congested maze «flatten-направление» = разбор пробок. Гипотеза направления: exp ВНИЗ (2) и
floor/flatten ВВЕРХ ломают паровозики; exp ВВЕРХ (4,5) заостряет (чище на слабо-congested, хуже на
maze). Проверяем обе стороны.

## Что проверено по коду (гейты)

| флаг | env | дефолт | fires на maze/room? |
|---|---|--:|---|
| `robot_power_exponent` | `LORR_EPIBTX_ROBOT_POWER_EXPONENT` | **3.0** | ДА — `power_exp_target={SIMPLE,RANDOM,ROOM,MAZE}` (epibtx.cpp:964-966), positive-double |
| `obj_stuck_flatten_thr` | `LORR_EPIBTX_OBJ_STUCK_FLATTEN_THR` | **0 (off)** | ДА — `thr>0 && (!random_only‖RANDOM)`, `random_only`=false деф (epibtx.cpp:934-941) |
| `obj_power_floor` | `LORR_EPIBTX_OBJ_POWER_FLOOR` | **0.0 (off)** | ДА — `power_exp_target` (epibtx.cpp:973), nonneg-double |
| `obj_uniform_power` | `LORR_EPIBTX_OBJ_UNIFORM_POWER` | **false (off)** | ДА — `obj_power_target`, `..._RANDOM_ONLY`=false деф (epibtx.cpp:922-926) ⚠ |
| `inherit_bonus` | `LORR_EPIBTX_INHERIT_BONUS` | **4.0** | ДА — `op_inherit=true` глобально, без map-гейта (config.hpp:3386-3387) |
| `neargoal_deprio_dist` | `LORR_EPIBTX_NEARGOAL_DEPRIO_DIST` | 0 | **НЕТ — RANDOM-only гейт** (epibtx.cpp:1177) → на maze/room no-op, ОТБРОШЕН |

Дефолты — config.hpp:3344/3445-3456/3386-3387; парсинг — config.cpp:424/472-478/437.
`obj_stuck_flatten` читает `consec_wait_per_agent`, который обновляется **безусловно** каждый `solve()`
(compute_deadlock_force_rotate, [epibtx_solve.cpp:311-312](../../solution/src/planner/epibtx/epibtx_solve.cpp);
++/reset в [deadlock_force_rotate.hpp:74-79](../../solution/src/planner/epibt/deadlock_force_rotate.hpp))
→ сигнал ЖИВОЙ на maze/room. ⚠ **счётчик в единицах solve-вызовов, не тиков**: блок force-rotate НЕ
stamp-gейчен (в отличие от congestion-commit ниже), при `solve_passes=4` инкремент ~×2-4/тик → порог
трактовать грубо, брать с запасом.

Взаимодействие: `obj_uniform_power` делает `continue` до exponent (epibtx.cpp:947-950) → floor/flatten НЕ
применяются (all-or-nothing). `obj_power_floor` и `obj_stuck_flatten` стэкаются с exponent (после него,
:971-981). stuck_flatten ставит power=1.0 только застрявшим, floor поднимает ВЕСЬ хвост.

---

## Идея A (приоритет 1) — `obj_stuck_flatten_thr`: точечный анти-паровозик

**Что:** застрявшим хвостам (consec_wait ≥ thr) поднять `robot_power`→1.0, оставив exp3-градиент
прогрессирующим. Самый хирургический вес-lever: трогает ТОЛЬКО жертв паровозика, не ломая общий приоритет.
**Бьёт:** maze 68-97% congestion-wait напрямую (жертвы-хвосты в коридорах становятся весомыми → LNS
считает их разблокировку net-positive → рвёт train).
**Свип:** `LORR_EPIBTX_OBJ_STUCK_FLATTEN_THR ∈ {8, 16, 24, 40}` (единицы solve-calls, грубо; малые thr
агрессивнее). `..._RANDOM_ONLY=0` (уже дефолт). vs база thr=0.
**Ожидание:** maze finished ↑ при среднем thr (16-24); слишком малый (8) — over-flatten, теряет
приоритет near-goal (риск как у uniform); большой (40) — почти no-op. Room слабее (congestion 41-49%).

## Идея B (приоритет 2, ЯВНЫЙ фокус задачи) — `robot_power_exponent` свип {2,4,5}

**Что:** крутизна rank-приоритета. Деф 3.0. exp=2 → точная ветка power·power (флаг байт-в-байт при 2.0).
**Бьёт:** резкость приоритета far/хвост-агентов в push. exp ВНИЗ (2) выравнивает к хвосту → мягче
паровозики; ВВЕРХ (4,5) заостряет near-goal доминирование.
**Свип:** `LORR_EPIBTX_ROBOT_POWER_EXPONENT ∈ {2, 4, 5}` vs база 3.
**Ожидание:** для maze congestion гипотеза — **exp=2 ≥ 3** (flatten-направление); 4/5 скорее хуже на maze,
но могут помочь room (там congestion ниже, приоритет near-goal = быстрее закрыть короткие). Тест обеих
сторон обязателен — знак может отличаться maze vs room.

## Идея C (приоритет 3) — `obj_power_floor`: непрерывный мягкий пол хвоста

**Что:** `power = max(power, floor)` для всего хвоста (после exponent) — партиал-uniform без убийства
top-градиента. Мягче Идеи B (не трогает верх) и мягче uniform (не уплощает всех).
**Бьёт:** тот же train-механизм, что A/B, но континуально: хвост `power0^3≈0.001` → floor → LNS ценит их
convoy/unblock-ходы.
**Свип:** `LORR_EPIBTX_OBJ_POWER_FLOOR ∈ {0.05, 0.1, 0.2, 0.35}` vs база 0.0.
**Ожидание:** monotone-ish на maze до перегиба (~0.2-0.35, где хвост начинает конкурировать с near-goal и
крадёт их проталкивание). Дешёвый env-свип, хорошо стэкается-сравнивается с A.
**Аггр. арм (риск):** `LORR_EPIBTX_OBJ_UNIFORM_POWER=1` (все веса=1.0). ⚠ in-code claim (epibtx.cpp:920-931)
«вредит тесным maze/room» — держать как крайнюю точку floor→∞, НЕ первичный; проверить, но ожидание−.

## Идея D (приоритет 4, room-focused) — `inherit_bonus`: план-инерция против churn

**Что:** `dist -= inherit_bonus × len(общий префикс с планом прошлого boundary)`. Деф 4.0 (op_inherit=true).
Выше = липче к прошлому плану (меньше реройта/петель), ниже = свободнее.
**Бьёт:** room reassign 64-66% + plan_err десятки тысяч (per-tick F-reject/replan churn) — иная ось, чем
A/B/C (кросс-boundary план-реюз, не push-вес). Стикнее план → меньше op-churn/тик.
**Свип:** `LORR_EPIBTX_INHERIT_BONUS ∈ {2, 6, 8, 12}` vs база 4 (в HM-единицах, dist~50-200).
**Ожидание:** room plan_err ↓ при 6-8; слишком высокий (12) — инерция держит устаревший план при смене
задачи (reassign-конфликт) → возможен регресс. maze менее чувствителен (короче горизонты). Вторичная —
гоняем после A-C; если A-C сдвинут congestion, характер churn меняется (ср. task53 §6 A7).

---

## Прогон (BASELINE.md методология)
- maze: `run_remote.sh --scenario-group maze-ab --eval-ticks --delay-scale 20 --parallel 16 --threads 1` (`SSH_OPTS="-p 2222"`).
- room: `run_remote.sh --scenario-group room-ab --eval-ticks --parallel 16 --threads 1`.
- Судить по **Σ/среднему семей** (5 ячеек), НЕ по одиночным эталонам (seed-шум ±10-22%; maze-эталоны N=50
  особенно). Финалист — 2 прогона, дельта вне between-run шума (Σ20 ~3.3%).
- Порядок: A (stuck_flatten) и B (exp) — самые дешёвые и прямо в maze-боль; C рядом; D — потом, room.
- Компаньон-метрики: congestion-wait% / motion% (должны двигаться при A-C), reassign% / plan_err (при D).
