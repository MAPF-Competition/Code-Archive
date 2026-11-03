# EPIBTX(4) SYNC_STEP на maze-A/B, room-A/B — не-LNS идеи (iter1)

База: plain **EPIBTX depth 4, SYNC_STEP** (env `LORR_PLANNER=EPIBTX LORR_EPIBT_DEPTH=4
LORR_PLANNER_MODE=SYNC_STEP`), scheduler/executor/guidance = kDefaults. Данные —
`bench_results/ab_epibtx_step_vs_sync/`. Код-карта: 3 агента (2026-07-13), все утверждения
привязаны к file:line и проверены по коду.

## Ключевой reframe (что нашли)

**На maze/room ВСЯ congestion-машинерия EPIBTX выключена по умолчанию.** Cost-функция
`get_smart_dist_IMPL` (`solution/src/planner/epibtx/epibtx_score.cpp`) сводится к
`HM(endpoint,target)+depth` + priority-вес `robot_power^3`. Все congestion-термы OFF на
этих картах:
- `dijkstra_lambda=6.0` но `dijkstra_random_only=true` → DHM не считается (config.hpp:3140/3148);
- `stuck_lambda=3.0` но `stuck_random_only=true` → stuck-penalty не читается (config.hpp:3104/3108);
- `congestion_lambda=0` (нет map-гейта, config.hpp:3083), `anticipatory=0` (3174);
- `dist_compress_random_only=true` — и включать НЕЛЬЗЯ: на maze/room −30..−47% (config.hpp:3060).

→ 97% congestion-wait на maze и 28% planned-wait на room-A эмерджентны из PIBT-push,
**congestion-aware терма в стоимости нет ни одного.** Это и есть главная не-LNS поляна.

Активно на maze/room: `robot_power_exponent=3.0` (epibtx.cpp:946-948), `op_inherit=true`
(inherit_bonus=4.0), GG через HM (weighted Dijkstra), about-to-open reassign-guard=6.

## Диагностика EPIBTX(4) SYNC (по картам)

| карта | motion% | congestion-wait% | planned_wait% | rot_oh | reassign% | вывод |
|---|---|---|---|---|---|---|
| maze-A/B | 68-73 | **~97** | 9-12 | 0.3 | 46-66 | пробки/паровозики, wait=congestion |
| room-A | **32-35** | 53 | **28-30** | **0.7** | 65-68 | планер сдаётся в WAIT, много крутит |
| room-B | 43-46 | 45 | 18-21 | 0.4 | 54-64 | то же, слабее |

room — где EPIBTX бьётся сильнее всего (едет треть времени).

## Ранжированные идеи (не-LNS)

### Tier 1 — дёшево (env-sweep, без пересборки), бьёт в измеренную боль

**1. Анти-wait / анти-spin op-shape knobs (цель: room planned_wait 28%, motion 32%, rot 0.7).**
Default-off, БЕЗ map-гейта → чистый env-sweep, полностью reversible. Кандидаты (epibtx_score.cpp):
- `LORR_EPIBTX_MOMENTUM_BONUS>0` (деф 0, :3246) — форвард-в-текущем-направлении на HM-ties (:934-944), документированный фикс axis-tie livelock;
- `LORR_EPIBTX_TERMINAL_FACING_BONUS>0` (деф 0, :3249) — детерминир. axis-commit на ties (:956-989);
- `LORR_EPIBTX_LEADING_ROTATE_PENALTY>0` (деф 0, :3243) — гасит спекулятивные R↔C развороты (:656-663);
- `LORR_EPIBTX_GAIT_TIEBREAK=1` (деф false, :3237) — leading-FORWARD / anti-WAIT tie-break (:885-919);
- `LORR_EPIBTX_OBJ_ARRIVE_BONUS>0` (деф 0, :3316) — премия за реальное достижение цели vs зависание в клетке от неё;
- `LORR_EPIBTX_IDLE_TAIL_PENALTY` / `F_STREAK_BONUS` (деф 0, :3078-3079).
Ожидание: room ↑ (меньше WAIT/rotate → выше motion_ratio). Риск низкий (reversible, no gate).

**2. Включить DHM/congestion на maze/room = «сделать DHM» из запроса.**
Λ уже настроены, снимаем только гейт:
- `LORR_EPIBTX_STUCK_RANDOM_ONLY=0` (stuck_lambda=3 готов) → movement-heatmap penalty (:275-333);
- `LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY=0` (lambda=6) → congestion-Dijkstra REPLACE (:198-214);
- `LORR_EPIBTX_CONGESTION_LAMBDA>0` (нет гейта) — cross-tick EMA congestion lift (:224-230).
Цель: 97% congestion-wait на maze. Риск средний: гейт стоял true, т.к. penalty вредил orz;
maze/room — **непротестированное** направление. DHM-recompute MT (budget 40ms, every 5) → на
single-thread покрытие тонкое, но есть graceful HM-fallback (downside ограничен).

**3. Свип `robot_power_exponent` (2/3/4/5) — активен на maze/room (epibtx.cpp:946).**
Меняет резкость приоритета far-агентов в PIBT-push → влияет на разрешение пробок. Дешёвый env-sweep.

### Tier 2 — больше работы / нужна аккуратность

**4. GG (user: «улучшить GG»).**
- **maze**: GG = программный `set_maze()` (80/20 flipped snake, graph_guidance.cpp:1170-1293),
  исторически **+36% valid** на d3 (readme/guidance/results.md:100). НО **нет env-knob'ов** —
  тюнинг = править `set_maze()` (SOFT_PENALTY=80/SOFT_OK=20) или подложить `guidance_graphs/maze-32-32-2.txt`.
- **room**: GG грузится из `guidance_graphs/room-64-64-16.txt` (перекрывает set_room). Эффект
  **не измерен** (старый ablation невалиден из-за бага DISABLE). ШАГ 0: реально померить GG on/off
  на room, потом тюнить файл.
- Дешевле файлов: static topology passes поверх любого GG, все default-off —
  `LORR_GG_CONTRAFLOW_BUMP`, `LORR_GG_ONEWAY_ENABLE`, `LORR_GG_BRIDGE_BUMP`, `LORR_GG_VERTEX_DELAY`
  (shared_env_bridge.cpp:663) — направленный bias без правки HM/файлов.

**5. `block_penalty_lambda>0` / `admission_lambda>0` (деф 0).** block (:726-791) — обход стоящих
блокеров вбок (полезно в узких maze-коридорах). admission (:810-864) — метринг входа в коридор,
НО добавляет WAIT → бьёт против planned_wait, осторожно на room.

### Tier — анти-thrash: ОТКРЫТО, тестировать (обновлено 2026-07-13)

- **Scheduler anti-thrash — НЕ закрыто.** Первый скепсис был по старым данным (LNS-флагман/STEP/dense:
  stability_bonus 46368→38773; reassign ON=+15-31%). ПРОГНАЛ switch-margin {5-40} на нашей базе
  (EPIBTX4 SYNC, 2-run): reassign 51%→21%, но finished ±шум (Σ семейств лёгкий минус). НО это 1 из 4
  механизмов + грубая сетка. **План эксперименты A1-A7 — задача 53 §6** (мелкий margin 1-5%, min-hold,
  ping-pong, freq-limit, комбо, поверх planner-фикса). stability_bonus (cost-discount) — тот REFUTED,
  но порог-на-APPLY механизмы — другой класс, открыты.

### Tier — НЕ делать (landmine / no-op)

- **dist_compress на maze/room** — −30..−47% (config.hpp:3060). Landmine.
- **active_nearest_fraction** — гейчен на track==SCHEDULER, на Combined-флагмане НЕ применяется
  (ANF=1.0 no-op); S-track замеры крошечные и mixed (maze-A/room-A даже −). Низкий приоритет.
- **maze priority field** (30 клеток ×10) — на plain EPIBTX −3% / в пределах шума (todo/48).

## Предлагаемый первый эксперимент

Один env-sweep поверх EPIBTX(4) SYNC на группе `ab` (20 сценариев), Tier-1 knobs — без пересборки:
батч 1 = анти-wait (momentum / terminal_facing / leading_rotate / gait), батч 2 = DHM-гейты
(stuck_random_only=0, dijkstra_random_only=0), батч 3 = robot_power_exponent. Сравнивать finished
vs база (d4 SYNC) по per-scenario нормировке (`scripts/analyze_ab_step_sync.py`-стиль).
