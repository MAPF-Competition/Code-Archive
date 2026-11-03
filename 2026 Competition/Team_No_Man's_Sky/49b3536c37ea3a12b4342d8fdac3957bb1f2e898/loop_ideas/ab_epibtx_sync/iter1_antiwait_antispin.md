# iter1 — анти-wait / анти-spin op-shape knobs (задача 53, И1), planning-47

**Дата:** 2026-07-13 · **База:** EPIBTX(4) SYNC_STEP на группе `ab` (см.
`bench_results/task53_epibtx4_sync_ab_20260713/`, Σ20=41901).

## Гипотеза (по диагностике базы, верифиц. по CSV+коду)
- **room** едет лишь 36-46% (простой 54-64%), `planned_wait` 19-27%, `rot_oh` 0.63 (room-A) —
  планер сдаётся в WAIT и крутит R↔C.
- **maze** едет ~70%, но 96-97% ожидания = пробки/паровозики (axis-tie spin из PIBT-push).
- Cost-функция `get_smart_dist_IMPL` на maze/room = чистый `HM + depth` (вся congestion-машинерия
  выключена гейтами). op-shape tie-break'и (планировщик-39) должны детерминированно ломать
  axis-tie livelock и WAIT-tail → больше motion, меньше spin/wait, больше completions.

## Knobs (прочитаны в `solution/src/planner/epibtx/epibtx_score.cpp`, default 0/off)
| knob | env | место | шкала (по коду) | магнитуда iter1 |
|---|---|---|---|---|
| momentum_bonus | `LORR_EPIBTX_MOMENTUM_BONUS` | :934 (после `dist*ops−desired`) | `−bonus*ops` если op[0]=FORWARD и снижает HM → bounded tie-break (<1 = внутри HM-клетки) | 0.5 |
| terminal_facing_bonus | `LORR_EPIBTX_TERMINAL_FACING_BONUS` | :956 | `−bonus*ops` если конец хода смотрит на цель по доминантной оси | 0.5 |
| leading_rotate_penalty | `LORR_EPIBTX_LEADING_ROTATE_PENALTY` | :656 (ДО `dist*ops`, в HM-шкале) | `+penalty` если op[0]=ROTATE/CROTATE. ⚠ `static_cast<int64_t>` → <1 усекается в 0 (no-op) | 1 |
| f_streak_bonus | `LORR_EPIBTX_F_STREAK_BONUS` | :997 (после scaling) | `−bonus*leading_f` (raw, НЕ ×ops); leading_f≤depth=4 | 4 |

**Масштаб-контроль:** `ACTIONS_NUM=4` → depth4 ≈ 256 операций (минус invalid) → одна HM-клетка
= ops_count ~100-256. Значит: momentum/terminal 0.5×ops≈75-128 < ops (внутри HM-уровня);
f_streak 4×(≤4)=≤16 ≪ ops (безопасный tie-break, HM не перебивается); leading_rotate 1 = ровно
1 HM-клетка (blunt, но малый). Все — чистые tie-break'и, флагман byte-exact при 0.

## Дизайн (screening, бинарный декартов свип — 1 билд)
`--env-sweep LORR_PLANNER_MODE=SYNC_STEP` (фикс) × 4 knob'а ∈ {0, X} = **16 комбо × 20 = 320 ячеек**.
Извлекаемо: (0,0,0,0)=within-build baseline + 4 OAT-ячейки (один knob≠0) + 11 взаимодействий
(вкл. полный пакет 1,1,1,1). Магнитуда одна на knob (screening — найти движители, магнитуды тюнить в iter2).

Команда: `run_remote.sh --scenario-group ab --planners "EPIBTX(4)" --env-sweep
LORR_PLANNER_MODE=SYNC_STEP --env-sweep MOMENTUM=0,0.5 --env-sweep TERMINAL=0,0.5 --env-sweep
LEADING_ROTATE=0,1 --env-sweep F_STREAK=0,4 --parallel 8 --threads 2 --build-jobs 32`.

## Что мерю
Σ finished по семьям (maze-A/B, room-A/B) + стабильные варианты -1/-2/-3/-4 (эталоны maze шумят ±22%).
Компаньоны: `motion.motion_ratio`↑, `motion.rotation_overhead`↓, `planner.active.planned_wait_share`↓,
`scheduler.reassignment_rate`. Вердикт per-knob: движет вне шума / нет. Плюс — магнитудный свип в iter2.

## РЕЗУЛЬТАТЫ (2 прогона, 2026-07-13) — ВЕРДИКТ: НЕГАТИВ

Сырьё: `bench_results/task53_iter1_antiwait_antispin_20260713/` (screen 320 ячеек + confirm 80).

**Between-run шум установлен:** 3 независимых SYNC-baseline Σ20 = 41901 / 41059 / 40544 →
разброс **3.3%**. Короткие -3 (short-haul) ячейки шумят **±15-20%** между билдами (maze-B-3:
4983→4206→…), эталон room-B **±3-17%**. Любой 1-run эффект < ~3% Σ20 / < ~10% на эталоне = шум.

**Screen (16 комбо):** OAT-дельты все ≤ шума. Кажущийся `mom0.5 +1.9%` Σ20 = целиком шум maze-B-3
(на стабильных maze −0.9%). На 4 eval-эталонах единственный «+на всех» — `f_streak=4` (+4.7% Σ4:
maze-A +2.0/maze-B +1.3/room-A +7.7/room-B +3.7).

**Confirm (f_streak {0,2,4,8}, 2-й замер):** гейн НЕ воспроизвёлся. `f4` на Σ4 refs = **−3.8%**
(room-A +7.7→−1.4, room-B +3.7→−16.6). Магнитуда 2/4/8 — все −2..−4% на refs. «f2 Σ20 +2.5%» =
снова maze-B-3 (+18.7%). → screen'овский «+4.7%» был удачным розыгрышем, при перезамере испарился.

**Механика (companion-метрики):** knobs РЕАЛЬНО срабатывают — на room-A `rot_oh` 0.63→0.53
(lrot1, −16%) / →0.57 (fstk4) / →0.58 (term0.5); motion 36→38%. НО снижение вращения НЕ
конвертируется в устойчивый throughput → узкое место maze/room = **эмерджентная PIBT-congestion
(maze 96-97% wait) и реальный thrash/idle (room reassign 59-67%)**, а НЕ выбор op на HM-ничьих
(op-shape tie-break'и по коду срабатывают только на ничьих, а их мало / они не рулят пробками).

**Что вычёркиваем:** momentum/terminal_facing/leading_rotate/f_streak/gait op-shape knobs на
EPIBTX(4) SYNC maze/room — НЕ дают плюса вне шума (проверено 2 прогона). Все остаются default-off.
terminal_facing показал room+/maze− split, но room-гейн внутри шума → не стоит map-split возни.

**Следующий рычаг (бьёт в РЕАЛЬНОЕ узкое место, не op-shape):** И2 (DHM/congestion: снять
`stuck_random_only`/`dijkstra_random_only`, `congestion_lambda>0` — на maze 96-97% congestion-wait)
и §6 анти-thrash (`reassign_pingpong_guard`, мелкий `switch_margin` — на room 59-67% reassign).

## Негативы (не трогать, задача 53 §7): dist_compress, maze priority-field, stability_bonus, ANF.
