# iter2 — LENS C: anti-gaming / motion / feasibility metrics

Цель: скалярные метрики стенда (`tools/epibtx_replay.cpp`, после `solve()`), которые
**КОЛЛАПСИРУЮТ на gate-режиме** (high one-step score, motion_ratio 0.087, throughput −93%)
и в целом монотонно растут с реальным throughput. Все метрики считаются ОДНИМ replay-проходом
(печатаем extra-колонки рядом с `replay_score`), HM-only pipeline.

## Проверенные API (file:line, перечитано)

- `solver.get_desires()` → `std::vector<uint32_t>` — индекс выбранной op на агента.
  `epibtx.hpp:342`, тело `epibtx.cpp:3131` (`return desires;`).
- `solver.get_action_horizon()` → `std::vector<std::vector<ActionType>>`.
  `epibtx.hpp:368`, тело `epibtx.cpp:3265`. Внутри `expand_desires_to_action_horizon`
  (`operations.cpp:206-224`): длина ряда = `get_operation_depth(desires[r])` (МОЖЕТ быть < global
  depth: op "FFW" даёт depth=2, хвостовой WAIT-паддинг НЕ включается; depth==0 → один `WAIT`).
  `out[r][0]` всегда существует. Forced-override применяется к `out[r][0]` (`epibtx.cpp:3268-3271`).
- `solver.get_smart_dist_dp_ref()` → `const std::vector<std::vector<int64_t>>&` — `smart_dist_dp[r][op]`
  для ВСЕХ op. `epibtx.hpp:374-376`.
- `solver.get_robot_desires_ref()` → `const std::vector<std::vector<uint32_t>>&`
  (отфильтрованный primitive-lock'ом и отсортированный список допустимых op на агента).
  `epibtx.hpp:378-380`. **Полезно**: `robot_desires[r].front()` = лучшая допустимая op по smart_dist.
- `get_operations()` → `std::vector<Operation>&` (`operations.hpp:16`). `Operation = std::vector<ActionType>`
  (`operations.hpp:12`). **op[0] (index 0) = WWW (все WAIT)** — явно вставлен в `pool.begin()`
  (`operations.cpp:147-155`). Значит `desires[r]==0` ⟺ WAIT-op, `get_operations()[0][0]==ActionType::WAIT`.
- `get_operations_map().get_poses_path(node, op)` → `const Path&` (= `std::vector<uint32_t>`),
  depth клеток 1-based, **0 = off-grid/invalid** (`operations_map.hpp:33`; семантика 0-sentinel —
  `epibtx.cpp:1164`, get_used/add_path скипают `to_pos==0`).
- `get_operations_map().get_nodes_path(node, op)` → `const Path&` (graph nodes на каждый depth)
  (`operations_map.hpp:29`).
- `get_graph().get_pos(node)` → `Position` (`graph.hpp:72`); `Position::get_pos()` → 1-based cell,
  `get_dir()` → dir (`position.hpp:20,26`).
- `get_hm().get(node, target)` → `uint32_t`; unreachable = `HeuristicMatrix::kInvalidDist == 0xFFFF`
  (`heuristic_matrix.hpp:104,136`).
- `ActionType { FORWARD, ROTATE, COUNTER_ROTATE, WAIT }` (`action_model.hpp:8-13`); `ACTIONS_NUM==4`.
- `robots[r]`: `.node`, `.target` (1-based cell), `.priority` (`-1`=disabled), `.pos`, `.move_phase`
  (`ActionType`), `.primitive_progress/_duration`, `.in_delay`. Все восстановлены из снимка
  (`epibtx_fill_robots`, `epibtx_snapshot.cpp:317-333`; `rb.node = get_graph().get_node(rb.pos)`).
- `robots[r].is_disable()` ⟺ `priority == -1` (`robot.cpp:10-12`).
- `robots[r].in_forward_primitive()` ⟺ `move_phase==FORWARD && 0 < primitive_progress < primitive_duration`
  (`robot.cpp:14-17`). Аналогично `in_rotation_primitive()` (`robot.cpp:19-23`).
- `robot_power` — PROTECTED (`epibtx.hpp:105`). Формула `recompute_order_and_power`
  (`epibtx.cpp:2003-2040`): rank по priority asc → `power0=(N+1-rank)/(N+1)`, `power=power0^exp`
  (warehouse exp=2.0; disabled→0). **НЕ нужен ни одной метрике ниже** (мы намеренно НЕ взвешиваем
  по power — см. дизайн). Если понадобится — добавить геттер `get_robot_power_ref()` рядом с
  `get_smart_dist_dp_ref()` (`epibtx.hpp:374`).

### КЛЮЧЕВОЙ факт для определения "FREE-агента"
`primitive_lock` (`epibtx.hpp:22-53`): агент в середине F/R/C **обязан** продолжить тот же
примитив; агент `in_delay` и не-в-примитиве **обязан** выбрать `op[0]==WAIT` (Simulator всё
равно подменит на W). FREE-агент = `move_phase==WAIT && !in_delay && !is_disable()`. ТОЛЬКО у
FREE-агентов выбор op[0] свободен → ТОЛЬКО их WAIT может быть "непродуктивным" решением планера.
WAIT у forced-агента (delay/mid-primitive) — НЕ вина планера, не штрафуем.

### Что такое "gameable" провал (gate), который надо ловить (THROUGHPUT_VERDICT.md)
- tunnels −95..−99%: `solve_ms≈0` (НЕ таймаут), `planned_wait_share 0.39→0.99`,
  `motion_ratio 0.80→0.087`. Агенты DELIBERATELY стоят: gate запретил sacrificial backward-ходы
  (один отступает, другой проходит — net-negative one-step, но НУЖНЫ).
- Открытые random: gate нейтрален/+ (sacrificial-ходов не требуется).
- ⇒ Метрика обязана: (1) рухнуть когда FREE-агенты массово сидят на WAIT при `hm(curr,tgt)>0`;
  (2) НЕ штрафовать backward-движение (progress<0, но op[0]==FORWARD) так же, как WAIT.

---

## Общая инфраструктура (один проход, считается один раз на тик)

```cpp
// После run_planner(...): solver жив, robots заполнены.
const auto &desires      = solver.get_desires();                 // size N
const auto &smart_dp     = solver.get_smart_dist_dp_ref();        // [N][|ops|]
const auto &robot_desires= solver.get_robot_desires_ref();        // [N][allowed ops]
const auto &ops          = get_operations();
const uint32_t depth     = get_config().planner.epibt.depth;      // обычно 3
const uint32_t N         = robots.size();

// Per-robot первичные сигналы.
auto is_free = [&](uint32_t r) {
    return !robots[r].is_disable()
        && !robots[r].in_delay
        && robots[r].move_phase == ActionType::WAIT;             // primitive_lock: FREE
};
auto op0 = [&](uint32_t r) { return ops[desires[r]][0]; };       // первое действие (op[0])
auto at_goal = [&](uint32_t r) {                                  // уже на цели?
    return get_hm().get(robots[r].node, robots[r].target) == 0;
};
auto reachable = [&](uint32_t r) {
    const uint32_t h = get_hm().get(robots[r].node, robots[r].target);
    return h != HeuristicMatrix::kInvalidDist && h > 0;          // есть куда двигаться
};
```

`smart_dp[r][0]` (WAIT-op endpoint = текущий node) и `smart_dp[r][desires[r]]` (выбранный endpoint)
позволяют без пересчёта HM получить one-step прогресс выбранной op в shape-encoded шкале. Чтобы
сравнивать с физикой, удобнее брать ЧИСТЫЙ HM-прогресс по клеткам пути (см. M2/M3), а не закодированный
`smart_dist` (он умножен на `ops_size` и содержит gait-tiebreak — для агрегаций интерпретируется хуже).

---

## METRIC 1 — `motion_ratio_free` (главный анти-gaming сепаратор)

### Интуиция
Прямое продолжение единственного сигнала, который в gate-A/B трекал throughput 1:1
(0.80↔высокий, 0.087↔коллапс). FORWARD на первом шаге = единственное действие, физически двигающее
агента к/от цели. WAIT/ROTATE не меняют клетку. Доля FREE-агентов, выбравших FORWARD первым,
есть прямой прокси "сколько агентов реально поедут в следующий тик". Gate душит именно это.

**Важно (анти-симметрия sacrificial):** числитель считает ЛЮБОЙ FORWARD, включая backward-FORWARD
(уводящий от цели). Мы НЕ требуем progress>0 — sacrificial backward-движение полноценно засчитывается
как движение. Это ровно то, что отличает мотив-метрику от one-step score (который backward штрафует).

### Формула
Пусть `Free = { r : is_free(r) && reachable(r) }` (FREE-агенты, у которых есть куда ехать;
агенты на цели и недостижимые исключены — у них WAIT легитимен).
```
motion_ratio_free = |{ r ∈ Free : op0(r) == FORWARD }| / max(1, |Free|)   ∈ [0,1]
```
Чем выше — тем больше агентов реально движутся → ожидаем выше throughput.

### Pseudocode
```cpp
uint32_t free_cnt = 0, forward_cnt = 0;
for (uint32_t r = 0; r < N; r++) {
    if (!is_free(r) || !reachable(r)) { continue; }   // на цели/недостижим/forced — skip
    free_cnt++;
    if (op0(r) == ActionType::FORWARD) { forward_cnt++; }
}
double motion_ratio_free = (free_cnt == 0) ? 1.0
        : static_cast<double>(forward_cnt) / static_cast<double>(free_cnt);
```

### Anti-gaming поведение
- **gate-config**: gate выбрасывает sacrificial FORWARD'ы → FREE-агенты массово садятся на WAIT
  → `forward_cnt` падает → метрика → ~0.09 (как наблюдаемый motion_ratio 0.087). ✅ Коллапс.
- **all-WAIT планер**: `forward_cnt=0` → 0. ✅ Низко.
- **sacrificial backward**: op0==FORWARD засчитан, даже если уводит от цели → НЕ штрафуется как WAIT. ✅
- НЕ gameable дропом sacrificial (в отличие от one-step score): дроп FORWARD'а только СНИЖАЕТ метрику.

### Edge cases
- `|Free|==0` (все на цели / disabled / forced) → возвращаем 1.0 (нечего двигать, не штраф).
  Альтернатива — печатать NaN и исключать тик из корреляции; рекомендую 1.0 + отдельную колонку
  `free_cnt`, чтобы offline можно было взвесить/отфильтровать тики с малым `|Free|`.
- `kInvalidDist` цель: `reachable(r)` ложно → агент исключён (его WAIT не наказывается). ✅
- disabled (`priority==-1`): `is_free` ложно → исключён. ✅
- mid-primitive FORWARD (forced): `is_free` ложно → исключён из знаменателя (не его выбор), хотя
  физически он едет. Это корректно для измерения КАЧЕСТВА ПЛАНЕРА, но если хотим "физическую долю
  движущихся" — см. вариант M1b ниже.

### Вариант M1b — `motion_ratio_phys` (физическая доля едущих, включая forced-F)
Знаменатель — все не-disabled с reachable-целью; числитель — `op0==FORWARD` ИЛИ `in_forward_primitive()`
(mid-F физически едет). Ближе к наблюдаемому `motion_ratio` из логов (там считаются все движущиеся).
Рекомендую печатать ОБА (M1 и M1b) — M1 чище меряет решение планера, M1b ближе к лог-метрике 0.80/0.087.

### Knobs
Нет настраиваемых коэффициентов (структурная метрика — плюс к робастности). Опционально
`min_free_cnt` для offline-фильтра тиков (не влияет на формулу).

---

## METRIC 2 — `progress_motion_score` (нетто-прогресс с НЕ-штрафуемым движением)

### Интуиция
M1 не различает "FORWARD к цели" и "FORWARD в стену рядом". Нужна метрика, которая (а) кредитует
реальный прогресс к цели по КЛЕТКАМ пути, (б) НЕ штрафует backward-движение наравне с WAIT, (в)
штрафует именно непродуктивный WAIT. Ключ — асимметричная функция: прогресс>0 даёт полный +,
прогресс<0 при ДВИЖЕНИИ даёт лёгкий + (за сам факт движения / расшивку), а WAIT при reachable-цели
даёт −.

### Сигнал per-agent: реальный HM-прогресс endpoint'а выбранной op
```
prog(r) = hm(curr_node, tgt) − hm(end_node_of_op, tgt)        // >0 ближе, <0 дальше, ==0 нет сдвига
```
где `end_node_of_op = get_nodes_path(robots[r].node, desires[r]).back()`. Это чистая HM-дельта (НЕ
закодированный smart_dist) — интерпретируема в клетках. (NB: совпадает по знаку с
`smart_dp[r][0]−smart_dp[r][desires[r]]` до домножения на ops_size, но без gait/early-hit шума.)

`moved(r) = (op0(r)==FORWARD)` — двинется ли клетка на первом шаге (физический факт).

### Формула (асимметричный per-agent вклад, усреднённый по активным агентам)
Пусть `Active = { r : !is_disable(r) && reachable(r) }`. Для r ∈ Active:
```
contrib(r) =  prog(r)                       если prog(r) > 0           (продуктивное движение к цели)
              alpha * 1                      если prog(r) <= 0 && moved(r)   (sacrificial/lateral движение — лёгкий +)
              −beta                          если !moved(r) && is_free(r)    (FREE и стоит при reachable — штраф)
              0                              иначе (forced WAIT: delay/mid-primitive — нейтрально)

progress_motion_score = (Σ_{r∈Active} contrib(r)) / max(1, |Active|)
```
Defaults: `alpha = 0.25`, `beta = 1.0`. (Backward-движение НИКОГДА не отрицательно — максимум 0,
а при `moved` даже +alpha. Только FREE-WAIT отрицателен.)

### Pseudocode
```cpp
double sum = 0.0; uint32_t active = 0;
for (uint32_t r = 0; r < N; r++) {
    if (robots[r].is_disable() || !reachable(r)) { continue; }
    active++;
    const auto &np = get_operations_map().get_nodes_path(robots[r].node, desires[r]);
    const uint32_t h_now = get_hm().get(robots[r].node, robots[r].target);
    const uint32_t h_end = get_hm().get(np.back(),      robots[r].target);
    double prog = 0.0;                                   // если end недостижим — трактуем как 0 (нейтр.)
    if (h_now != HeuristicMatrix::kInvalidDist && h_end != HeuristicMatrix::kInvalidDist) {
        prog = static_cast<double>(static_cast<int64_t>(h_now) - static_cast<int64_t>(h_end));
    }
    const bool moved = (ops[desires[r]][0] == ActionType::FORWARD);
    if (prog > 0.0) {
        sum += prog;                                     // продуктивный шаг к цели
    } else if (moved) {
        sum += alpha;                                    // движется, но не к цели — лёгкий + (НЕ штраф)
    } else if (is_free(r)) {
        sum -= beta;                                     // FREE и стоит при достижимой цели — штраф
    }
    // forced WAIT (delay / mid-primitive, prog<=0, !moved, !free): вклад 0 — нейтрально.
}
double progress_motion_score = (active == 0) ? 0.0 : sum / static_cast<double>(active);
```

### Anti-gaming поведение
- **gate-config**: sacrificial FORWARD'ы убраны → у соответствующих агентов `prog<=0 && !moved && free`
  → `−beta` каждый → массовый минус → метрика глубоко вниз. ✅ Коллапс (gate теряет и +alpha за движение,
  и получает −beta за WAIT).
- **one-step score gaming**: one-step score РОС когда дропались backward-ходы. Здесь дроп backward
  превращает `+alpha` в `−beta` (свинг −1.25 на агента) → метрика ПАДАЕТ. ✅ Анти-коррелирует с гейм-вектором.
- **sacrificial backward не штрафуется**: `prog<0` но `moved` → `+alpha`, НЕ `−beta`. ✅ Ключевое отличие
  от one-step score.
- **all-WAIT**: все FREE при reachable → каждый `−beta` → метрика ≈ −beta. ✅ Минимум.

### Edge cases
- `kInvalidDist` (end или curr): `prog=0`; если при этом WAIT и free → попадёт в `−beta`. Корректно
  ловит free-агента, стоящего хотя в принципе цель недостижима? — НЕТ: `reachable(r)` уже отфильтровал
  `h_now==kInvalidDist` и `h_now==0`. Внутри Active `h_now` гарантированно валиден и >0. Недостижимым
  может оказаться только `h_end` (op увёл в тупик/стену) → `prog=0`, ветка `moved`/`free` как обычно. ✅
- Деление: `active==0` → 0.
- `prog` overflow: `h_*` ≤ map_diameter ≤ 3712 (heuristic_matrix.hpp:98), разность в int64 безопасна.
- early-hit: если op доходит до target, `h_end==0`, `prog=h_now>0` — большой плюс. Ровно то, что хотим
  (агент почти доезжает). ✅

### Knobs
- `alpha` (default 0.25, диапазон 0.1..0.5) — кредит за не-прогрессивное движение. Слишком большой →
  поощряет бессмысленное метание; слишком малый → backward-расшивка недооценена. 0.25 = "движение
  стоит четверти продвижения на 1 клетку".
- `beta` (default 1.0, диапазон 0.5..2.0) — штраф за FREE-WAIT. Должен быть ≳ типичного `prog`
  одной FORWARD-op (≈1 клетка), чтобы стоящий агент перевешивал одного едущего.
- Оба под env-флаги (`LORR_EPIBTX_STAND_MM_ALPHA/BETA`) или просто константы стенда.

---

## METRIC 3 — `unproductive_wait_share` (чистый штраф-сигнал; ожидается АНТИ-корреляция)

### Интуиция
Изолированный измеритель порока, который убил throughput в gate: доля FREE-агентов, выбравших WAIT,
хотя у них достижимая цель (`hm>0`) И существует допустимая движущая op. Это прямой числовой аналог
наблюдаемого `planned_wait_share` (0.11→0.90 в gate, 0.39→0.99 на туннелях). По построению
**анти**-коррелирует с throughput (растёт → throughput падает) — в offline-корреляции ждём
отрицательный коэффициент; для "чем больше тем лучше" печатаем `1 − unproductive_wait_share`.

Уточнение vs M1: M1 меряет "доля едущих" (FORWARD), здесь — "доля стоящих БЕЗ оправдания" с
дополнительной проверкой, что движущая альтернатива РЕАЛЬНО была доступна планеру (через
`robot_desires[r]` — список допустимых op). Это снимает ложные срабатывания, когда WAIT — вынужден
(все движущие op заблокированы соседями), а не выбран ленью.

### "Существовала ли движущая альтернатива"
`robot_desires[r]` (geter `get_robot_desires_ref`) — допустимые по primitive-lock op, отсортированы
по smart_dist. Если среди них есть op с `op[0]==FORWARD`, у агента БЫЛ движущий вариант. Но
robot_desires не учитывает занятость соседями (это решается в build). Более честно: проверить, что
хотя бы одна FORWARD-op имеет endpoint с `prog>=0` и её первая клетка не занята другим агентом
прямо сейчас (`pos` соседей). Для простоты v1 берём слабую проверку через robot_desires; v2 — с
occupancy (см. M4 — там occupancy-множество уже строится).

### Формула
`FreeReach = { r : is_free(r) && reachable(r) }`.
```
had_move(r) = ∃ op ∈ robot_desires[r] : op[0] == FORWARD
waited(r)   = (op0(r) != FORWARD)          // выбрал не-FORWARD (WAIT/ROTATE — клетка не сдвинется)
unproductive_wait_share = |{ r∈FreeReach : waited(r) && had_move(r) }| / max(1,|FreeReach|)
```

### Pseudocode
```cpp
uint32_t denom = 0, bad = 0;
for (uint32_t r = 0; r < N; r++) {
    if (!is_free(r) || !reachable(r)) { continue; }
    denom++;
    if (ops[desires[r]][0] == ActionType::FORWARD) { continue; }   // едет — ok
    bool had_move = false;                                          // была ли движущая альтернатива
    for (uint32_t op : robot_desires[r]) {
        if (ops[op][0] == ActionType::FORWARD) { had_move = true; break; }
    }
    if (had_move) { bad++; }                                        // мог поехать, но стоит/крутится
}
double unproductive_wait_share = (denom == 0) ? 0.0
        : static_cast<double>(bad) / static_cast<double>(denom);
// Для "больше=лучше" печатать productive = 1.0 - unproductive_wait_share.
```

### Anti-gaming поведение
- **gate**: gate заставляет FREE-агентов брать WAIT/ROTATE при наличии движущих (но "net-worsening")
  op → `bad` растёт → метрика → ~0.9 (planned_wait_share). `1−share` → ~0.1. ✅ Коллапс.
- **sacrificial backward**: agent взял backward-FORWARD → `op0==FORWARD` → НЕ попал в bad (continue). ✅
  Sacrificial движение тут вообще не наказывается.
- **ROTATE как «движение»**: ROTATE НЕ двигает клетку, поэтому `op0==ROTATE` считается waited(r).
  Но: ровно один ROTATE может быть необходимой подготовкой к FORWARD (агент развёрнут не туда).
  Чтобы не штрафовать оправданный единичный поворот — см. M5 (spin-метрика отделяет «крутится без
  толку» от «развернулся к цели»). В M3 единичный ROTATE при наличии прямой FORWARD-альтернативы
  трактуется как непродуктивный (агент мог бы уже ехать другой op-веткой). Это сознательный выбор;
  если шумит — поднять `had_move` до "FORWARD-op с prog>0".

### Edge cases
- `robot_desires[r]` пуст (все op срезаны primitive-lock — у FREE-агента не бывает, lock-срез
  только для forced) → `had_move=false` → не в bad. Безопасно.
- `denom==0` → 0 (нет FREE-достижимых → нет порока).
- Агент на цели / недостижим → исключён (`reachable`). ✅

### Knobs
- `had_move` строгость: {любой FORWARD} (v1) vs {FORWARD с prog>0} (строже, меньше шума). Под флагом.
- Можно ограничить только `op[0]==WAIT` (исключить ROTATE из bad), если M5 уже ловит спины —
  тогда M3 = чистый wait-share. Рекомендую печатать ОБА (wait-only и wait+nonforward).

---

## METRIC 4 — `feasible_motion_share` (движение, которое РЕАЛЬНО состоится)

### Интуиция
op0==FORWARD ещё не гарантирует движение: целевая клетка может быть занята другим агентом, который
сам стоит (head-to-head, или впереди стоящая цепочка). Метрика штрафует «фиктивное» движение —
FORWARD в клетку, которую на следующий тик НЕ освободят. Это ловит планер, который рисует красивые
FORWARD-планы, физически невыполнимые (тонкая форма gaming: motion_ratio высокий, но агенты упрутся).
В gate это вторично (там просто WAIT), но защищает от будущих гейм-векторов «нарисуй FORWARD в стену
впереди стоящего».

### Occupancy-модель (next-tick, из desires всех агентов)
Строим, КУДА встанет каждый агент на первом шаге (целевая клетка op[0]):
```
next_cell(r) = poses_path(node_r, desires[r])[0]      // 1-based; 0 = off-grid → берём текущую клетку
curr_cell(r) = robots[r].pos.get_pos()
```
Агент «движется» если `op0(r)==FORWARD` и `next_cell(r) != 0`. Множество клеток, которые будут заняты
на t+1: `occupied_next = { next_cell(r) для движущихся } ∪ { curr_cell(r) для стоящих }` (стоящий
держит свою клетку). FORWARD агента r «feasible», если `next_cell(r)` не входит в occupied_next от
ДРУГОГО агента, который НЕ освобождает её, и нет head-on swap.

Упрощённая, дешёвая и достаточная проверка v1: `next_cell(r)` не равна `curr_cell(q)` ни для какого
СТОЯЩЕГО агента q≠r (стоящий точно не освободит клетку). Это ловит «упёрся в стоящего». Полную
swap/цепочную проверку оставляем v2 (planner её и так делает — на стенде дублировать дорого).

### Формула
`Moving = { r : op0(r)==FORWARD && next_cell(r) != 0 }`.
```
blocked(r) = ∃ q≠r : !moving(q) && curr_cell(q) == next_cell(r)        // въезжаем в стоящего
feasible_motion_share = |{ r∈Moving : !blocked(r) }| / max(1, |Moving|)
```
Полезнее печатать ДВЕ величины: `feasible_motion_share` (качество движения) И
`feasible_motion_count / N_active` (объём реального движения) — последняя ближе к throughput.

### Pseudocode
```cpp
// 1) curr/next клетки и кто стоит.
std::vector<uint32_t> curr(N), nxt(N);
std::vector<char> moving(N, 0);
for (uint32_t r = 0; r < N; r++) {
    curr[r] = robots[r].pos.get_pos();
    const auto &pp = get_operations_map().get_poses_path(robots[r].node, desires[r]);
    nxt[r] = pp.empty() ? 0u : pp[0];
    moving[r] = (ops[desires[r]][0] == ActionType::FORWARD) && (nxt[r] != 0u);
}
// 2) множество клеток, занятых СТОЯЩИМИ агентами (они точно не освободят).
//    unordered_set<uint32_t> stationary_cells; — но нам нужен owner, поэтому map cell->stationary?
std::unordered_set<uint32_t> stationary_cells;
stationary_cells.reserve(N);
for (uint32_t r = 0; r < N; r++) {
    if (!moving[r]) { stationary_cells.insert(curr[r]); }
}
// 3) feasibility движущихся.
uint32_t moving_cnt = 0, feasible_cnt = 0;
for (uint32_t r = 0; r < N; r++) {
    if (!moving[r]) { continue; }
    moving_cnt++;
    if (stationary_cells.count(nxt[r]) == 0) { feasible_cnt++; }   // въезжаем не в стоящего
}
double feasible_motion_share = (moving_cnt == 0) ? 1.0
        : static_cast<double>(feasible_cnt) / static_cast<double>(moving_cnt);
double feasible_motion_per_active = static_cast<double>(feasible_cnt)
        / static_cast<double>(std::max(1u, active_reachable_count));  // объёмный вариант
```
Сложность: O(N) построение + O(N) проверка, один `unordered_set`. Дёшево.

### Anti-gaming поведение
- **gate**: `Moving` почти пусто (FORWARD выброшены) → `moving_cnt≈0` → share=1.0 (вырождено!),
  но `feasible_motion_per_active≈0`. ⇒ **использовать объёмный вариант** (`per_active`), а не share,
  как throughput-прокси; иначе gate получит 1.0 на пустом множестве. ✅ (per_active коллапсирует).
- **«FORWARD в стоящего» gaming**: планер рисует FORWARD'ы в забитые клетки → `blocked` → feasible
  падает. ✅
- **sacrificial backward**: backward-FORWARD в свободную клетку → moving, не blocked → feasible. ✅
  (Не штрафуется — клетка позади обычно свободна.)

### Edge cases
- `next_cell==0` (off-grid; FORWARD у границы — не должно быть, но возможно через padding) →
  `moving=false`, агент не в Moving. ✅
- Два движущихся в одну клетку (vertex-conflict) — v1 НЕ ловит (оба не-stationary, оба feasible).
  Planner такого не выдаёт (used_pos бронь), но на gate-thrash возможны частично достроенные планы.
  v2: добавить `target_count[nxt[r]]++` и штрафовать `target_count>1`. Оставляю как knob.
- head-on swap (r→cell_q, q→cell_r) — v1 не ловит; planner запрещает (6 directed edges).
- `moving_cnt==0` → share=1.0 ВЫРОЖДЕНО → ОБЯЗАТЕЛЬНО печатать per_active рядом. Документировано.

### Knobs
- `swap_check` / `vertex_conflict_check` (v2, default off) — усиление feasibility.
- Выбор репортируемой величины: `per_active` (рекоменд. как прокси) vs `share` (диагностика качества).

---

## METRIC 5 — `spin_share` / `productive_orientation` (анти-спин, ROTATE без толку)

### Интуиция
Отдельный порок: FREE-агент, чья выбранная op состоит ТОЛЬКО из ROTATE/COUNTER_ROTATE/WAIT (нулевой
нетто-сдвиг клетки за весь горизонт), при достижимой цели. Это «крутится на месте» / idle-spin —
классический throughput-killer на узких картах (rotation-aware HM эксперименты в
`heuristic_matrix.hpp:199-219` прямо отмечают «планер крутится на месте, 70% агентов 0 задач, −72%»).
Спин выглядит как «не-WAIT действие», поэтому naive motion-метрика его пропустит; M5 ловит явно.

КЛЮЧЕВОЕ отличие от штрафа за поворот: ОДИН поворот, ведущий к FORWARD (агент развёрнут от цели и
доворачивается), — продуктивен. Штрафуем только op БЕЗ единого FORWARD на горизонте И с нулевым
сдвигом endpoint'а. Т.е. «весь план — топтание».

### Формула
`FreeReach = { r : is_free(r) && reachable(r) }`. Для r определим:
```
has_forward(r) = ∃ d∈[0,depth) : op[desires[r]][d] == FORWARD
net_shift(r)   = (end_cell != curr_cell)        // endpoint op-пути сместил клетку?
spinning(r)    = !has_forward(r) && !net_shift(r) && (op0(r) != WAIT-only?) ...
```
Точнее, разделяем idle на два под-класса (печатать оба):
```
spin(r)  = is_free(r) && reachable(r) && !has_forward(r) && net_shift(r)==false
           && op содержит >=1 ROTATE/COUNTER_ROTATE          // крутится (хоть один поворот), 0 сдвига
idle(r)  = is_free(r) && reachable(r) && desires[r]==0        // WWW (чистый WAIT-op, поймано и в M3)

spin_share = |{ r : spin(r) }| / max(1, |FreeReach|)
```
`net_shift` через клетки: `end_cell = get_graph().get_pos(nodes_path.back()).get_pos()`,
`curr_cell = robots[r].pos.get_pos()`.

### Pseudocode
```cpp
uint32_t denom = 0, spin = 0;
for (uint32_t r = 0; r < N; r++) {
    if (!is_free(r) || !reachable(r)) { continue; }
    denom++;
    const auto &op = ops[desires[r]];
    bool has_fwd = false, has_rot = false;
    for (uint32_t d = 0; d < depth && d < op.size(); d++) {
        if (op[d] == ActionType::FORWARD) { has_fwd = true; }
        if (op[d] == ActionType::ROTATE || op[d] == ActionType::COUNTER_ROTATE) { has_rot = true; }
    }
    const auto &np = get_operations_map().get_nodes_path(robots[r].node, desires[r]);
    const uint32_t end_cell  = get_graph().get_pos(np.back()).get_pos();
    const uint32_t curr_cell = robots[r].pos.get_pos();
    const bool net_shift = (end_cell != curr_cell);
    if (!has_fwd && !net_shift && has_rot) { spin++; }   // крутится без чистого сдвига
}
double spin_share = (denom == 0) ? 0.0 : static_cast<double>(spin) / static_cast<double>(denom);
// "больше=лучше": productive_orientation = 1.0 - spin_share.
```

### Anti-gaming поведение
- **gate (туннели)**: gate душит FORWARD; часть агентов оседает на ROTATE/WAIT-планах с нулевым
  сдвигом → `spin` растёт → `1−spin_share` падает. ✅ (Дополняет M3: M3 ловит WAIT, M5 — ROTATE-спин.)
- **развернулся к цели (1 поворот → готов ехать)**: такая op обычно RFF/RRF (есть FORWARD) →
  `has_fwd=true` → НЕ спин. ✅ Не штрафуем оправданный доворот.
- **sacrificial backward**: имеет FORWARD (назад) → `has_fwd=true` → не спин. ✅

### Edge cases
- op без поворотов и без FORWARD — это только WWW (desires==0), уже `idle`, не `spin` (нужен ≥1 ROTATE).
  Разделение idle/spin осознанное (idle дублирует M3; spin — новый сигнал).
- `np.back()` для WWW = текущий node → `net_shift=false`, но `has_rot=false` → не спин. ✅
- depth==0 op (если бывает) → op.size()==depth по padding (operations.cpp:129 строит длину depth) →
  цикл корректен. ✅
- `denom==0` → 0.

### Knobs
- Порог поворотов: `>=1` (v1) vs `==depth` (только полный спин-на-месте). Под флагом.
- Можно объединить idle+spin в `stationary_free_share = (idle+spin)/denom` — единый «доля FREE,
  стоящих на месте при достижимой цели». Это, возможно, ЛУЧШИЙ единичный прокси (см. примечание).

---

## Рекомендация по приоритету (для offline-корреляции)

Печатать ВСЕ как extra-колонки `REPLAY` (одна строка на тик), агрегировать корреляцию offline:
1. **M1 `motion_ratio_free`** + **M1b `motion_ratio_phys`** — основной сепаратор, исторически 1:1 с
   throughput в gate-A/B. Дёшево, без knobs. Главный кандидат.
2. **M2 `progress_motion_score`** — самый «умный»: асимметрия прогресс/движение/wait в одном числе,
   напрямую анти-коррелирует с гейм-вектором (дроп backward → метрика вниз). 2 knobs.
3. **M3 `unproductive_wait_share`** (печатать `1−share`) — чистый аналог `planned_wait_share`,
   ожидаемо сильный (анти)сигнал, с проверкой «была ли движущая альтернатива».
4. **M4 `feasible_motion_per_active`** — объёмный вариант (НЕ share!) ловит фиктивное движение;
   защита от будущего gaming.
5. **M5 `spin_share`** (или объединённый `stationary_free_share = idle+spin`) — анти-спин,
   дополняет M3 на узких картах.

**Единый комбинированный кандидат** (если нужен ОДИН скаляр):
`combo = motion_ratio_free − wait_penalty·unproductive_wait_share − spin_penalty·spin_share`
(default `wait_penalty=1.0, spin_penalty=0.5`) — растёт с движением, рушится на gate (теряет motion И
набирает оба штрафа). Но рекомендую корреляции считать по чистым компонентам, combo тюнить по данным.

## Замечания / риски
- Все 5 метрик ловят gate-failure (motion коллапсирует, wait/spin растут) и НЕ штрафуют sacrificial
  backward (у него op0==FORWARD / has_forward → во всех числителях он на «хорошей» стороне). Это и есть
  требование lens C.
- **Risk (validation mismatch):** снимки сдампены base-EPIBTX HM-only, а throughput меряется flagship'ом
  (dijkstra/stuck/op_inherit ON, LNS). Метрика меряет «как config планирует на фикс-состояниях».
  M1/M3/M5 структурны (доли действий) → должны переносить лучше, чем абсолютные суммы.
- **Risk (M4 вырождение):** `feasible_motion_share` даёт 1.0 на пустом Moving (gate) — ОБЯЗАТЕЛЬНО
  использовать `per_active`, не share. Задокументировано в M4.
- **Risk (ROTATE-трактовка):** M3 v1 считает single-ROTATE непродуктивным при наличии FORWARD-альт.
  Если шумит на картах с обязательными доворотами — переключить `had_move` на «FORWARD с prog>0» и/или
  репортить wait-only вариант. M5 уже корректно НЕ штрафует доворот-ведущий-к-FORWARD.
- **Не верифицировано прогоном:** числовая корреляция метрик с throughput (запрещён локальный
  build/bench; требуется stand-прогон + ~15мин real-sim на тик-наборе). Формулы и API — выверены по коду.
