# iter3 — LENS A: AGENT WEIGHTING (`robot_power` in `update_score`)

Цель: переосмыслить per-agent вес `robot_power[r]`, на который LNS умножает one-step HM-прогресс
в `cur_score`. Каждая идея — под env-флагом, **default OFF → байт-в-байт текущий flagship**.
Тест: real-sim EPIBTX_LNS throughput на tunel+dense, 10000 тиков.

Все API ниже **прочитаны в коде** (file:line). Где утверждаю поведение — открыл тело функции.

---

## ВЕРИФИЦИРОВАННАЯ МЕХАНИКА (код — источник истины)

### Как `robot_power` входит в objective
- `EPIBTX::update_score(r, desired, sign)` — **epibtx.cpp:1137-1140**:
  ```cpp
  const int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);
  cur_score += sign * diff * robot_power[r];
  ```
  `get_smart_dist(r,x) == smart_dist_dp[r][x]` (epibtx.cpp:1122-1124). `op 0 = WAIT` (endpoint =
  текущий node — подтверждено `operations.cpp:149-154`: all-WAIT op вставлен в `pool.begin()`).
  Значит `diff` = насколько выбранный op приближает endpoint к цели по HM-шкале (со знаком;
  sacrificial backward → diff<0). `robot_power[r]` ∈ `std::vector<double>` (epibtx.hpp:105).
- LNS (`EPIBTX_LNS::consider`, epibtx_lns.cpp:50-55) принимает ход только если `cur_score` не
  падает → hill-climb на `Σ_r diff_r · robot_power[r]`. **Вес `robot_power[r]` — это буквально
  то, насколько LNS «дорожит» прогрессом агента r.**

### Где `robot_power` вычисляется (ЕДИНСТВЕННАЯ точка для EPIBTX/EPIBTX_LNS)
- `EPIBTX::recompute_order_and_power()` — **epibtx.cpp:2029-2103**:
  1. `order` = индексы, сортированы по `robots[r].priority` ASC (строки 2032-2034).
  2. `weight[order[i]] = i` → rank в очереди приоритета (строки 2036-2040).
  3. `power0 = (max_weight − weight[r]) / max_weight`, `max_weight = N+1` → `power0 ∈ (0,1]`
     (строка 2045). Топ-приоритетный → ~1.0, хвост → ~1/(N+1).
  4. `is_disable()` → `power = 0` (строки 2046-2048).
  5. **map-gated exponent** (строки 2056-2064): `power = power0^exp`, где
     `exp = robot_power_exponent` (default **3.0**, config.hpp:1481) ТОЛЬКО на
     `{SIMPLE, RANDOM, ROOM, MAZE}`, иначе fallback `exp=2.0`. `exp==2.0` берёт точную ветку
     `power*power` (НЕ `std::pow`) ради бит-в-бит flagship.
  6. **`order` ПЕРЕ-сортируется по `robot_power` DESC** (строки 2068-2070):
     `std::tie(robot_power[lhs], lhs) > std::tie(robot_power[rhs], rhs)`.
- Вызывается из `init_used_pos_edge_and_order` (epibtx.cpp:2189, cold-start ctor path) И **напрямую
  в `clear()`** (epibtx.cpp:2657, reuse path между boundary). Оба — для EPIBTX и EPIBTX_LNS.

### ⚠ КРИТИЧНО: `robot_power` имеет ДВОЙНУЮ роль
1. **Objective weight** в `update_score` (что LNS максимизирует).
2. **Build/LNS visit order** — `order` сортируется по `robot_power` desc (epibtx.cpp:2068-2070),
   а `EPIBTX_LNS::solve` итерирует `order` (epibtx_lns.cpp:179, 204 shuffle — но базовый greedy
   seed `EPIBTX::solve` строит по `order`). Менять значения power → менять и порядок обработки.

   **Следствие для дизайна:** если хочу менять ТОЛЬКО objective-вес (не порядок), нужно держать
   монотонность power по приоритету ИЛИ выносить новый вес в отдельный множитель, применяемый
   в `update_score`, а не в `robot_power`. Ниже для каждой идеи явно указываю, трогает ли она
   `order`. Идеи D и E (отдельный множитель в `update_score`) изолируют objective от order —
   это контр-эксперимент к «вес vs порядок».

### Что доступно per-agent (прочитано)
- `robots[r]`: `.node` (graph node), `.target` (1-based cell; 0 = нет задачи), `.priority`
  (−1 disabled), `.is_disable()` (robot.cpp:10-12: `priority == -1`), `.move_phase`, `.in_delay`
  (robot.hpp:12-48).
- `get_hm().get(robots[r].node, target) → uint32_t` (heuristic_matrix.hpp:136); unreachable →
  `kInvalidDist == 65535` (heuristic_matrix.hpp:104). **Паттерн уже используется** на
  epibtx.cpp:3130 (`get_hm().get(robots[r].node, target)`). O(1) lookup.
- `get_graph().get_to_node(node, action)` (graph.hpp:78), `get_pos(node)→Position` (graph.hpp:72).
- `get_map_type() → MapType&` (info.hpp:340); enum: RANDOM, CITY, GAME, WAREHOUSE, SIMPLE, ROOM,
  MAZE, IRON_HARVEST (info.hpp:9-19).
- Внутри `recompute_order_and_power` доступны free-функции `get_hm()/get_graph()/get_map_type()/
  get_config()` (info.hpp/graph.hpp/heuristic_matrix.hpp включены, epibtx.cpp:4-15).

### ⚠ Что НЕ доступно в `recompute_order_and_power`
- `used_pos` / `used_edge` — ещё НЕ заполнены: в cold-start path fill идёт ПОСЛЕ recompute
  (epibtx.cpp:2195-2198); в reuse path `cleanup_used_via_prev_paths` их обнулил перед recompute
  (epibtx.cpp:2655-2657). → **congestion-вес по reservation-таблицам тут невозможен.**
- `pos_to_robot_` — заполняется в `init_smart_dist_dp` (вызывается ПОСЛЕ recompute,
  epibtx.cpp:2660). → тоже недоступен.
- **Доступный congestion-сигнал:** O(N) bin всех `robots[*].node→cell` в локальную плотность,
  посчитанный В САМОМ `recompute_order_and_power` из позиций (идея C). Чисто из `robots[*]`.

### Классификация тестовых карт (прочитано: `infer_map_type_from_map_basename`,
### shared_env_bridge.cpp:125; группы — benchmark.py)
- **tunel** = `tunnel-*` → name содержит "tunnel" → **MapType::SIMPLE** (bridge:147-149).
- **dense** = `maze-A/B + room-A/B + rand-A/B/C/D` (benchmark.py:809-818) →
  **MapType::{MAZE, ROOM, RANDOM}**.
- ⇒ Весь тестовый набор попадает в map-gate `{SIMPLE,RANDOM,ROOM,MAZE}`, на котором уже
  активен `robot_power_exponent=3.0`. WAREHOUSE/CITY/GAME/IRON_HARVEST (fulfill/eval) — вне гейта.
  **Дизайн-правило:** новые веса гейтить тем же `power_exp_target`-предикатом (применять на тест-
  семействах, no-op на warehouse/eval) — защищает submission-карты и совпадает с прецедентом.

### Прошлые итерации (чтобы не повторяться)
- iter1 `base-quality.md:190-191`: «Ordering/power tweaks (order weighting, exponent) already
  heavily explored (robot_power_exponent map-gated; STUCK_TIEBREAK; HIGH_PRI_PREPASS)». — Т.е.
  **скалярный exponent уже свипнут**; НОВОЕ здесь — НЕ-приоритетные веса (distance, near-goal,
  congestion) и разрыв двойной роли power↔order.
- iter2 `ideas_goalprox.md` — это OFFLINE метрики в replay-стенде (scoring всего решения ПОСЛЕ
  solve), НЕ реформа online `cur_score`. Моя линза трогает именно online-вес, по которому LNS
  hill-climb'ит в real-sim. Не пересекается.

---

## ИДЕЯ A — `uniform_power` (убрать взвешивание: все веса = 1)

### Мотивация (от того, что меняет в LNS на tunel/dense)
Текущий `power0^3` придавливает хвост очереди почти к нулю (агент ранга N/2 на флоте 200:
`power0≈0.5`, `^3≈0.125`; ранг 0.9N: `power0≈0.1`, `^3≈0.001`). Значит LNS почти не ценит
прогресс низкоприоритетных агентов → их sacrificial/convoy-ходы, которые в туннеле РАЗБЛОКИРУЮТ
поток, в objective «весят ~0», и hill-climb их охотно жертвует ради микро-прогресса одного
near-goal топ-агента. На однополосном туннеле throughput определяется тем, движется ли ВСЯ
колонна, а не один лидер. **Uniform вес = каждый продвинувшийся агент стоит одинаково** → LNS
ценит «сколько агентов суммарно сделали шаг к цели», что ближе к throughput=arrivals.
Это самый чистый контр-эксперимент к гипотезе «priority-вес crude».

### Что меняется в objective
`robot_power[r] = (is_disable ? 0 : 1.0)`. diff остаётся HM-прогрессом → `cur_score = Σ_r diff_r`
(непривилегированная сумма прогресса флота).

### Где (точка вставки)
`recompute_order_and_power`, epibtx.cpp:2044-2066 (тело цикла по r). Гейт default-off.
⚠ Трогает **order**: при uniform power вторичная сортировка (epibtx.cpp:2068-2070) станет
сортом по `lhs` (индекс) — порядок обработки = по индексу агента. Чтобы НЕ потерять разумный
build-order, при uniform сохранять order по priority asc (не пере-сортировывать по power).

### Pseudocode (C++, только верифицированные API)
```cpp
// после строки 2044 (внутри for r), ВМЕСТО строк 2045-2065 при флаге:
static const bool uniform_power = parse_bool_env("LORR_EPIBTX_OBJ_UNIFORM_POWER", false);
const bool weight_target =  // тот же предикат, что power_exp_target (epibtx.cpp:2058-2060)
        power_mt == MapType::SIMPLE || power_mt == MapType::RANDOM ||
        power_mt == MapType::ROOM   || power_mt == MapType::MAZE;
double power;
if (uniform_power && weight_target) {
    power = robots[r].is_disable() ? 0.0 : 1.0;
} else {
    power = (max_weight - weight[r]) * 1.0 / max_weight;
    if (robots[r].is_disable()) { power = 0.0; }
    double power_exp = get_config().planner.epibtx.robot_power_exponent;
    if (!weight_target) { power_exp = 2.0; }
    power = (power_exp == 2.0) ? power * power : std::pow(power, power_exp);
}
robot_power[r] = power;
// при uniform_power && weight_target: НЕ выполнять пере-сортировку order по power
// (epibtx.cpp:2068-2070) — оставить order по priority asc (он уже так отсортирован
// на строках 2032-2034); обернуть тот sort в `if (!(uniform_power && weight_target))`.
```
Default OFF → ветка не берётся, power = `power0^exp`, order пере-сортируется → **байт-в-байт**.

### Почему рост этого → throughput
LNS перестаёт «бросать» прогресс хвоста очереди. На туннеле колонна из 20 агентов: каждый шаг
любого из них в сторону выхода теперь равноценно поднимает score → hill-climb выбирает конфигурацию
«вся колонна сместилась на клетку», а не «лидер +1, остальные ждут». Больше движущихся агентов/тик
= больше arrivals.

### Как может ОБРАТНО ВЫСТРЕЛИТЬ (risk)
- На **dense (RANDOM)** топ-приоритет-вес помогает протолкнуть near-goal агента сквозь толпу
  (он завершит и освободит цель). Uniform может «размазать» бюджет: 10 далёких агентов
  продвинулись на 1, а 1 near-goal застрял → arrivals ПАДАЮТ (near-goal завершения дороже для
  throughput, чем far-goal микро-шаги). Это ровно то, ради чего exp=3.0 и ставили (config.hpp:
  «резче выделяет топ near-goal → throughput на dense»). Контрмера: тестировать раздельно по
  семьям; если dense регрессирует, а tunel растёт — гейтить uniform на SIMPLE-only паттерном
  `*_SIMPLE_ONLY` (как `*_RANDOM_ONLY`, см. CLAUDE.md).
- Геймится ли как старый score-gate? **Нет**: gate замораживал флот (90% WAIT), а uniform
  по-прежнему награждает diff>0 (движение к цели) и штрафует diff<0 одинаково → all-WAIT даёт
  diff=0 → score=0 (не максимум). Sacrificial по-прежнему net-выгоден, если разблокирует ≥1
  соседа (теперь ВЕС соседа = 1, не ~0 → разблокировка ЛЕГЧЕ перевешивает жертву). Это
  усиливает анти-deadlock, не геймит.

---

## ИДЕЯ B — `near_goal_power` (буст веса агентам близко к цели)

### Мотивация
Throughput = arrivals. Агент в `h` клетках от цели, если продвинется, завершит задачу через ~h
тиков и освободит слот → его прогресс «весит» для throughput тем больше, чем меньше h. Текущий
вес — по РАНГУ приоритета, а не по близости. На dense это особенно важно: довести near-goal агента
до конца = +1 arrival СКОРО + освобождение горячей цели. Идея: домножить power на убывающую по HM
функцию `near(h)`, чтобы LNS приоритизировал доведение почти-прибывших.

### Что меняется
`robot_power[r] *= near_boost_factor(hm0[r])`, где `hm0[r] = get_hm().get(robots[r].node, target)`.
`near(h) = 1 + β / (1 + h/scale)` → h=0 (на цели): `1+β`; h→∞: →1. β=`near_goal_boost`,
scale=`near_goal_scale`. Сохраняет монотонность по приоритету ВНУТРИ одного h-уровня, но добавляет
near-goal-наклон поверх.

### Где
`recompute_order_and_power`, после вычисления `power` (epibtx.cpp:2064), ДО `robot_power[r]=power`
(2065). Нужен `hm0`: `get_hm().get(robots[r].node, robots[r].target)` (O(1); паттерн с
epibtx.cpp:3130). Гейт default-off + `weight_target`.
⚠ Трогает **order** (power меняется → вторичный sort по power desc сместит near-goal агентов выше
в очереди обработки — что согласуется с целью: обрабатывать near-goal раньше).

### Pseudocode
```cpp
static const bool near_goal_power =
        parse_bool_env("LORR_EPIBTX_OBJ_NEAR_GOAL_POWER", false);
static const double near_goal_boost =
        parse_nonneg_double_env("LORR_EPIBTX_OBJ_NEAR_GOAL_BOOST", 1.0);   // β
static const double near_goal_scale =
        parse_positive_double_env("LORR_EPIBTX_OBJ_NEAR_GOAL_SCALE", 8.0); // клеток
// ... внутри for r, после строки 2064 (power уже = power0^exp):
if (near_goal_power && weight_target && !robots[r].is_disable()
        && robots[r].target != 0) {
    const uint32_t hm0 = get_hm().get(robots[r].node, robots[r].target);
    if (hm0 != HeuristicMatrix::kInvalidDist) {
        const double factor = 1.0 + near_goal_boost
                / (1.0 + static_cast<double>(hm0) / near_goal_scale);
        power *= factor;
    }
}
robot_power[r] = power;
```
Default OFF (`near_goal_power=false`) → блок пропущен → power неизменен → **байт-в-байт**.

### Почему рост этого → throughput
LNS будет «дожимать» near-goal агентов (вес ×(1+β) при h≈0) — даже ценой того, что далёкий
агент отступит. Каждый дожатый near-goal = +1 arrival в ближайшие тики + горячая цель
освобождается под переназначение → следующая задача стартует раньше. На dense это прямой драйвер
numTaskFinished.

### Risk
- На **tunel** (однополосный) near-goal агент часто = лидер колонны; буст ему может усилить
  «лидер бежит, хвост стоит» (противоположно идее A). На длинном туннеле лидер и так уйдёт; буст
  не добавляет throughput, но может ОТНЯТЬ вес у разблокирующих хвостовых ходов → меньше движущихся
  → ниже throughput. Контрмера: на SIMPLE держать β малым или гейтить RANDOM/dense-only.
- `near(h)` неограниченно при scale→0 не растёт (cap = 1+β при h=0), переполнения нет (power≤
  (1+β)·1). Но при больших β (>3) near-goal вес может доминировать так, что LNS игнорирует всё
  остальное → far-goal агенты «вмерзают» → если их много (start-of-episode), arrivals просядут.
  Свип β∈[0.5,2].
- Геймится? Нет: по-прежнему награждается diff>0. Near-goal буст лишь перевешивает, КАКОЙ
  прогресс ценнее, не поощряет WAIT.

---

## ИДЕЯ C — `congestion_power` (буст веса агентам в локально-плотных местах)

### Мотивация
Узкое место throughput — клетки, где толпятся агенты (вход в туннель, бутылочное горло dense).
Продвинуть агента ИЗ затора (или сквозь него) разгружает горло для всех за ним → каскадный
выигрыш. Текущий вес congestion не видит. Идея: домножить power на локальную плотность вокруг
текущей клетки агента — LNS будет ценить «вытащить агента из давки» выше, чем тот же шаг в
свободном поле.

### Что меняется
В начале `recompute_order_and_power` — O(N) пре-пасс: бин `robots[r].node→cell`, накопить
`cell_count[cell]`. Затем `density[r]` = сумма `cell_count` в небольшом окне вокруг клетки r
(или просто `cell_count` самой клетки + 4 соседей через `get_to_node`). `robot_power[r] *=
1 + γ·min(density[r], cap)/cap`. Высокая локальная плотность → больший вес.

### Где
`recompute_order_and_power`. **Пре-пасс ДО цикла power** (epibtx.cpp:2043, перед `for r`): собрать
`cell_count`. Внутри цикла — после `power` (2064): домножить. `used_pos` тут пуст (см. раздел
«что НЕ доступно»), поэтому плотность считаем ИЗ `robots[*].node` напрямую — это валидно (позиции
известны). Соседей берём через `get_graph().get_to_node(robots[r].node, FORWARD)` после
mental-rotate — или проще: `cell_count` только самой клетки агента (density = сколько агентов
претендуют на ту же/смежную клетку; в EPIBTX один node=cell+dir, но плотность считаем по cell).
⚠ Трогает **order** (как B).

### Pseudocode
```cpp
static const bool congestion_power =
        parse_bool_env("LORR_EPIBTX_OBJ_CONGESTION_POWER", false);
static const double congestion_power_gamma =
        parse_nonneg_double_env("LORR_EPIBTX_OBJ_CONGESTION_POWER_GAMMA", 1.0);  // γ
static const uint32_t congestion_power_cap =
        parse_positive_uint_env("LORR_EPIBTX_OBJ_CONGESTION_POWER_CAP", 6u);
// --- пре-пасс перед строкой 2043 (robot_power.resize) при флаге: ---
std::vector<uint32_t> cell_count;   // index by cell (1-based pos)
if (congestion_power && weight_target) {  // weight_target вычислить из get_map_type() выше цикла
    cell_count.assign(get_map().get_size() + 1, 0u);
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (robots[r].is_disable()) { continue; }
        const uint32_t cell = get_graph().get_pos(robots[r].node).get_pos();
        if (cell < cell_count.size()) { cell_count[cell]++; }
    }
}
// --- внутри for r, после строки 2064: ---
if (congestion_power && weight_target && !robots[r].is_disable()) {
    const uint32_t cell = get_graph().get_pos(robots[r].node).get_pos();
    uint32_t local = (cell < cell_count.size()) ? cell_count[cell] : 0u;
    // опц.: + 4 ортогональных соседа cell через get_to_node (FORWARD после rotate);
    //       для дешевизны достаточно самой клетки (densest hotspot).
    const double d = std::min<uint32_t>(local, congestion_power_cap);
    power *= 1.0 + congestion_power_gamma
            * static_cast<double>(d) / static_cast<double>(congestion_power_cap);
}
robot_power[r] = power;
```
Сложность пре-пасса: O(N). Default OFF → `cell_count` не аллоцируется, блок пропущен →
**байт-в-байт**.
**Neighbor-validity:** density считается из `robots[*].node` (текущие позиции, валидны в любой
момент recompute). НЕ из `used_pos`/`pos_to_robot_` (которые тут пусты). Пост-пасс НЕ нужен —
все данные доступны синхронно.

### Почему рост этого → throughput
LNS будет приоритизировать прогресс агентов в горлышках. Один протолкнутый агент из плотного
входа в туннель освобождает клетку для следующего → пропускная способность горла растёт. На dense
рассасывание hotspot'ов = меньше взаимных блокировок = выше суммарный arrival-rate.

### Risk
- **LNS over-optimizes proxy**: density-вес может уговорить LNS гонять агентов СКВОЗЬ hotspot
  ради высокого веса, даже когда обход дешевле → лишний трафик через горло → throughput падает
  (классика: оптимизируем proxy, а не arrivals). Особенно если γ велико. Контрмера: малый γ,
  cap; тестировать vs baseline.
- На **tunel** плотность входа в туннель высокая у ВСЕХ агентов очереди → буст почти равномерный →
  эффект ≈ uniform (идея A) в туннеле. Не вредно, но и не ортогонально A — на tunel C≈A.
- Density по одной клетке грубовата (EPIBTX node = cell+dir, но мы агрегируем по cell —
  корректно: в одной cell не может быть 2 агента физически, но СМЕЖНЫЕ агенты дают count на
  соседних клетках; чистый hotspot-сигнал лучше брать с окном 1). Если шумит — добавить соседей.

---

## ИДЕЯ D — `power_floor` (поднять «пол» веса хвоста, разорвать power↔order)

### Мотивация
Прямая, минимально-инвазивная альтернатива uniform: НЕ убирать приоритет-вес, а лишь не давать
ему упасть к нулю. Текущий `power0^3` делает вес хвоста ~0.001 → LNS их прогресс игнорирует.
Поднять пол: `power = max(power0^exp, floor)`. Сохраняет «топ важнее хвоста», но хвост перестаёт
быть невидимым → его разблокирующие ходы учитываются. Это «мягкий uniform» — настраиваемая
интерполяция между текущим (floor=0) и uniform (floor=1).

### Что меняется
`robot_power[r] = max(power0^exp, power_floor)` для активных. floor=`power_floor` ∈ [0,1].
**Вариант D' (изоляция order):** применять floor ТОЛЬКО в `update_score` через отдельный вектор
`robot_power_obj[r] = max(robot_power[r], floor)`, а `order` сортировать по исходному
`robot_power[r]` (без floor). Так objective-вес и build-order расходятся → чистый тест «дело в
весе objective, а не в порядке». Это контр-эксперимент к двойной роли power.

### Где
- D (простой): `recompute_order_and_power`, строка 2065 — clamp перед записью. Трогает order.
- D' (изоляция): добавить член `robot_power_obj` (новый `std::vector<double>` в epibtx.hpp рядом
  с `robot_power`, строка 105), заполнять в recompute, читать в `update_score` (epibtx.cpp:1139)
  вместо `robot_power[r]`. order не трогается. **Default-off ветка: `robot_power_obj` не
  используется, update_score читает `robot_power` — байт-в-байт.**

### Pseudocode (вариант D, простой)
```cpp
static const double power_floor =
        parse_nonneg_double_env("LORR_EPIBTX_OBJ_POWER_FLOOR", 0.0);  // 0 = off
// ... строка 2064 → 2065:
power = (power_exp == 2.0) ? power * power : std::pow(power, power_exp);
if (power_floor > 0.0 && weight_target && !robots[r].is_disable()) {
    power = std::max(power, power_floor);
}
robot_power[r] = power;
```
Default `power_floor=0.0` → `std::max(power, 0.0) == power` для power∈(0,1] → **байт-в-байт**
(и блок под `>0.0` вообще пропущен).

### Почему рост этого → throughput
То же, что A, но дозируемо: floor=0.1 поднимает вклад хвостовых разблокирующих ходов с ~0.001 до
0.1 (×100), не убивая преимущество near-goal-топа (вес ~1). На tunel колонна оживает; на dense
near-goal-топ всё ещё доминирует (1.0 >> 0.1) → лучший компромисс tunel↔dense, чем чистый uniform.

### Risk
- floor слишком высокий (→1) = uniform (см. risk A для dense). Свип floor∈[0.05,0.3].
- Геймится? Нет (награда за diff>0 сохранена).
- D vs D': если D помогает, а D' нет — значит выигрыш был от смены ПОРЯДКА обработки, не веса
  objective (важный вывод для линзы). Стоит прогнать обе.

---

## ИДЕЯ E — `distance_power` (заменить приоритет-вес на distance-based, изолированно от order)

### Мотивация
Самый радикальный пересмотр «приоритет^exp — не тот вес»: взвешивать прогресс по ОСТАВШЕЙСЯ
дистанции до цели, а не по рангу приоритета. Две под-гипотезы (knob `distance_power_mode`):
- mode 0 **far-weight** `w = hm0`: дальним агентам больше веса (их «долг» больше; ускоряя их,
  сокращаем длинные хвосты — антипод near-goal). Проверяет, не лучше ли «выравнивать» прогресс.
- mode 1 **near-weight** `w = 1/(1+hm0/scale)`: ближним больше (≈ идея B, но ЗАМЕНА, не множитель).
Применять как **отдельный objective-множитель** (`robot_power_obj`), НЕ трогая `order` (order
остаётся по приоритету) — чтобы изолировать эффект веса от эффекта порядка.

### Что меняется
`update_score` использует `robot_power_obj[r]` = (mode 0: `hm0` нормированный) или (mode 1:
near-kernel), вместо `robot_power[r]`. `order` и `robot_power` (для order) — без изменений.

### Где
- Член `robot_power_obj` в epibtx.hpp (рядом со строкой 105). Заполнение — в
  `recompute_order_and_power` после основного цикла (нужен hm0 per agent). Чтение — в
  `update_score` (epibtx.cpp:1139): `const double w = use_obj_power ? robot_power_obj[r] :
  robot_power[r];`.
- **Default-off:** `use_obj_power=false` → update_score читает `robot_power[r]` → **байт-в-байт**.

### Pseudocode
```cpp
// epibtx.hpp: std::vector<double> robot_power_obj;   (рядом с robot_power)
// recompute_order_and_power, после цикла power (после строки 2066):
static const bool distance_power =
        parse_bool_env("LORR_EPIBTX_OBJ_DISTANCE_POWER", false);
static const uint32_t distance_power_mode =
        parse_nonneg_uint_env("LORR_EPIBTX_OBJ_DISTANCE_POWER_MODE", 0u);
static const double distance_power_scale =
        parse_positive_double_env("LORR_EPIBTX_OBJ_DISTANCE_POWER_SCALE", 20.0);
if (distance_power && weight_target) {
    robot_power_obj.resize(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (robots[r].is_disable() || robots[r].target == 0) {
            robot_power_obj[r] = 0.0;
            continue;
        }
        const uint32_t hm0 = get_hm().get(robots[r].node, robots[r].target);
        if (hm0 == HeuristicMatrix::kInvalidDist) { robot_power_obj[r] = 0.0; continue; }
        if (distance_power_mode == 0u) {  // far-weight (нормируем, чтоб не взрывался)
            robot_power_obj[r] = static_cast<double>(hm0) / distance_power_scale;
        } else {                          // near-weight
            robot_power_obj[r] =
                    1.0 / (1.0 + static_cast<double>(hm0) / distance_power_scale);
        }
    }
}
// epibtx.cpp:1139 (update_score):
//   const double w = (distance_power && !robot_power_obj.empty())
//                        ? robot_power_obj[r] : robot_power[r];
//   cur_score += sign * diff * w;
```
Default OFF → `robot_power_obj` пуст → update_score читает `robot_power[r]` → **байт-в-байт**.
⚠ Замечание: `update_score` вызывается часто (O(N·depth·iters)); чтение флага закэшировать
`static const` (как все остальные тут) — ветка предсказуема, один branch.

### Почему рост этого → throughput
- mode 1 (near) — см. идея B: дожимаем завершения → arrivals. (B — множитель поверх приоритета;
  E mode1 — чистая замена, изолирует «дело в дистанции, не в приоритете×дистанции».)
- mode 0 (far) — гипотеза «выравнивание»: если приоритет-вес создаёт голодание далёких агентов
  (они вечно уступают, копят «долг», в конце эпизода не успевают), far-weight их подтягивает →
  меньше недоставленных задач к концу 10k тиков → выше итоговый numTaskFinished. Это проверяемая
  альтернатива near-гипотезе.

### Risk
- mode 0 (far) — ВЫСОКИЙ риск на dense: ценить далёких выше near-goal противоречит «завершения
  дороже» (config.hpp:632). Может уронить throughput так же, как слишком-малый exp. Это
  ОЖИДАЕМО — это контр-эксперимент; если far-weight роняет, а near поднимает, гипотеза
  «near-goal-вес правильнее приоритет-веса» подтверждена.
- `hm0/scale` без cap: дальний агент (hm0=200) даёт вес 10 при scale=20 → доминирует. Нужен
  разумный scale (≈ диаметр карты) или cap. Свип.
- Изоляция order — фича, не баг: даёт чистый вывод. Но если throughput чувствителен к order,
  E может «недобрать» относительно B (которая двигает и order). Сравнение E mode1 vs B = тест
  вклада order.

---

## СВОДКА: что каждая идея проверяет и приоритет тестирования

| идея | флаг | трогает order? | гипотеза | первичная цель |
|---|---|---|---|---|
| A uniform_power | `LORR_EPIBTX_OBJ_UNIFORM_POWER` | да (отключаем power-sort) | приоритет-вес давит хвост → колонна не движется | **tunel** |
| B near_goal_power | `LORR_EPIBTX_OBJ_NEAR_GOAL_POWER` (+BOOST,SCALE) | да | завершения дороже → буст near-goal | **dense** |
| C congestion_power | `LORR_EPIBTX_OBJ_CONGESTION_POWER` (+GAMMA,CAP) | да | разгрузка hotspot → каскад | dense |
| D power_floor | `LORR_EPIBTX_OBJ_POWER_FLOOR` | да (D) / нет (D') | мягкий uniform, дозируемый | tunel+dense компромисс |
| E distance_power | `LORR_EPIBTX_OBJ_DISTANCE_POWER` (+MODE,SCALE) | **нет** | вес по дистанции ≠ по приоритету | both (mode0 far / mode1 near) |

**Рекомендация ревью/тесту:**
1. **A (uniform)** и **D (floor)** — самые дешёвые, прямой удар по «приоритет-вес crude». A —
   бинарный экстрим, D — дозируемый. Прогнать первыми, раздельно tunel и dense.
2. **B (near_goal_boost)** — теоретически сильнейший для dense-arrivals; ортогонален A/D.
3. **E mode1 vs B** — изолирует вклад order (E не трогает order). **E mode0 (far)** — контр-
   эксперимент к near-гипотезе (ожидаемо хуже на dense → подтверждает near).
4. **C** — последним; риск over-optimize-proxy, на tunel вырождается в A.

**Анти-гейминг (общее):** ни одна идея НЕ награждает WAIT — все умножают ЗНАКОВЫЙ HM-прогресс
`diff = smart_dist(0)−smart_dist(desired)`. all-WAIT → все diff=0 → score=0 (не максимум). Старый
score-gate проваливался тем, что _выбрасывал_ sacrificial backward (замораживал флот); здесь
sacrificial по-прежнему net-выгоден, а под uniform/floor — выгоднее (вес разблокированного
соседа поднят). Двойная роль power↔order разобрана и для каждой идеи указана; D'/E дают чистую
изоляцию objective-веса от build-order.

**Все изменения гейтить `weight_target` ({SIMPLE,RANDOM,ROOM,MAZE}) + флаг default-off** →
на warehouse/fulfill/iron/eval путь не меняется (защита submission-карт, прецедент
`robot_power_exponent`).
