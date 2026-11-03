# iter2 — LENS B: GOAL-COMPLETION / PROXIMITY-WEIGHTED throughput proxies

Все API ниже **прочитаны в коде** (file:line указаны). Цель: скалярные метрики стенда,
которые монотонно растут с реальным throughput (numTaskFinished/10k тиков) ЛУЧШЕ, чем
текущий one-step `Σ(smart_dist(0)−smart_dist(desired))·power`, и при этом НЕ награждают
выбрасывание sacrificial backward-ходов (gate-ON должен ранжироваться НИЖЕ base).

## Code-verified API surface (что реально доступно в epibtx_replay.cpp после solve)

- `solver.get_desires()` → `std::vector<uint32_t>` (epibtx.hpp:342, body epibtx.cpp:3131) —
  `desires[r]` = выбранный индекс операции.
- `solver.get_smart_dist_dp_ref()` → `const std::vector<std::vector<int64_t>>&`
  (epibtx.hpp:374) — `smart_dist_dp[r][op]` для ВСЕХ ops. На стенде (HM-only) формула
  тела `get_smart_dist_IMPL` (epibtx.cpp:579-1119): сводится к
  `dist = (dist_hm + depth) * ops_size − op`, где `dist_hm = get_hm().get(path.back(), target)`
  (epibtx.cpp:591), `ops_size = get_operations().size()` (epibtx.cpp:1090), все congestion/tflow/
  compress ветки выключены (стенд форсит lambda=0, epibtx_replay.cpp:188-190; compress —
  RANDOM-only). EARLY-HIT (epibtx.cpp:808-815): если op-path попадает в target на шаге d<depth,
  `dist = d` (целое 0..depth−1) ДО `*ops_size − op`. **op 0 = WWW (WAIT)** — гарантировано
  вставкой в начало пула (operations.cpp:147-155), endpoint = текущий node, значит
  `smart_dist_dp[r][0] = (hm(curr,tgt)+depth)*ops_size − 0`.
- `solver.get_action_horizon()` → `std::vector<std::vector<ActionType>>` (epibtx.hpp:368,
  body 3265; expand операций → depth действий, operations.cpp:206-224). ActionType ∈
  {FORWARD, ROTATE, COUNTER_ROTATE, WAIT} (action_model.hpp:8-13).
- `solver.get_actions()` → первое действие на робота (epibtx.hpp:366, body 3251).
- `robots[r]` (Robot, robot.hpp:12-48): `.node`, `.target` (1-based cell; **0 = нет задачи**,
  robot.hpp:14-16,24), `.priority` (−1 если disabled), `.pos` (Position), `.in_delay`,
  `.is_disable()` (priority==−1, robot.cpp:10-12), `.in_forward_primitive()`, `.move_phase`.
- `get_hm().get(node, target_pos)` → `uint32_t` (heuristic_matrix.hpp:136); unreachable →
  `HeuristicMatrix::kInvalidDist == 0xFFFF == 65535` (heuristic_matrix.hpp:104). target_pos
  1-based cell, source_node — graph node.
- `get_graph().get_pos(node)` → `Position` (graph.hpp:72); `Position::get_pos()` → cell
  (position.hpp:20).
- `get_operations()` → `std::vector<Operation>` (operations.hpp:16); `Operation = vector<ActionType>`
  длины depth (operations.cpp:149).
- `get_operations_map().get_poses_path(node, op)` / `.get_nodes_path(node, op)` →
  `const Path&` (operations_map.hpp:29,33); poses 1-based (0 = off-grid sentinel,
  epibtx.cpp:1169).
- **robot_power** PROTECTED. Нужен getter `get_robot_power_ref()` рядом с
  `get_smart_dist_dp_ref()` (epibtx.hpp:374) ЛИБО пересчёт по `recompute_order_and_power`
  (epibtx.cpp:2003-2040): rank по priority asc, `power0 = (N+1 − rank)/(N+1)` ∈ (0,1],
  `power = power0^exp` (exp=2.0 на warehouse). Для метрики достаточно добавить getter.

### Производные сигналы (определяю один раз, переиспользую во всех метриках)
Пусть `ops = get_operations().size()`, `D = depth` (=3 типично), `N = robots.size()`.
Для каждого активного робота r (`!is_disable()` И `target != 0`):
- `hm0[r] = get_hm().get(robots[r].node, robots[r].target)` — HM-клеток до цели СЕЙЧАС.
  Если `hm0[r] == kInvalidDist` → робот недостижим, исключаем из метрики (см. edge cases).
- `chosen = desires[r]`.
- `sd0 = smart_dist_dp[r][0]`, `sdc = smart_dist_dp[r][chosen]`.
- **one-step progress (в HM-клетках):** `prog_cells[r] = (sd0 − sdc) / ops`. (Деление на ops
  убирает множитель; остаток `−op` по модулю < ops → дробная часть, отбрасывается в HM-клетках.
  Целочисленно безопаснее: `prog_cells[r] = sd0/ops − sdc/ops` НЕ равно из-за `−op`; используем
  `double prog = double(sd0 − sdc)/ops`.) Это сдвиг endpoint'а хода к цели по HM, со знаком
  (может быть <0 для sacrificial backward — ВАЖНО: НЕ обнуляем отрицательные, см. anti-gaming).
- **reaches-goal флаг:** `hits[r] = (sdc < ops)`. Почему: early-hit делает `sdc = d*ops − op`
  с `d ∈ [0,D)`, т.е. `sdc < D*ops`. Точное «op реально попадает в target в пределах горизонта»
  лучше проверять прямым сканом poses_path (см. EC-1) — НЕ полагаться только на `sdc<ops`,
  т.к. при больших ops и d>0 значение `sdc` всё равно мало, но `<ops` ловит только d=0.
  КАНОНИЧЕСКАЯ проверка hits — скан poses_path:
  ```
  bool reaches = false; uint32_t arrive_step = D;
  const auto& pp = get_operations_map().get_poses_path(robots[r].node, chosen);
  for (uint32_t d=0; d<D; ++d) { if (pp[d]==robots[r].target){ reaches=true; arrive_step=d+1; break; } }
  ```
  (`arrive_step` ∈ [1,D] = через сколько тиков агент впервые на цели; для метрик M2/M3.)
- **moves флаг:** `moves[r] = (get_action_horizon()[r][0] != WAIT)` ИЛИ строже —
  есть ли FORWARD в горизонте: `any d: horizon[r][d]==FORWARD`. Чистый «движется к цели» =
  `prog_cells[r] > 0`. Различаю: «физически двигается» (horizon имеет F) vs «продвигается по HM»
  (prog>0). Для anti-WAIT нужен первый; для throughput-прокси — комбинация.

---

## ОБЩИЕ ПРИНЦИПЫ ЛИНЗЫ B (почему proximity-weighting должен бить one-step)

1. **Throughput = число прибытий на цель.** Агент в 2 клетках от цели, который сделает шаг,
   завершит задачу СКОРО и освободит слот под новую → его прогресс «весит» больше для
   throughput, чем тот же 1 шаг у агента в 200 клетках. One-step score этого НЕ учитывает
   (линейный по HM-клеткам, near-goal и far-goal шаги равноценны). Отсюда — `w(hm)` убывающее.
2. **Early-hit = прямой сигнал завершения.** Стенд уже считает `sdc` маленьким когда op
   попадает в target. Метрика, явно складывающая «ожидаемые завершения», ближе к throughput,
   чем сумма HM-диффов.
3. **Anti-gaming через знак прогресса (КРИТИЧНО, из iter1 THROUGHPUT_VERDICT.md):** gate-ON
   поднял one-step score выбросив sacrificial backward-ходы (`prog<0`), но throughput рухнул
   −93%..−99% (туннели). Значит метрика НЕ должна давать бонус за отказ от backward-ходов.
   Линза B решает это естественно: метрики кредитуют ПРИБЛИЖЕНИЕ к цели И ФАКТ движения;
   агент, который sacrificial-отступил, даёт малый/нулевой свой вклад, НО разблокирует
   соседа, который теперь near-goal-продвигается — и СУММА по флоту растёт. Gate, наоборот,
   замораживает флот (90% WAIT) → у proximity-метрик near-goal-кредит и motion-доля ПАДАЮТ →
   gate ранжируется НИЖЕ base. Дополнительно добавляю явный WAIT-штраф (M4).

---

## МЕТРИКА M1 — `expected_completions` (ожидаемое число завершений за горизонт)

### Идея
Самый прямой proxy throughput: сколько агентов чей выбранный op РЕАЛЬНО доводит до цели в
пределах горизонта планирования (early-hit), взвешенно по тому, насколько рано (раньше = лучше,
быстрее освобождается под новую задачу) и по robot_power (важные агенты весомее).

### Формула
```
expected_completions = Σ_{r active}  reaches[r] · (1 + γ·(D − arrive_step[r])/D) · power_w[r]
```
- `reaches[r]` ∈ {0,1} — скан poses_path попадает в target (EC-1 выше).
- `arrive_step[r]` ∈ [1,D] — тик первого попадания; `(D − arrive_step)/D` ∈ [0, (D−1)/D],
  ранняя парковка → бонус.
- `power_w[r] = power_weight ? robot_power[r] : 1.0` (knob: взвешивать ли по power).
- `γ = early_bonus` (default 0.5) — сила «ранний = лучше».

### Pseudocode
```cpp
double M1 = 0.0;
const auto& dp = solver.get_smart_dist_dp_ref();          // не нужен, но для единообразия
const auto desires = solver.get_desires();
const uint32_t D = get_config().planner.epibt.depth;
for (uint32_t r = 0; r < robots.size(); ++r) {
    if (robots[r].is_disable() || robots[r].target == 0) { continue; }
    const auto& pp = get_operations_map().get_poses_path(robots[r].node, desires[r]);
    uint32_t arrive = 0;                                   // 0 = не достиг
    for (uint32_t d = 0; d < D; ++d) {
        if (pp[d] == robots[r].target) { arrive = d + 1; break; }
    }
    if (arrive == 0) { continue; }
    const double early = 1.0 + early_bonus
        * static_cast<double>(D - arrive) / static_cast<double>(D);
    const double w = power_weight ? robot_power[r] : 1.0;  // robot_power через getter/recompute
    M1 += early * w;
}
```
Сложность: O(N·D). Память O(1).

### Anti-gaming
- **all-WAIT планер:** op 0 (WWW) не двигает агента → `pp[d]==target` только если агент УЖЕ
  стоит на цели (тогда он бы завершился и так). Для подавляющего большинства агентов
  `reaches=0` → M1 ≈ 0. ✓ (низкий score = низкий throughput.)
- **gate-ON:** замораживает флот, near-goal агенты не делают финальный шаг (их продвигающий op
  net-отрицателен для соседа → отброшен) → `reaches` падает → M1 ниже base. ✓
- **sacrificial backward:** агент-жертва сам `reaches=0`, НО разблокированный сосед получает
  `reaches=1` раньше → СУММА растёт. Метрика НЕ штрафует жертву (вклад 0, не отрицательный). ✓
- **thrashing/не достроил план:** агенты остаются на WAIT-seed → `reaches=0` → низкий M1. ✓

### Edge cases
- target==0 / is_disable → skip (не вносят).
- hm недостижим: неважно, M1 смотрит poses_path попадание, не hm.
- poses_path[d]==0 (off-grid) ≠ target (target≥1) → корректно не считается hits.
- D=0 теоретически: цикл не исполнится, M1=0 (но depth≥1 на практике).
- Пустой флот / все disabled → M1=0 (не делим ни на что).

### Knobs
- `early_bonus γ` default 0.5, диапазон [0,1].
- `power_weight` bool, default true.
- Нормализация по флоту — НЕ нужна для корреляции в рамках одного сценария; для кросс-сценарной
  корреляции делить на N_active (см. M1n вариант): `M1n = M1 / max(1, N_active)` = доля
  завершающих агентов ∈ [0, ~1.5].

---

## МЕТРИКА M2 — `proximity_weighted_progress` (proximity-взвешенный one-step прогресс)

### Идея
Берём ТОТ ЖЕ per-robot one-step прогресс что в текущей метрике, но взвешиваем убывающей по
расстоянию до цели функцией `w(hm0)`: шаг near-goal агента ценится выше. Это «мягкая» версия
M1 — даёт градиент даже когда op не дотягивает до цели за горизонт, но приближает.

### Формула
```
proximity_weighted_progress = Σ_{r active}  prog_cells[r] · w(hm0[r]) · power_w[r]
w(h) = 1 / (1 + h / scale)             # гиперболический спад (default)
prog_cells[r] = double(sd0 − sdc) / ops
```
- `prog_cells[r]` — ПОДПИСАННЫЙ (отрицательный для backward) — НЕ обрезаем (anti-gaming).
- `w(h)` ∈ (0,1], h=0 (на цели) → 1, h→∞ → 0. `scale = prox_scale` (default 10 клеток).
- Альтернативные ядра (knob `prox_kernel`): 0 hyperbolic `1/(1+h/scale)`; 1 exponential
  `exp(−h/scale)`; 2 step `h ≤ scale ? 1 : 0`.

### Pseudocode
```cpp
double M2 = 0.0;
const auto& dp = solver.get_smart_dist_dp_ref();
const auto desires = solver.get_desires();
const uint32_t ops = static_cast<uint32_t>(get_operations().size());
for (uint32_t r = 0; r < robots.size(); ++r) {
    if (robots[r].is_disable() || robots[r].target == 0) { continue; }
    const uint32_t hm0 = get_hm().get(robots[r].node, robots[r].target);
    if (hm0 == HeuristicMatrix::kInvalidDist) { continue; }  // недостижим
    const int64_t sd0 = dp[r][0];
    const int64_t sdc = dp[r][desires[r]];
    const double prog = static_cast<double>(sd0 - sdc) / static_cast<double>(ops);
    double w;
    switch (prox_kernel) {
        case 1: w = std::exp(-static_cast<double>(hm0) / prox_scale); break;
        case 2: w = (hm0 <= prox_scale) ? 1.0 : 0.0; break;
        default: w = 1.0 / (1.0 + static_cast<double>(hm0) / prox_scale); break;
    }
    const double pw = power_weight ? robot_power[r] : 1.0;
    M2 += prog * w * pw;
}
```
Сложность: O(N). Память O(1).

### Anti-gaming
- **all-WAIT:** `desires[r]=0` → `sdc=sd0` → `prog=0` для всех → M2=0. ✓
- **gate-ON:** убирает sacrificial (`prog<0`) ХОДЫ, но это поднимает M2 ТОЛЬКО если эти ходы
  были near-goal с большим `w`. На деле sacrificial-отступающие агенты обычно НЕ near-goal
  (отступает тот, кто мешает), а РАЗБЛОКИРОВАННЫЙ near-goal сосед даёт большой `prog·w` ТОЛЬКО
  когда gate его пропускает. Gate замораживает → near-goal соседи стоят (`prog=0`) →
  near-goal вклад теряется → M2 падает. КОНТРАСТ с one-step: one-step штрафует backward
  одинаково на любом hm; M2 почти не замечает far-goal backward (малый w) но СИЛЬНО ценит
  near-goal forward. Поэтому gate (теряет near-goal forward, экономит far-goal backward) →
  M2 ниже. ⚠ риск: если sacrificial-ход near-goal — M2 его тоже штрафует. Митигировать M4
  (motion floor) и тем что чистый прогресс по флоту в норме положителен.
- **thrashing:** не достроенные агенты на WAIT → prog=0 → низкий M2. ✓

### Edge cases
- hm0==kInvalidDist → skip (иначе w(65535)≈0 всё равно, но явный skip чище и не засоряет нулём).
- target==0 → skip.
- Деление `prog = (sd0−sdc)/ops`: ops≥1 всегда (есть WWW). Безопасно.
- prog может быть отрицательным — ОК и НУЖНО (sacrificial). НЕ clamp.
- Очень большой hm0 → w≈0, вклад≈0 (не переполнение: w∈(0,1], prog ограничен ~hm0).

### Knobs
- `prox_scale` default 10, диапазон [3, 50] (≈ ops-горизонт..полкарты).
- `prox_kernel` 0/1/2 default 0.
- `power_weight` default true.
- Кросс-сценарная норма: `M2 / N_active`.

---

## МЕТРИКА M3 — `proximity_potential_drop` (Δ суммарного proximity-потенциала)

### Идея
Не «прогресс хода», а ИЗМЕНЕНИЕ глобального потенциала близости-к-цели. Определяем потенциал
`Φ = Σ_r φ(hm)`, где `φ` РАСТЁТ при приближении к цели (φ(0) большой, φ(∞)→0). Метрика —
прирост Φ от исполнения горизонта: `ΔΦ = Σ_r [φ(hm_after[r]) − φ(hm_now[r])]`. `hm_after`
считаем по endpoint выбранного op (HM от последнего node пути до цели — ровно то, что уже
лежит в `dist_hm` внутри smart_dist, но нам нужно ЧИСТОЕ hm без `*ops`, поэтому берём прямой
`get_hm().get(path.back(), target)`). В отличие от M2 (линейный prog · вес), здесь вес «зашит»
в выпуклость φ: один и тот же 1-шаг даёт больший ΔΦ у near-goal (φ круче у нуля).

### Формула
```
proximity_potential_drop = Σ_{r active}  ( φ(hm_after[r]) − φ(hm_now[r]) ) · power_w[r]
hm_now[r]   = get_hm().get(robots[r].node, target)
hm_after[r] = get_hm().get( nodes_path(r, chosen).back(), target )   # endpoint хода
φ(h) = exp(-h / scale)                 # выпукло, φ(0)=1, monotone↓     (default)
```
- ΔΦ_r > 0 ⇔ агент приблизился; < 0 ⇔ отступил (sacrificial). НЕ clamp.
- φ exponential делает near-goal приближение доминирующим: `φ(0)−φ(1) ≫ φ(100)−φ(101)`.
- Если op early-hit'нул target раньше endpoint'а — endpoint hm может быть 0 (target==endpoint)
  ИЛИ агент проехал target и endpoint дальше; для proxy завершения это уже ловит M1, здесь
  важен именно потенциал endpoint'а. Опц. knob `clamp_arrival`: если reaches[r], форсим
  `hm_after=0` (агент завершит, потенциал максимальный) — точнее для throughput.

### Pseudocode
```cpp
double M3 = 0.0;
const auto desires = solver.get_desires();
const uint32_t D = get_config().planner.epibt.depth;
auto phi = [&](uint32_t h) -> double {
    if (h == HeuristicMatrix::kInvalidDist) { return 0.0; }   // недостижим → нулевой потенциал
    return std::exp(-static_cast<double>(h) / pot_scale);
};
for (uint32_t r = 0; r < robots.size(); ++r) {
    if (robots[r].is_disable() || robots[r].target == 0) { continue; }
    const uint32_t hm_now = get_hm().get(robots[r].node, robots[r].target);
    const auto& np = get_operations_map().get_nodes_path(robots[r].node, desires[r]);
    uint32_t hm_after = get_hm().get(np.back(), robots[r].target);
    if (clamp_arrival) {                                       // optional
        const auto& pp = get_operations_map().get_poses_path(robots[r].node, desires[r]);
        for (uint32_t d = 0; d < D; ++d) { if (pp[d]==robots[r].target){ hm_after=0; break; } }
    }
    const double w = power_weight ? robot_power[r] : 1.0;
    M3 += (phi(hm_after) - phi(hm_now)) * w;
}
```
Сложность: O(N) (или O(N·D) при clamp_arrival). Память O(1).

### Anti-gaming
- **all-WAIT:** endpoint == current node → hm_after==hm_now → ΔΦ=0 → M3=0. ✓
- **gate-ON:** замораживает near-goal forward (большой положительный ΔΦ теряется) ради
  экономии far-goal backward (малый |ΔΦ| из-за плоской φ вдали) → M3 ПАДАЕТ. Это самая
  сильная разделяющая метрика для gate, т.к. выпуклая φ максимально обесценивает far-goal
  backward (то, что gate «спасает») и максимально ценит near-goal forward (то, что gate
  губит). ✓✓
- **sacrificial backward (far-goal):** малый отрицательный ΔΦ_r (φ плоская вдали), а
  разблокированный near-goal сосед даёт большой положительный ΔΦ → сумма растёт. ✓
- **thrashing:** WAIT-seed → ΔΦ=0 → низкий M3. ✓

### Edge cases
- hm_now или hm_after == kInvalidDist → φ=0. Если оба недостижимы → ΔΦ=0 (ОК). Если
  hm_now достижим, hm_after недостижим (op увёл в отрезанную зону — на связной карте не бывает,
  но guard есть) → ΔΦ = 0 − φ(hm_now) < 0, штраф за уход в тупик (разумно).
- target==0 → skip.
- nodes_path.back() всегда валиден (path длины D, off-grid → node может повторять prev,
  epibtx.cpp:1169-1172 — но get_hm на любом node корректен).
- Переполнения нет: φ∈[0,1], сумма ≤ N.

### Knobs
- `pot_scale` default 10 (клеток); диапазон [3, 50]. Меньше scale → резче near-goal акцент.
- `clamp_arrival` bool default true (включает M1-подобный arrival-сигнал в потенциал).
- `power_weight` default true.
- `φ` форма (knob `pot_kernel`): 0 exp; 1 `1/(1+h/scale)`; 2 `1/(1+(h/scale)^2)` (ещё резче).
- Кросс-сценарно: `M3 / N_active`.

---

## МЕТРИКА M4 — `near_goal_motion_rate` (доля near-goal агентов, делающих ход к цели)

### Идея
Чистый, НЕвзвешенный по дистанции counting-proxy, заточенный под anti-WAIT и под наблюдение
iter1, что `motion_ratio` (доля реально движущихся агентов) прямо трекал throughput в A/B.
Берём долю активных агентов, которые (а) делают физический ход (FORWARD в горизонте) И
(б) этот ход их ПРИБЛИЖАЕТ (prog_cells>0), с дополнительным near-goal акцентом: агенты в
радиусе `R` от цели считаются с повышенным весом (они на пороге завершения). Это «motion_ratio
но с приоритетом near-goal движения».

### Формула
```
near_goal_motion_rate = ( Σ_{r active} move_to_goal[r] · ( 1 + β·near[r] ) )
                        / ( Σ_{r active} ( 1 + β·near[r] ) )
move_to_goal[r] = [ has_forward(horizon[r]) AND prog_cells[r] > 0 ]
near[r]         = [ hm0[r] ≤ R ]
```
- Знаменатель нормирует → метрика ∈ [0, 1] (доля), кросс-сценарно сравнима БЕЗ деления на N.
- `β = near_boost` (default 2.0): near-goal движущиеся агенты весят 3× (1+2). Если флот
  замораживается у целей — числитель near-части обнуляется, метрика резко падает.
- НЕ взвешено по power по умолчанию (это «физическая доля движения»); knob `power_weight`.

### Pseudocode
```cpp
double num = 0.0, den = 0.0;
const auto& dp = solver.get_smart_dist_dp_ref();
const auto horizon = solver.get_action_horizon();
const auto desires = solver.get_desires();
const uint32_t ops = static_cast<uint32_t>(get_operations().size());
const uint32_t D = get_config().planner.epibt.depth;
for (uint32_t r = 0; r < robots.size(); ++r) {
    if (robots[r].is_disable() || robots[r].target == 0) { continue; }
    const uint32_t hm0 = get_hm().get(robots[r].node, robots[r].target);
    if (hm0 == HeuristicMatrix::kInvalidDist) { continue; }
    bool has_fwd = false;
    for (uint32_t d = 0; d < horizon[r].size() && d < D; ++d) {
        if (horizon[r][d] == ActionType::FORWARD) { has_fwd = true; break; }
    }
    const double prog = static_cast<double>(dp[r][0] - dp[r][desires[r]])
                        / static_cast<double>(ops);
    const bool move_to_goal = has_fwd && (prog > 0.0);
    const double weight = (1.0 + (hm0 <= near_radius ? near_boost : 0.0))
                          * (power_weight ? robot_power[r] : 1.0);
    den += weight;
    if (move_to_goal) { num += weight; }
}
double M4 = (den > 1e-9) ? (num / den) : 0.0;
```
Сложность: O(N·D). Память O(1).

### Anti-gaming
- **all-WAIT:** горизонт всех = WAIT, `has_fwd=false` → num=0 → M4=0. ✓ (сильнейший anti-WAIT.)
- **gate-ON:** 90% WAIT (iter1: motion_ratio 0.80→0.087) → num рушится → M4≈0.09. base M4≈0.8.
  gate РЕЗКО ниже base. ✓✓ Прямо реплицирует наблюдавшийся motion_ratio-сигнал, плюс
  near-boost усиливает падение (near-goal агенты у gate тоже стоят).
- **sacrificial backward:** агент-жертва имеет `prog<0` или просто отступает → `move_to_goal=0`
  для НЕГО (не вносит в num), НО он и не штрафуется отрицательно (counting, не сумма со знаком);
  разблокированный сосед движется к цели → его `move_to_goal=1` → num растёт. Чистый эффект на
  ДОЛЮ положителен, т.к. жертв мало, а разблокированных много. ✓ ⚠ нюанс: жертва временно
  снижает долю; но это согласуется с тем, что в данный тик она не продуктивна — а throughput
  выигрывает в последующие тики, которые в стенде не видны. Митигируется тем, что метрика
  усредняется по МНОГИМ тикам снапшотов (union), и в большинстве тиков флот в основном движется.
- **thrashing:** агенты на WAIT-seed → has_fwd=false → низкий M4. ✓

### Edge cases
- den==0 (нет активных агентов / все недостижимы) → M4=0 (защита от деления на ноль). ✓
- `prog>0` строго: агент, который только поворачивается к цели (ROTATE, prog=0 т.к. endpoint
  тот же node-cell но другой dir → hm cell-based не меняется) НЕ считается движущимся к цели.
  Это намеренно — поворот без шага не приближает по клеткам. Можно ослабить knob'ом
  `count_rotation_progress` (если prog≥0 и есть R/F).
- horizon[r] может быть короче D (op depth<D) — цикл по `min(size,D)`.
- hm0==kInvalidDist → skip.

### Knobs
- `near_radius R` default 8 (клеток); диапазон [3, 30].
- `near_boost β` default 2.0; диапазон [0, 5] (0 → чистый motion_ratio).
- `power_weight` default false (физическая доля), knob → true для важностно-взвешенной.
- `count_rotation_progress` default false.

---

## МЕТРИКА M5 — `completion_efficiency` (взвешенный гибрид: завершения − штраф за простой)

### Идея
Композит, который в ОДНОМ скаляре совмещает (а) ожидаемые завершения near-goal (главный
throughput-драйвер), (б) proximity-прогресс (градиент для не-завершающих), (в) ЯВНЫЙ штраф за
непродуктивный WAIT (агент не на цели, но горизонт = всё WAIT — то, что gate раздувает). Это
кандидат «одна метрика правит всеми», сбалансированная против обоих gaming-режимов сразу.

### Формула
```
completion_efficiency = α·M1n + (1−α)·M2n − μ·idle_share
M1n = expected_completions / N_active           # ∈ [0, ~1.5]
M2n = proximity_weighted_progress / N_active     # средний proximity-прогресс/агент
idle_share = ( Σ_{r active}  [ horizon[r] all-WAIT  AND  hm0[r] > 0 ] ) / N_active
```
- `idle_share` ∈ [0,1] — доля агентов, что СТОЯТ не на цели (непродуктивный простой). Именно
  это gate раздувает (planned_wait_share 0.11→0.90, iter1). Штраф `μ·idle_share` тянет gate вниз
  НЕЗАВИСИМО от того, что gate делает с одношаговым score.
- `α = blend` (default 0.6) — вес завершений vs градиента-прогресса.
- `μ = idle_penalty` (default 1.0) — сила анти-WAIT.

### Pseudocode
```cpp
// предполагаем уже посчитанные expected_completions (M1), proximity_weighted_progress (M2)
// и N_active за один проход; здесь только idle_share + комбинация.
double idle = 0.0; uint32_t n_active = 0;
const auto horizon = solver.get_action_horizon();
const uint32_t D = get_config().planner.epibt.depth;
for (uint32_t r = 0; r < robots.size(); ++r) {
    if (robots[r].is_disable() || robots[r].target == 0) { continue; }
    ++n_active;
    const uint32_t hm0 = get_hm().get(robots[r].node, robots[r].target);
    if (hm0 == HeuristicMatrix::kInvalidDist || hm0 == 0) { continue; } // недостижим / уже на цели
    bool all_wait = true;
    for (uint32_t d = 0; d < horizon[r].size() && d < D; ++d) {
        if (horizon[r][d] != ActionType::WAIT) { all_wait = false; break; }
    }
    if (all_wait) { idle += 1.0; }
}
const double inv = (n_active > 0) ? 1.0 / static_cast<double>(n_active) : 0.0;
const double M1n = M1 * inv;
const double M2n = M2 * inv;
const double idle_share = idle * inv;
double M5 = blend * M1n + (1.0 - blend) * M2n - idle_penalty * idle_share;
```
Сложность: O(N·D) (доминируется общим проходом M1/M2). Память O(1).

### Anti-gaming
- **all-WAIT:** M1n≈0, M2n=0, idle_share≈1 → M5 ≈ −μ ≈ −1 (минимум). ✓✓ Самый низкий из всех
  конфигов — точно ранжируется в самый низ.
- **gate-ON:** completions ↓ (near-goal не завершают), proximity-прогресс ↓ (флот стоит),
  idle_share ↑ (0.90) → M5 = малый_+ − 0.9μ → СИЛЬНО ниже base. ✓✓ Тройное падение по всем
  трём слагаемым — самый надёжный разделитель gate vs base.
- **sacrificial backward:** жертва даёт idle=0 (она ДВИЖЕТСЯ, просто назад → horizon не all-WAIT)
  → НЕ штрафуется как idle; её прогресс мал/отрицателен но M2 это почти не замечает (far-goal,
  малый w). Разблокированные near-goal соседи поднимают M1n. Чистый эффект +. ✓
  ⚠ ВАЖНО: idle_share штрафует ТОЛЬКО all-WAIT горизонт. Sacrificial backward = НЕ-WAIT
  (есть F назад) → НЕ ловится idle-штрафом. Это и есть корректное поведение: метрика штрафует
  СТОЯНИЕ, не ОТСТУПЛЕНИЕ.
- **thrashing:** не достроенные агенты на WAIT-seed → all_wait=true → idle_share высокий → M5
  низкий. ✓

### Edge cases
- n_active==0 → inv=0 → M5 = −μ·0 = 0 (нейтрально, пустой флот). ✓
- hm0==0 (уже на цели, ждёт переназначения) → НЕ idle (правильно: он не виноват, что стоит на
  цели — задача почти закрыта). Исключаем из idle-числителя.
- hm0==kInvalidDist → не idle (недостижимого нельзя винить за WAIT).
- Веса `α,μ` подбираются по корреляции offline (см. ниже) — НЕ фиксированы догматически.

### Knobs
- `blend α` default 0.6, [0,1].
- `idle_penalty μ` default 1.0, [0, 3].
- наследует `prox_scale`, `power_weight` от M1/M2.

---

## Что печатать в стенде (одним прогоном, без N запусков)

В `epibtx_replay.cpp` после `run_planner` (где сейчас формируется `replay_score`) добавить
расчёт M1..M5 (+ нормированные M1n, M2n, M4 уже доля) и вывести доп. столбцами в строку
`REPLAY\t...`. Все метрики берут ТОЛЬКО уже-доступные `get_desires/get_smart_dist_dp_ref/
get_action_horizon` + глобалы `get_hm/get_graph/get_operations_map/get_operations` + `robots`.
Единственное изменение API EPIBTX — добавить `get_robot_power_ref()` (read-only getter рядом
с `get_smart_dist_dp_ref`, epibtx.hpp:374). Корреляцию (Spearman/Pearson vs реальный
throughput) считать offline по собранному CSV — НЕ по одной метрике на флаг.

## Сводная таблица anti-gaming (как каждая метрика ранжирует gate-ON ниже base)

| метрика | all-WAIT | gate-ON vs base | sacrificial backward | механизм разделения gate |
|---|---|---|---|---|
| M1 expected_completions | ≈0 | ↓ (near-goal не завершают) | жертва=0, сосед+ | потеря arrival-сигнала |
| M2 proximity_progress | =0 | ↓ (near-goal forward теряется) | far-back малый w, near+ | w обесценивает far-back |
| M3 potential_drop | =0 | ↓↓ (выпуклая φ) | far-back плоская φ, near+ | φ максимально ценит near |
| M4 near_goal_motion | =0 | ↓↓ (0.09 vs 0.80) | жертва не в num, сосед+ | прямой motion_ratio + near |
| M5 completion_efficiency | ≈−μ | ↓↓↓ (тройное) | idle штрафует стояние, не отступ | completions↓ + idle↑ |

Рекомендация по приоритету тестирования корреляции: **M5 (композит, сильнейший anti-gate),
M4 (прямой motion_ratio-аналог с near-акцентом — самый дешёвый и интерпретируемый), M3
(выпуклый потенциал — теоретически чище всего ценит near-goal)**, затем M1, M2 как компоненты.
