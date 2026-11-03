# Improvement audit — EPIBT core + planner dispatch

Область: `solution/src/planner/epibt/` (epibt, epibt_lns, pepibt_lns, operations,
operations_map, deadlock_force_rotate, plan_stats), `planner_dispatch.cpp`,
`planner_metrics.hpp`. Анализ ТОЛЬКО — код не менялся. Верификация по коду
(тела функций, вызовы, default-значения config). Где уверенность < 8/10 — явно
помечено.

Контекст для приоритизации (verified по `config.hpp:1280-1303`): флагман =
`EPIBTX_LNS` + `PlannerMode::STEP`. В STEP-режиме `plan_paths_impl` выходит на
`planner_dispatch.cpp:1204` ДО `plan_paths_epibt_family` — планер дёргает
executor (`executor_dispatch.cpp`), а НЕ bridge-путь этого файла. Значит:
- Баги в `plan_paths_epibt_family` / `temp_grid` / `model.step` бьют только
  `PlannerMode::DEFAULT` (бенч-прогоны EPIBT/MSEPIBTX в sync, S-track форсит
  `planner=DEFAULT` но там наш солвер вообще не работает).
- Плейн `EPIBT`/`EPIBT_LNS`/`PEPIBT_LNS` — НЕ флагман (старая undirected-edge
  модель; флагман — EPIBTX directed-6-edge). Их находки ниже severity, но они
  диспатчатся и бенчатся.
- `EPIBTX_TICK(_MICRO)` / `MSEPIBTX*` используют общий
  `deadlock_force_rotate.hpp` и `operations.cpp` из этой области — баги там
  достают submission-семейство (#9..#12 на MSEPIBTX).

Дубли с `readme/planners/improve.md` / `todo.md` исключены: per-action (не
per-tick) reservation model EPIBT там описана как фича (EPIBTX_TICK fix), не
повторяю.

---

## BUG / CORRECTNESS

### [MEDIUM] EPIBTX_TICK: dispatch зовёт `solve()` дважды → deadlock-счётчики тикают 2× за планинг-шаг
- **file:** `planner_dispatch.cpp:896` и `:907` (`[](auto &s){ s.solve(); s.solve(); }`),
  тело — `epibtx/epibtx_tick.cpp:639-654` + `compute_deadlock_force_rotate`
  (`epibt/deadlock_force_rotate.hpp:64-80`).
- `EPIBTX_TICK::solve()` в КОНЦЕ КАЖДОГО вызова дёргает
  `compute_deadlock_force_rotate(robots, first_actions, epibtx_tick_deadlock_state())`.
  Внутри безусловно `state.consec_all_wait++` (или reset) и для каждого агента
  `state.consec_wait_per_agent[r]++` (или reset). `epibtx_tick_deadlock_state()`
  — process-static (`epibtx_tick.cpp:609-610`), persistent между планинг-шагами.
- Диспатч для `EPIBTX_TICK` и `EPIBTX_TICK_MICRO` вызывает `solve()` **дважды**
  подряд (двухпроходная доводка). Второй `solve()` снова инкрементит те же
  persistent-счётчики → за ОДИН планинг-шаг они продвигаются на 2 вместо 1.
- **why:** пороги `all_wait_threshold=5` / `per_agent_threshold=100`
  (`deadlock_force_rotate.hpp:47-48`) рассчитаны «N тиков подряд». При 2×-rate
  force-rotate срабатывает примерно вдвое раньше по реальным тикам (для all-wait:
  >5 → реально ~3 планинг-шага). Это меняет тайминг анти-deadlock эвристики
  относительно standalone-режима, где `solve()` зовётся один раз. Для
  per-agent-stuck ещё хуже: счётчик копится 2×, но сбрасывается только при
  не-WAIT first_action — на стабильном заторе порог 100 достигается за ~50
  планинг-шагов вместо 100.
- **уверенность 8/10:** двойной вызов и инкремент — verified по коду; «вдвое
  раньше» — прямое следствие. Что именно деградирует (раньше force-rotate
  обычно НЕ вредит) — не мерил, поэтому severity MEDIUM, не HIGH. EPIBTX_TICK
  не флагман (improve.md: «реализованы, не сабмичены»).
- **suggestion:** вынести `compute_deadlock_force_rotate` из `solve()` в
  отдельный метод (напр. `apply_deadlock_override()`), вызывать его РОВНО один
  раз после последнего `solve()` в диспатче; либо в диспатче для TICK-планеров
  звать `s.solve()` один раз + явный `s.finalize_deadlock()`. Так counters
  тикают ровно раз на планинг-шаг.

### [LOW] `compute_deadlock_force_rotate`: all-disabled флот даёт ложный all-wait и копит `consec_all_wait`
- **file:** `epibt/deadlock_force_rotate.hpp:56-68`.
- `all_wait` инициализируется `true`; цикл скипает disabled (`continue`) и
  ломается только на non-WAIT у НЕ-disabled. Если ВСЕ агенты disabled
  (priority==-1, бывает на старте/между задачами при пустом пуле), цикл ни разу
  не выставит `all_wait=false` → `state.consec_all_wait++` каждый тик.
- **why:** force-rotate потом не сработает (`agent_forceable` false для всех
  disabled, `forced` остаётся -1, ранний return на :116-118 НЕ сбрасывает
  `consec_all_wait` — сброс только на ветке выбора forced :158). Счётчик растёт
  безгранично; как только появится ≥1 active агент в WAIT — порог уже превышен,
  возможен немедленный «ложный» force-rotate первого подходящего агента.
- **уверенность 7/10:** логика verified; реальность «весь флот disabled
  несколько тиков подряд» зависит от сценария (редко, но на старте до раздачи
  задач возможно). Низкий impact.
- **suggestion:** считать all-wait только если есть хотя бы один не-disabled
  агент: добавить флаг `any_active`; при `!any_active` не инкрементить
  `consec_all_wait` (или сбрасывать).

### [LOW] EPIBT: мёртвая ветка `available_operation_depth` маскирует отсутствие depth-gate
- **file:** `epibt/epibt.cpp:191` (`if (get_operation_depth(desired) > available_operation_depth) continue;`),
  поле — `epibt/epibt.hpp:21` (`uint32_t available_operation_depth = -1;`).
- `available_operation_depth` инициализируется `-1` (UINT32_MAX) и НИКОГДА не
  присваивается заново в EPIBT (grep по area — только сравнение). Значит ветка
  всегда false (`get_operation_depth(...) <= UINT32_MAX`), т.е. depth-фильтр
  операций мёртв.
- **why:** не баг исполнения (поведение корректно — все ops рассматриваются),
  но это остаток механизма (в EPIBTX поле тоже есть и тоже не присваивается,
  `epibtx.cpp:1488`). Либо фича не дореализована (depth-ограничение по бюджету),
  либо ветку надо убрать. Сейчас это лишний branch в hot-loop build_impl на
  каждый desired (микро, но на 10k агентов × ~50 ops × backtracking — заметно
  предсказуемо-false).
- **уверенность 9/10.**
- **suggestion:** либо удалить мёртвую ветку и поле (если depth-gate не нужен),
  либо реализовать его (idea: anytime-сужение горизонта op при дефиците
  бюджета — рассматривать сначала короткие ops). Помечено как расширение
  «прунинг операций» из improve.md под новым углом (budget-aware op-gate).

---

## PERF

### [MEDIUM] DEFAULT-mode: `temp_grid_from_shared_env` пишет+читает temp-файл с диска НА КАЖДЫЙ планинг-шаг
- **file:** `planner_dispatch.cpp:593-594` (epibt_family), также `:248-249`
  (tfog_pibt), `:498-499` (causal); тело — `bridge/bridge_action_convert.cpp:54-81`.
- `temp_grid_from_shared_env` создаёт временный `.map`-файл в
  `temp_directory_path()`, построчно пишет всю карту (`rows×cols` символов),
  затем `Grid grid(path_str)` ПАРСИТ его с диска, затем `fs::remove`. Это
  делается на КАЖДОМ вызове `plan_paths_epibt_family` (раз на планинг-шаг в
  `PlannerMode::DEFAULT`).
- **why:** карта неизменна в пределах сценария. На fulfill/iron (rows×cols до
  ~3.4M клеток) это мегабайты записи+чтения+парсинга на диск каждый планинг-шаг.
  `Grid` нужен только для `ActionModelWithRotate model` (см. находку ниже —
  в horizon-пути его результат вообще отбрасывается). Чистый I/O-оверхед в
  планер-бюджете. Не на флагман-пути (STEP), но бьёт все DEFAULT-mode бенчи
  EPIBT/MSEPIBTX/causal и TFOG.
- **уверенность 9/10:** disk-I/O verified по коду; «каждый шаг» — из того, что
  это локальная переменная в теле функции, вызываемой раз на планинг-шаг.
- **suggestion:** построить `Grid` ОДИН раз (lazy-static / член bridge-state,
  ключ = (rows,cols,map-hash)) и переиспользовать; ещё лучше — конструктор
  `Grid` из in-memory `env->map` без файла (добавить overload `Grid(rows, cols,
  const vector<int>& map)`), чтобы вообще убрать filesystem из планер-пути.

### [LOW] DEFAULT-mode horizon-путь: `model.step()` гоняется ради санитайза, который потом отбрасывается
- **file:** `planner_dispatch.cpp:703` (`(void)model.step(roll, lo_actions, tick);`)
  → `:724-725` (`fill_plan_from_epibt_horizon(epibt_action_horizon, ...)`).
- `ActionModelWithRotate::step` модифицирует `lo_actions` in-place: заменяет
  коллизионные действия на W (`inc/ActionModel.h:23` non-const ref; тело
  `ActionModel.cpp:769-790` `actions[i] = decided_actions[i]`). В horizon-ветке
  план строится из `epibt_action_horizon` (raw EPIBT), а санитайзнутый
  `lo_actions` идёт ТОЛЬКО в `log_wait_replacements_if_enabled` (диагностика).
- **why:** для корректного EPIBT-плана first-primitives уже collision-free
  (reservation table), поэтому step-санитайз — no-op по результату; но сам
  `model.step` (рекурсивный resolve по всем N агентам + box-bins +
  `result_states`) гоняется ВСЕГДА. В DEFAULT-mode это лишняя O(N)-работа на
  планинг-шаг чисто ради лога. (В rolling-family ветке :721-723 результат
  step используется — там корректно.)
- **уверенность 8/10:** что результат step в horizon-ветке не используется для
  плана — verified; что санитайз там no-op для валидного EPIBT — следует из
  reservation-инварианта (но это допущение о корректности EPIBT, поэтому LOW,
  не «удалить безусловно»).
- **suggestion:** в horizon-ветке гонять `model.step` только при включённом
  wait-replacement-логе (`log_wait_replacements_if_enabled` уже env-gated —
  пробросить тот же гейт на сам step). Связано с находкой выше: уберёт и нужду
  в `Grid` на horizon-пути, если step выключен.

### [LOW] `OperationsMap` хранит 3 полных Path-вектора на (node × operation) — память O(nodes × ops × depth)
- **file:** `epibt/operations_map.hpp:13-20`, ctor `operations_map.cpp:50-58`.
- `map_nodes` / `map_edges` / `map_poses` — каждый
  `vector<vector<Path>>[node][op]`, Path = `vector<uint32_t>` длины depth.
  Итого 3 × nodes_size × ops_size × depth × 4B + per-vector overhead.
- **why:** на больших картах nodes_size = 4F (≈ 4×cells). iron F≈2.2M →
  nodes≈8.9M; ops_size (depth=3) ~40-50; depth=3 → 3×8.9M×45×3×4B ≈ 14 GB+
  только на это (плюс `vector<Path>` header'ы — ещё ×N). На сервере 125 GiB
  влезает, но это значимая статическая аллокация, дублирующая `Graph::to_node`/
  `to_edge` (через них всё это вычислимо). `get_*_path` — горячий путь
  (get_used / add_path / smart_dist), но он бьёт по `[node][op][depth]` —
  cache-miss-тяжёлый из-за вложенных vector'ов (двойная индирекция).
- **уверенность 7/10:** размерность verified; что это «слишком» — зависит от
  карты (на флагман-EPIBTX используется своя `forward_edges6`, не этот класс;
  плейн-EPIBT с этим классом на iron в DEFAULT — узкое место по RAM+cache).
- **suggestion:** (а) хранить как flat `vector<uint32_t>` с индексацией
  `[(node*ops + op)*depth + d]` (один аллок, cache-friendly, убирает per-Path
  header); (б) либо вычислять путь на лету из `Graph` (depth=3 — дёшево), сэкономив
  всю структуру. Под флагом/замер: плейн-EPIBT не флагман.

---

## RISK / FRAGILITY

### [MEDIUM] EPIBT_LNS::parallel_solve игнорирует приоритет старта (rnd-агент), теряет priority-inheritance гейт
- **file:** `epibt/epibt_lns.cpp:110-117` (`parallel_solve`), сравнить с
  `try_build` :43-67 (нет `robots[to_r].priority <= inheritance_priority` гейта,
  в отличие от EPIBT::build_impl :208).
- В `EPIBT_LNS::try_build` (LNS-вариант) push-гейт НЕ содержит проверку
  `priority <= inheritance_priority` (есть только curr_visited / revisit). То
  есть LNS-проход может вытеснять агента с ЛЮБЫМ приоритетом (включая более
  «достойного»), полагаясь только на `consider()` (score не упал). Это by-design
  для LNS (рандом-рестарты улучшают глобальный score), НО `parallel_solve`
  стартует с `rnd.get(0, robots.size()-1)` без учёта `order`/power — и работает
  на КОПИИ robots в каждом потоке (`pepibt_lns.cpp:29` `local_robots = robots`).
- **why:** для 1 агента (`robots.size()==1`) `rnd.get(0, 0)` ок;
  но потенциальный edge — `robots.size()==0`: `rnd.get(0, robots.size()-1)` =
  `rnd.get(0, UINT32_MAX)` (т.к. `robots.size()-1` для uint32 == 4294967295).
  Затем `try_build(r)` с r из [0, UINT32_MAX] → `remove_path(r)` →
  `ASSERT(0 <= r && r < robots.size())` (epibt.cpp:155) поймает (assert id 34),
  но это loud-crash на пустом флоте, а не graceful. `solve()` (не parallel)
  обёрнут циклом `while get_now()<end_time` и тоже звал бы build на пустом
  order (пустой цикл — ок). parallel_solve — НЕ защищён от N==0.
- **уверенность 7/10:** N==0 (ноль агентов) на eval вряд ли (есть
  verify_agents_connected), но это формально UB-граница uint-underflow →
  out-of-range rnd → assert. PEPIBT_LNS не флагман.
- **suggestion:** в начале `parallel_solve` / `PEPIBT_LNS::solve`
  `if (robots.size()==0) return;`. Аналогично проверить остальные `rnd.get(0,
  robots.size()-1)` на underflow при N==0 (grep по семейству).

### [LOW] EPIBT scoring может переполниться при суммировании по большому флоту — проверить headroom
- **file:** `epibt/epibt.cpp:124-127` (`update_score`), :116 (`dist*ops_size`).
- `cur_score` (double) аккумулирует `sign*diff*robot_power[r]`, где `diff` =
  `get_smart_dist(r,0) - get_smart_dist(r,desired)`, а smart_dist =
  `int64 dist * ops_size - desired`. На iron HM до ~2.2M, ops_size~45 →
  smart_dist до ~10^8, diff до ~10^8, × power (≤1.0) × 10k агентов → |cur_score|
  до ~10^12. Double mantissa 53 бита (~9×10^15) — пока headroom есть.
- **why:** не баг сейчас, но `cur_score` — double, а diff целочисленный
  большой; при росте ops_size (depth=4+) или карт больше iron возможна потеря
  точности в `consider()` (`old_score - 1e-6 <= cur_score`,
  `epibt_lns.cpp:11-16`): при |score|~10^12 epsilon 1e-6 теряется в floating
  noise (ULP при 10^12 ≈ 2×10^-4 >> 1e-6) → `consider()` фактически сравнивает
  с нулевым допуском, иногда принимает строго-равные/чуть-хуже планы как
  улучшение (или наоборот). Это не «корректность движения», а качество LNS-фильтра.
- **уверенность 6/10:** headroom-расчёт verified; реальный эффект на throughput
  — гипотеза (нужен замер epsilon-чувствительности). Помечено как «проверить».
- **suggestion:** держать score в `int64_t` (всё слагаемые целые, кроме
  robot_power — но power можно вынести как целочисленный вес/ранг) ИЛИ
  масштабировать epsilon относительно |score| (`old_score*(1-rel_eps)`). EPIBTX
  использует ту же схему (`epibtx_lns.cpp` — проверить там же).

### [LOW] `init_operations` shift-closure: молчаливая хрупкость при изменении `verify_operation`
- **file:** `epibt/operations.cpp:193-218` (`get_operation_next` лямбда +
  `FAILED_ASSERT(25)`).
- `get_operation_next(ABC)=BCW` ищет сдвинутую op в пуле; если её нет →
  `FAILED_ASSERT`. Пул должен быть замкнут под left-shift+WAIT-pad. Любое
  изменение `verify_operation` (фильтров) может это сломать → init-crash для
  ВСЕХ планеров, использующих `get_operation_next` (MSEPIBTX #9..#12,
  EPIBTX_MICRO/TICK — verified grep'ом).
- **why:** loud-fail (не silent), но связь «правка фильтра ops → краш
  submission-флагмана MSEPIBTX на старте» неочевидна из места правки.
- **уверенность 8/10.**
- **suggestion:** добавить unit-инвариант (или comment-ссылку прямо в
  `verify_operation`): «любой фильтр обязан сохранять shift-closure пула, иначе
  get_operation_next упадёт». Альтернатива — fallback в `get_operation_next`:
  при отсутствии точного shift искать ближайшую по trajectory op вместо краша.

---

## FEATURE / IDEA (throughput)

### [LOW→MED] EPIBT/EPIBTX: tie на priority (== HM-distance) блокирует взаимное вытеснение равноудалённых агентов
- **file:** `epibt/epibt.cpp:208` (гейт `robots[to_r].priority <=
  inheritance_priority`), priority задаётся как distance в
  `bridge/bridge_state_convert.cpp:213-223` (`robot.priority = d`, d = Σ HM по
  waypoint-цепочке).
- Priority = целочисленная HM-дистанция → у многих агентов она СОВПАДАЕТ
  (особенно на плотных open-rand, где толпа на одинаковом расстоянии от целей).
  Гейт `<=` запрещает вытеснять агента с РАВНЫМ приоритетом → равноудалённые
  агенты не могут уступить друг другу в build_impl, ход откатывается в WAIT
  (это согласуется с диагнозом improve.md «priority-gate queue-block», но там
  угол — inheritance ≤; здесь конкретно про массовые ties из-за целочисленной
  дистанции-приоритета).
- **why:** на open-rand 37% (потолок из autoresearch_iter1) много genuine
  queuing именно из-за неразрешимых ties; deadlock_force_rotate спасает только
  глобальный all-wait, не локальные ties.
- **уверенность 6/10:** механизм verified; что tie-break даст throughput —
  гипотеза (autoresearch уже пробовал inter-pass yield → flat). Новый угол:
  не yield, а tie-break САМОГО priority вторичным ключом (напр. дробная часть
  HM по реальному пути, или stuck-счётчик), чтобы ties стали строгим порядком
  и вытеснение разблокировалось.
- **suggestion:** ввести составной приоритет `(d, secondary)` где secondary
  детерминированно различает равноудалённых (agent_id уже есть в order-сорте,
  но НЕ в inheritance-гейте). Под флагом, default-off, гейт по типу карты
  `*_RANDOM_ONLY`. Замер на rand-C (самый чувствительный).

### [LOW] PEPIBT_LNS: первый поток дублирует main-результат, портфель не дедуплицирует seed
- **file:** `epibt/pepibt_lns.cpp:13-56`.
- `main` (EPIBT_LNS) решается на `best_desires`, кладётся в `results_pack[0]`,
  затем `launch_threads(threads)` — каждый поток с `rnd(seed*(thr+1)+const)`
  решает с НУЛЯ от того же `best_desires`. Поток thr=0 стартует с тем же seed-базисом,
  что main уже отработал → высокая вероятность повтора траектории поиска
  (трата одного worker'а на ~дубликат main).
- **why:** портфель из `threads` воркеров эффективно даёт `threads-1`
  независимых рестартов (один ~дублирует main). На малых budget/малых картах
  это заметная доля бюджета.
- **уверенность 6/10:** «дубликат» вероятностный (rnd-shuffle разный), но
  стартовая точка идентична. Низкий impact, PEPIBT_LNS не флагман.
- **suggestion:** не запускать main отдельно ИЛИ дать main другой seed-базис,
  чтобы все `threads` воркеров покрывали разные регионы. Дёшево.

---

## Сводка для оркестратора (severity desc)

| # | sev | cat | file | суть |
|---|-----|-----|------|------|
| 1 | MED | bug | epibtx_tick.cpp:639 ↔ dispatch:896 | double-solve → deadlock counters 2×/step |
| 2 | MED | perf | bridge_action_convert.cpp:54 (dispatch:593) | temp .map файл на диск каждый планинг-шаг (DEFAULT) |
| 3 | MED | risk | epibt_lns.cpp:110 | parallel_solve N==0 → uint underflow в rnd.get |
| 4 | MED→ | feat | epibt.cpp:208 | priority-ties (=HM dist) блокируют вытеснение |
| 5 | LOW | bug | deadlock_force_rotate.hpp:56 | all-disabled флот копит consec_all_wait |
| 6 | LOW | bug | epibt.cpp:191 | мёртвая ветка available_operation_depth |
| 7 | LOW | perf | dispatch:703 | model.step-санитайз отбрасывается в horizon-ветке |
| 8 | LOW | perf | operations_map.hpp:13 | 3× vector<vector<Path>> память/cache |
| 9 | LOW | risk | epibt.cpp:124 | double score epsilon при |score|~10^12 |
| 10| LOW | risk | operations.cpp:193 | shift-closure молчаливая хрупкость |
| 11| LOW | feat | pepibt_lns.cpp:13 | поток-0 портфеля дублирует main |
