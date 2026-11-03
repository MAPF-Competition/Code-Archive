# EPIBTX4: direction-first перебор операций (+ опц. резервация целевой клетки)

**ЗАКРЫТО NEGATIVE (2026-07-02, planning-29).** Полный бенч по протоколу отгонян
(dense 2 прогона p64×t1 + fulfill p4×t16 c dup-baseline, 10k, обе опции отдельно,
плюс group-cap sweep как контр-эксперимент). Итог:
- dir-first: dense 2-run **−3.95%** (rand −5.6/−4.4% — вне шума), fulfill −1.3/−1.5%
  (когерентный знак при dup-спреде 0.1-0.2%). Механика: wait% +3пп — first-feasible
  перебор под контеншном выжирает худшие операции направления раньше почти-равной
  операции другого направления.
- target-reservation: fulfill **−6.6…−9.1%** на лучшем терпене гипотезы; agents_moving
  выше при finished ниже = over-reservation (объезды), тот же механизм, что убил
  per-tick модель (todo/09). Topology-gate не итерировали — минус структурный.
- group-cap (salvage-гипотеза «top-K направления + глобальный хвост ≈ EPIBTX»)
  ОПРОВЕРГНУТА и перевернула картину: cap1 **−29%**, cap2/3 −18% — cap форсирует
  РАННЕЕ переключение направления (свернуть вбок вместо очереди за лидером).
- **Вывод об оси: спектр eager-switch (cap1) ← plain EPIBTX (оптимум) → lazy-switch
  (dir-first). Глобальный smart_dist-порядок пула — локальный оптимум с двузначными
  стенками с обеих сторон. Порядок кандидатов в EPIBT-family — НЕ рычаг** (второе
  подтверждение после EPIBTX_ASTAR-паритета). fail-fast/PriorityField-связку не
  делаем — нет носителя (сам порядок проигрывает).
Таблицы: [`../planners/baselines_solvers.md`](../planners/baselines_solvers.md) секция
EPIBTX4; сырьё: `bench_results/epibtx4_direction_first_20260702/`. Код УДАЛЁН из
дерева после закрытия (тип, диспатч, target-reservation машинерия в базе EPIBTX,
benchmark.py-allowlist); реализация восстановима из истории planning-29 / PR #24.
- [`planner/epibtx4/epibtx4.hpp`](../../src/planner/epibtx4/epibtx4.hpp) — header-only наследник
  EPIBTX: `build_candidates` (виртуальный хук, механизм EPIBTX_ASTAR) переупорядочивает
  `robot_desires[r]` direction-first (группы по `first_move_pos`, порядок групп — по лучшему
  представителю, внутри — исходный smart_dist), lazy-кэш + `reset_candidate_cache`.
- Опция `LORR_EPIBTX4_TARGET_RESERVATION=1` (default-off): механизм в базе
  (`enable_target_reservation` / `used_target_[pos]` / `first_move_pos`) — чужой владелец
  целевой клетки = обычный блокер в `get_used`, метки в `add/remove_path` (owner-only
  release), full-refill в `clear()`; мягкий старт (сев без меток); multi_conflict/bargaining
  выключаются. Во флагмане флаг мёртв (взводится только подклассом).
- Регистрация полная (enum в конец перед NUM — без сдвига to_string-индексов; dispatch
  wrapper + persistent-round c op_inherit warm-start; `planner_is_epibt_family` ✓).
- Тест-протокол ниже актуален; сначала смоук rand-A, затем dense p64t1 + fulfill p4t16.

## Идея (юзер)
Полная копия EPIBTX, но рекурсия перебирает по-другому: для агента сначала перебираем
**направление** — в какую соседнюю клетку он хочет шагнуть, — и только потом операции,
которые с этим согласуются (реально ведут в эту клетку); как операция идёт дальше — не важно.
Опционально: агент при этом **резервирует целевую клетку** глобально — одна клетка на агента,
без разделения по depth.

## Что есть по коду
- Рекурсия: `EPIBTX::build_impl(r)` ([`epibtx/epibtx_build.cpp:135`](../../src/planner/epibtx/epibtx_build.cpp)) —
  плоский цикл по `build_candidates(r)` (обёртка над `robot_desires[r]`); `desires[r] = desired`;
  `get_used(r)` ([`epibtx/epibtx.cpp:382`](../../src/planner/epibtx/epibtx.cpp)) → −1 свободно /
  id блокера / −2 мульти-конфликт; вытеснение блокера через `remove_path`/`add_path`
  (`:483`/`:561`) + рекурсивный `build_impl(to_r)`.
- Операции: `Operation = std::vector<ActionType>` ([`epibt/operations.hpp:12`](../../src/planner/epibt/operations.hpp)),
  пул `get_operations()` ([`epibt/operations.cpp:142`](../../src/planner/epibt/operations.cpp)),
  глубина = `planner.epibt.depth` (обычно 3). Пер-робот: `robot_desires[r]` — отфильтрованный и
  отсортированный по smart_dist список op-индексов ([`epibtx/epibtx.hpp:148`](../../src/planner/epibtx/epibtx.hpp),
  `init_robot_desires`); пути операций `local_op_nodes_/edges_/poses_` (`epibtx.hpp:126-132`).
- «Клетка первого шага» операции нигде не материализована отдельно: её даёт первый FORWARD
  (операции с префиксом из поворотов/wait стоят на месте до него). Достаётся из
  `op_poses_path` / `for_each_op_reservation` (`epibtx.cpp:166`) — первая позиция ≠ старт.
- Резервация сейчас: `used_pos[pos][depth]` / `used_edge[edge][depth]`
  (`epibtx.hpp:156-160`), `reservation_mode_ = 0` — индекс по op-depth.

## Что делать
1. **Прекомпьют группировки.** На init: карта `op → first_move_cell_delta`
   (E/S/W/N/STAY; STAY для чистых wait/rotate-цепочек). В `init_robot_desires` дополнительно
   собрать `robot_desires_by_dir[r][5]` — списки op-индексов по направлениям, каждый уже
   отсортирован по smart_dist (один стабильный проход по `robot_desires[r]`).
2. **Двухуровневая рекурсия.** В копии `build_impl`: внешний цикл — направления, упорядоченные
   по лучшей (min smart_dist) операции направления; внутренний — операции этого направления.
   Семантику visited/revisit/consider НЕ менять — меняется только порядок перебора. Бонус
   fail-fast: если целевая клетка направления занята невытесняемым — срезать всё направление
   одним used-чеком, не перебирая его операции.
3. **Опция: глобальная резервация целевой клетки.** Отдельный вектор `used_target[pos]`
   (agent id, без depth): выбрав направление, агент резервирует first_move_cell; копия
   `get_used` дополнительно чекает `used_target`. ⚠ Риск over-reservation — ровно то, что
   убило per-tick модель ([`09_tick_param_wait.md`](09_tick_param_wait.md), память
   [[project_tick_reservation_dead]]): лишние запреты душат поток на open-картах. Строго
   отдельным env-флагом, default-off, замер отдельно от п.2.
4. **Регистрация типа** (чек-лист, всё обязательно):
   - enum `PlannerType` ([`environment/info.hpp:31+`](../../src/environment/info.hpp));
   - `planner_type_to_string` / `string_to_planner_type` ([`environment/info.cpp`](../../src/environment/info.cpp));
   - диспатч DEFAULT + owned-инстансы ([`planner/planner_dispatch.cpp`](../../src/planner/planner_dispatch.cpp),
     ветки как у EPIBTX `:916`) и `epibtx_persistent_round` для STEP (`:866+`, сохранить
     persistent-reuse; единый диспатч во всех PlannerMode — память [[feedback_unified_planner_dispatch]]);
   - **`planner_is_epibt_family()`** ([`bridge/shared_env_bridge.cpp:292`](../../src/bridge/shared_env_bridge.cpp)) —
     без этого операции не инициализируются и планер даёт 0 finished (уже наступали).
   - Имя: `EPIBTX2` занят (`info.hpp:141` — параметризуемая модель коллизий), `EPIBTX3` занят
     negative-ресёрчем param-wait (PR #13, ветка `planning-14`) — брать **EPIBTX4**.

## Гипотеза ценности
Направление стабильнее конкретной операции: (а) меньше ветвление — неудача входа в клетку
означает неудачу всех операций направления, их можно срезать разом; (б) осмысленнее push —
блокер точно знает, какую клетку его просят освободить; (в) точка расширения для
направленных эвристик (guidance/DHM по направлениям, задачи [18](18_orz_vein_guidance.md)/[19](19_fulfill_corridor_flow.md)).

## Тест-протокол
Стандарт: simple/tunel/dense `--parallel 64 --threads 1`, fulfill-A/B `--parallel 4 --threads 16`,
10k тиков, реальный delay, GG ENABLE; vs EPIBTX и EPIBTX_LNS по
[`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md). Сначала п.2 (порядок) отдельно,
потом п.3 (резервация) отдельно — эффекты не смешивать.
