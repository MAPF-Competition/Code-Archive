#pragma once

#include <utils/time.hpp>

#include <cstdint>
#include <unordered_map>
#include <vector>


namespace straple {

// Traffic-Flow Optimization для MSEPIBTX-family planners.
//
// Концепция: до основного MSEPIBTX-solve строим для каждого агента
// path-prefix к его текущему target через iterated best-response:
//
//   for iter in 0..N_agents × iter_multiplier:
//     r = iter % N_agents          # round-robin
//     traffic -= paths_[r]
//     paths_[r] = A*(start[r] → target[r], edge_cost = 1 + cw × traffic[next])
//     traffic += paths_[r]
//
// Результат: каждый агент имеет path-prefix, в сумме которые
// аппроксимируют user-equilibrium на congested map. MSEPIBTX
// `get_smart_dist_IMPL` использует path как hint: operation, первая
// клетка которой попадает на paths_[r], получает alignment bonus.
//
// Файлы:
//  - .hpp: API (compute, get_path, get_alignment_bonus).
//  - .cpp: A* search, iterated best-response loop.
//
// Globals:
//  - get_traffic_flow() — singleton instance (per-process).
// Скретч A* для compute_one_path (generation-based reset closed-set). Выведен из
// thread_local в явный параметр, чтобы параллельная перестройка presence-guide
// держала ПУЛ тёплых скретчей (по одному на воркера) и не реаллоцировала
// nodes_size×5 массивов на каждом цикле (на orz ~78 МБ/поток при spawn-per-call).
struct TflowAStarScratch {
    std::vector<uint32_t> g_score;
    std::vector<uint32_t> cell_len;
    std::vector<uint32_t> came_from_node;
    std::vector<uint8_t> came_from_action;
    std::vector<uint32_t> closed_gen;
    uint32_t cur_gen = 0;
    // Frank-Wolfe self-exclusion: собственный старый путь агента (cell→count) для
    // вычитания из traffic-blend (per-worker, race-free).
    std::unordered_map<uint32_t, uint32_t> own_count;
};

class TrafficFlow {
public:
    TrafficFlow() = default;

    // Compute paths для всех агентов через iterated best-response.
    // start_cells[r] / target_cells[r] — 1-based cell pos (как у Position::get_pos()).
    // Если target_cells[r] == 0 → agent disabled, путь не строится.
    //
    //   prefix_size — длина path (число cells, включая start)
    //   iter_multiplier — total_iter = N_agents × multiplier
    //   congestion_weight — edge_cost = 1 + cw × traffic[next_cell]
    //   deadline — крайний момент времени; iterated loop прерывается при достижении
    //
    // INCREMENTAL across calls: paths_/traffic_/tail_to_goal_ ПЕРСИСТЯТ между
    // вызовами compute(). Перестраивается guide-path только для "dirty" агентов
    // (сменивших goal, без кэшированного пути, или соскользнувших с префикса);
    // clean-агенты сохраняют свой кэшированный путь и вклад в traffic_. Это
    // снижает steady-state стоимость с O(N) до O(goal-changes) ≪ N и наполняет
    // поле постепенно за первые несколько boundary'ев под STEP-бюджет.
    //
    // Full-reset (полная переинициализация всех путей) происходит, если число
    // агентов N изменилось с прошлого вызова, либо был reset()/первый вызов.
    //
    // start_cells[r] / target_cells[r] — 1-based cell pos (как у Position::get_pos()).
    // target_cells[r] == 0 → agent disabled, его путь очищается.
    //
    //   prefix_size — длина path (число cells, включая start)
    //   iter_multiplier — total_iter = N_agents × multiplier (для FW polish-прохода)
    //   congestion_weight — edge_cost = 1 + cw × traffic[next_cell]
    //   deadline — крайний момент; dirty-rebuild прерывается при достижении
    //              (оставшиеся dirty-агенты доберутся на следующем boundary).
    void compute(const std::vector<uint32_t> &start_cells,
                 const std::vector<uint32_t> &target_cells,
                 uint32_t prefix_size,
                 uint32_t iter_multiplier,
                 uint32_t congestion_weight,
                 uint32_t edge_congestion_weight,
                 TimePoint deadline,
                 bool use_dhm = false,
                 int tick = -1);

    // Путь агента r как последовательность cells (1-based). paths_[r][0] = start_cells[r].
    // Если agent disabled или compute не успел построить — пустой vector.
    [[nodiscard]] const std::vector<uint32_t> &get_path(uint32_t r) const;

    // Multi-step alignment score: считаем, сколько consecutive cells op'а
    // совпадают с paths_[r], **начиная** от op_start_cell (текущей клетки агента).
    //
    // Алгоритм:
    //   1. Найти s_idx — первый индекс в paths_[r] (в окне lookahead), где
    //      paths_[r][s_idx] == op_start_cell. Если не найден → 0 (off-path).
    //   2. Идти по op_cells; пропускать ROTATE/WAIT (op_cells[d] == prev_cell);
    //      на каждом forward-шаге проверить paths_[r][s_idx+1+score] == op_cells[d].
    //      Если да — score++; если нет — break (op отклонился).
    //
    // Returns: число F-шагов op, совпавших с path. Op `[R,R,F]` где F вдоль
    // path → 1. Op `[F,F,F]` все вдоль path → 3. Op `[F]` не вдоль path → 0.
    //
    // Используется в MSEPIBTX::get_smart_dist_IMPL: dist −= λ × score.
    [[nodiscard]] int32_t get_alignment_score(uint32_t r,
                                               uint32_t op_start_cell,
                                               const std::vector<uint32_t> &op_cells,
                                               uint32_t lookahead_cells) const;

    // Off-path penalty: Manhattan-расстояние до ближайшей клетки paths_[r] в
    // окне lookahead, capped at `cap`. Возвращает [0..cap].
    //   0 — end_cell лежит на path.
    //   k — end_cell на (k cells манхэттен) от nearest path cell.
    //   cap — далеко или не нашли (paths_[r] пустой).
    //
    // Семантика для MSEPIBTX: agents off-path получают signal "приближайся
    // к path". Idea 2 из tflow_review.md. Используется как:
    //   dist += λ_off × penalty
    // т.е. **штраф** за op, у которого end_cell отдалён от path. Чем ближе
    // op к path — тем меньше штраф → planner предпочитает.
    //
    // NB: Manhattan игнорирует walls. Для maze/room (узкие коридоры с
    // wall'ами) даёт false-positive низкий penalty через стены. На rand-*
    // и warehouse open-areas — корректнее.
    [[nodiscard]] uint32_t get_off_path_penalty(uint32_t r,
                                                 uint32_t end_cell,
                                                 uint32_t lookahead_cells,
                                                 uint32_t cap) const;

    // Path-aware distance "через ближайший cell пути" — аналог
    // DefaultPlanner::get_dist_2_path (Chen AAAI'24, heuristics.cpp:171).
    // Формула:
    //   dist_via_path(end_node, r, target_pos) =
    //       min over i in [0..len(p[r])): HM(end_node, p[r][i])
    //                                     + (len − 1 − i)        # hops по path до конца префикса
    //                                     + tail_to_goal[r]      # HM(node(p[r].back), target_pos)
    // tail_to_goal[r] кэшируется per call (один lookup per agent).
    // Возвращает min по всем i; если path[r] пустой или unreachable —
    // HeuristicMatrix::kInvalidDist.
    //
    // Семантика: для агента r минимальная "стоимость попасть в end_node, а
    // затем выйти к target по path[r]". Если end_node на path → low cost
    // (HM=0 для path-cell + togo + tail). Если далеко off-path → high cost.
    // Подмена baseline HM этой метрикой даёт сильный bias к path даже
    // когда обычная HM указывает на крюк (alignment_bonus в аддитивной
    // версии слишком слаб для warehouse 500-cell paths).
    [[nodiscard]] uint32_t get_dist_via_path(uint32_t r,
                                               uint32_t end_node,
                                               uint32_t target_pos) const;

    [[nodiscard]] bool is_ready() const {
        return ready_;
    }

    // Локальный congestion-сигнал (mode-3 guide, без ribbon-следования):
    // traffic_at(cell) = #guide-путей через cell.
    [[nodiscard]] uint32_t traffic_at(uint32_t cell) const {
        return cell < traffic_.size() ? traffic_[cell] : 0u;
    }

    // Read-only доступ к рассчитанному состоянию — для снятия immutable-снимка
    // фоновым EpibtxTrafficFlowService после compute() (single-thread copy-out).
    [[nodiscard]] const std::vector<std::vector<uint32_t>> &paths_ref() const {
        return paths_;
    }
    [[nodiscard]] const std::vector<uint32_t> &tail_to_goal_ref() const {
        return tail_to_goal_;
    }
    [[nodiscard]] const std::vector<uint32_t> &last_targets_ref() const {
        return last_targets_;
    }
    [[nodiscard]] const std::vector<uint32_t> &traffic_ref() const {
        return traffic_;
    }
    // Поле присутствия (весь traffic flow) для дампа в out.json: presence_[cell] —
    // затухающая плотность агентов. Пусто в best-response режиме.
    [[nodiscard]] const std::vector<float> &presence_ref() const {
        return presence_;
    }
    // Направленный предсказанный поток: traffic_in_[cell·4+dir] = #guide-путей,
    // входящих в cell в направлении dir. Источник anticipatory-слагаемого
    // DynamicGraphGuidance (rebuild_penalty на worker'е после compute() — тот же
    // поток, read-only). Пустой, пока compute() не отработал.
    [[nodiscard]] const std::vector<uint32_t> &traffic_in_ref() const {
        return traffic_in_;
    }

    void reset();

private:
    // Walls-only A* на physical 4-connected графе.
    // h(pos, target) = max(Manhattan, get_hm()) — admissible.
    // edge_cost(from, to, dir) = 1
    //     + congestion_weight × traffic_[to]
    //     + edge_congestion_weight × traffic_in_[to][opposite_dir]
    // (penalty за headon: idea 6 из tflow_review.md). edge_cw=0 отключает
    // directed traffic component.
    // Возвращает path как cells (1-based), включая start. Length <= prefix_size + 1.
    // Если target недостижим — возвращает пустой vector.
    // own_path (Frank-Wolfe self-exclusion): при traffic-blend вычесть собственный
    // старый путь агента из traffic_ (агент не избегает сам себя). nullptr → без
    // вычитания (best-response Jacobi/init).
    std::vector<uint32_t> compute_one_path(uint32_t start_pos,
                                           uint32_t target_pos,
                                           uint32_t prefix_size,
                                           uint32_t congestion_weight,
                                           uint32_t edge_congestion_weight,
                                           TflowAStarScratch &scratch,
                                           const std::vector<uint32_t> *own_path = nullptr);

    // Обновить presence_ (decay ×decay + deposit по позициям агентов, diamond-
    // разлёт радиуса radius, ×falloff/кольцо). Stamp-gate по tick: поле меняется
    // ровно раз на реальный тик (tick<0 → каждый вызов). Ленивая пересборка
    // diamond-ядра при смене radius/falloff.
    void update_presence(const std::vector<uint32_t> &start_cells, int tick,
                         uint32_t radius, double falloff, double deposit,
                         double decay);

    // Presence-режим compute(): обновить поле присутствия и перестроить guide-
    // пути dirty-агентов одиночным A* (edge-cost по presence_, без iterated
    // best-response). Clean-агенты сохраняют кэшированный путь.
    void compute_presence(const std::vector<uint32_t> &start_cells,
                          const std::vector<uint32_t> &target_cells,
                          uint32_t prefix_size, double presence_weight,
                          TimePoint deadline, int tick);

    std::vector<std::vector<uint32_t>> paths_;     // [r] → sequence of cells
    std::vector<uint32_t> traffic_;                 // [cell_pos] → count агентов проходящих
    // Directed traffic: traffic_in_[cell * 4 + dir] = #agents входящих в cell
    // из направления dir (т.е. движущихся в направлении dir). dir convention:
    //   0=EAST (+col), 1=SOUTH (+row), 2=WEST (-col), 3=NORTH (-row).
    // Используется для headon-penalty: A* штрафует edge into npos с opposite_dir.
    std::vector<uint32_t> traffic_in_;

    // Кэш HM-расстояний для get_off_path_penalty: end_cell → min over path[r] of
    // HM.get(end_cell_node, p_i). Без кэша 10-30s на план (HM ~100ns × 12M calls).
    // С кэшем O(1) amortized после первого touch'а end_cell. Sparse hashmap —
    // память растёт линейно с числом unique end_cells (обычно <agent_count).
    mutable std::vector<std::unordered_map<uint32_t, uint32_t>> off_path_cache_;
    // tail_to_goal_[r] — pre-computed HM(node(path.back, *), target_pos) для
    // каждого агента, заполняется в compute() после Phase 2. Используется в
    // get_dist_via_path как const-readable константа. Read-only после
    // compute → thread-safe для parallel-портфельного планировщика
    // (PMSEPIBTX_LNS). kInvalidDist означает "tail недоступен / target
    // unreachable" — get_dist_via_path тогда возвращает kInvalidDist
    // (caller fallback на baseline HM).
    std::vector<uint32_t> tail_to_goal_;
    // last_targets_[r] — target cell-pos агента r на прошлом вызове compute().
    // Используется для incremental dirty-detection: агент dirty, если target
    // сменился (goal moved) или путь пуст (не построен). DRIFT (start ушёл с
    // префикса) НЕ делает агента dirty (см. compute()). Пустой last_targets_ ⇒
    // первый вызов после reset() ⇒ full-reset путь. Размер == N после init.
    // last_starts_ коммитится поагентно, но его per-element значения сейчас не
    // читаются (drift-check выключен) — держим для size-симметрии с targets.
    std::vector<uint32_t> last_targets_;
    std::vector<uint32_t> last_starts_;
    // Источник эвристики для compute_one_path A*: false → HM (admissible,
    // default, поведение MSEPIBTX-ветки неизменно), true → DHM congestion-aware
    // (get_dynamic_hm row_dist, fallback HM). Ставится в compute(use_dhm).
    bool use_dhm_source_ = false;

    // ── Presence-heatmap источник congestion (tflow_presence) ────────────────
    // presence_[cell] — затухающая (×decay/тик) сумма присутствия агентов с
    // diamond-разлётом. Когда use_presence_source_=true, compute_one_path берёт
    // congestion из presence_ (× presence_weight_) вместо best-response traffic_.
    std::vector<float> presence_;
    bool use_presence_source_ = false;
    double presence_weight_ = 0.0;
    int last_presence_tick_ = -1;
    // Тик последней перестройки guide[a] — ключ сортировки «обновляем самых старых»
    // (rolling по свежести). -1 = ни разу не строился.
    std::vector<int> last_rebuilt_tick_;
    // Скретч best-response (single-thread compute) и пул скретчей для параллельной
    // перестройки presence-guide (по одному на воркера, тёплые между циклами).
    TflowAStarScratch br_scratch_;
    std::vector<TflowAStarScratch> presence_scratch_;
    // Прекомпьют diamond-ядра разлёта: offset (dr,dc) и вес кольца (falloff^ring).
    std::vector<int32_t> presence_kernel_dr_;
    std::vector<int32_t> presence_kernel_dc_;
    std::vector<float> presence_kernel_w_;
    uint32_t presence_kernel_radius_ = 0;
    double presence_kernel_falloff_ = -1.0;

    // ── BadField (tflow_bad): EMA-поле «плохого хождения» (WAIT/stuck) ──────────
    // bad_[cell] — затухающая сумма плохих клеток (агент стоял/застрял), diamond-
    // разлёт. A* и congestion избегают исторически-проблемных зон. Механика — копия
    // presence (свой kernel/decay/tick). Веса/деп берутся из config.tflow_bad_*.
    std::vector<float> bad_;
    double bad_weight_ = 0.0;
    int last_bad_tick_ = -1;
    std::vector<int32_t> bad_kernel_dr_;
    std::vector<int32_t> bad_kernel_dc_;
    std::vector<float> bad_kernel_w_;
    uint32_t bad_kernel_radius_ = 0;
    double bad_kernel_falloff_ = -1.0;
    double traffic_weight_ = 0.0;  // вес TrafficField в edge-cost A* (tflow_traffic_weight)

    // Для быстрого поиска "is pos on path[r], at which index": position_to_path_idx_[r][pos]
    // выполняем через linear scan path (paths_[r] обычно ≤ 50 cells, scan ОК).
    bool ready_ = false;

public:
    // Обновить BadField: ×decay + deposit в diamond(radius) по «плохим» клеткам
    // (позиции агентов в WAIT/stuck). Механика идентична update_presence.
    void update_bad(const std::vector<uint32_t> &bad_cells, int tick, uint32_t radius,
                    double falloff, double deposit, double decay);
    [[nodiscard]] const std::vector<float> &bad_ref() const {
        return bad_;
    }
};

// Global singleton — компилит compute() один раз перед planner-cycle, MSEPIBTX
// читает paths через get_traffic_flow().get_path(r) / get_alignment_bonus.
[[nodiscard]] TrafficFlow &get_traffic_flow();

} // namespace straple
