#pragma once

#include <planner/msepibtx/msepibtx.hpp>
#include <utils/randomizer.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// MSEPIBTX_LNS_ALLSTEPS — честная реализация "сначала полный solve, затем
// LNS на ВСЕХ шагах" через rewind/replay tail-phase.
//
// АРХИТЕКТУРА
//
// 1. Полный base solve (MSEPIBTX::solve(), без LNS hook'а — наследник
//    НЕ переопределяет on_step_after_build, базовый класс делает no-op).
//    После solve все агенты на last_step (через прокат tail_phase).
//
// 2. Post-cycle LNS, действительно работающий на всех step ∈ [0, min_plan_steps):
//    - cursor = last_step (текущая позиция reservation-table state)
//    - while now < end_time:
//        random k ∈ [0, min_plan_steps)
//        // Rewind/replay чтобы попасть в state «right after build_phase(k),
//        // before tail_phase(k)»:
//        if cursor != k: rewind_to(k);   // full reset + re-add по order
//        // (replay_forward_to через run_tail_phase используется отдельно,
//        //  чтобы продвинуть cursor вперёд после destroy/repair)
//        // На step k агенты с агент_active_step[r] == k имеют активные окна
//        // на [k, k+op_len-1]. Можем делать destroy/repair.
//        random agent r из active с agent_active_step[r] == k
//        random K ∈ {1, 2, 3}
//        old_score = cur_score
//        destroy + try_build_at → consider() → accept/reject
//
// 3. В конце: replay forward от cursor до last_step чтобы агенты были
//    синхронизированы (для get_action_horizon()).
//
// КОРРЕКТНОСТЬ rewind:
//
// rewind_to(target) НЕ инвертирует tail_phase по шагам (build_phase необратимо
// переписывает reservation table). Вместо этого: полный сброс used_pos /
// used_edge / agent_horizon + agent_active_step = -1, затем prepare_step(target)
// и повторный add_path для всех активных агентов по `order` с их текущими
// desired_op[r][target]. concept_node[r][target] уже лежит в массиве (выставлен
// tail_phase'ами шагов 0..target-1). См. msepibtx_lns_allsteps.cpp::rewind_to.
// replay_forward_to(target) продвигает cursor вперёд последовательными
// run_tail_phase(cursor..target-1).
//
// КОРРЕКТНОСТЬ destroy/repair:
//
// На state «after build_phase(k), before tail_phase(k)»:
// - agent_active_step[r] == k для всех синхронизированных r
// - reservation table содержит окна [k, k+op_len-1] всех агентов
// - try_build на (r, k) работает аналогично in-loop LNS (как в MSEPIBTX_LNS)
//   — destroy + cascade поиск альтернатив с consider() accept-проверкой
//
// После accept на step k, при последующем replay forward через tail_phase'ы,
// все downstream concept_node, desired_op, brons автоматически обновятся
// в соответствии с новым desired_op[r][k].
class MSEPIBTX_LNS_ALLSTEPS : public MSEPIBTX {
private:
    Randomizer rnd;

    uint32_t lns_iters = 0;
    uint32_t lns_accepted = 0;

    // Текущая позиция cursor — на каком step установлен reservation-table state.
    // После полного MSEPIBTX::solve(), cursor = min_plan_steps - 1 (last_step).
    // run_post_lns манипулирует cursor через rewind_to/replay_to.
    uint32_t cursor_step = 0;

    std::vector<uint32_t> active_robot_indices;
    std::vector<uint8_t> in_current_iteration;

    double old_score = 0;

    struct MultiDestroyEntry {
        uint32_t robot_id;
        uint32_t old_desired;
    };
    std::vector<MultiDestroyEntry> destroy_entries;

    void rewind_to(uint32_t target_step);
    void replay_forward_to(uint32_t target_step);

    [[nodiscard]] uint32_t pick_random_agent_at_step(uint32_t step);

    [[nodiscard]] bool consider() const;

    RetType try_build_at(uint32_t r, uint32_t step, uint32_t &counter, bool multi_mode);

    bool repair_single_agent_at(uint32_t r, uint32_t step);
    bool repair_multi_agents_at(uint32_t k, uint32_t step);

public:
    MSEPIBTX_LNS_ALLSTEPS(Robots &robots, TimePoint end_time,
                          const std::vector<uint32_t> &operations,
                          uint32_t min_plan_steps);

    // PMSEPIBTX_LNS9 вызывает MSEPIBTX::solve() на master-thread'е, клонирует
    // state в N-1 других солверов и затем запускает run_post_lns(seed) на
    // каждом потоке параллельно. Master сам должен установить cursor_step
    // = min_plan_steps - 1 через init_cursor() перед run_post_lns.
    void init_cursor() { cursor_step = min_plan_steps - 1; }

    // Запускает только post-cycle LNS (без base solve). Предполагает, что
    // state уже после полного solve и cursor_step установлен (через init_cursor
    // или через clone_state_from).
    void run_post_lns(uint64_t seed);

    // Single-thread debug entry: full solve + post-cycle LNS.
    void solve(uint64_t seed);
};

} // namespace straple
