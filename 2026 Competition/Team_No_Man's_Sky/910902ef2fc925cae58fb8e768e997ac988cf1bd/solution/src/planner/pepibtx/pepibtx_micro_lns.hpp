#pragma once

#include <environment/action_model.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>


namespace straple {

// PEPIBTX_MICRO_LNS — параллельный EPIBTX_LNS для per-tick режима (own portfolio
// в pepibtx_micro_lns.cpp). Предназначен для использования в run_micro_solver с
// per-tick бюджетом ~80ms (вместо ~1000ms для main_planner).
//
// Алгоритм:
//   1. Master запускает EPIBTX::solve() для построения shared smart_dist_dp +
//      robot_desires (один раз, не дублируется по threads).
//   2. Спавнит N=LORR_THREADS потоков.
//   3. Каждый thread:
//      - Создаёт локальную копию Robots.
//      - Использует shared smart_dist_dp + robot_desires (read-only).
//      - Запускает EPIBTX_LNS::parallel_solve(thread_seed) — random try_build
//        пока budget не кончился.
//      - Сохраняет cur_score + desires + actions.
//   4. Master выбирает thread с max score.
//
// Конструктор:
//   - operations: standard seed (обычно vector(N, 0)). Может быть inherited
//     desires в будущем (когда inheritance работает).
class PEPIBTX_MICRO_LNS {

    Robots &robots;

    TimePoint end_time;

    std::vector<ActionType> best_actions;

    std::vector<uint32_t> best_desires;

    // Optional inheritance state (empty if no inheritance).
    std::vector<uint32_t> inherited_desires_;
    std::vector<int> prev_loc_;
    std::vector<int> prev_ori_;

public:
    PEPIBTX_MICRO_LNS(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations);

    // Опциональная inheritance: передать prev tick desires + state snapshot.
    // Master в run_portfolio будет использовать их через try_apply_inherited()
    // после EPIBTX::solve(). Threads унаследуют через clone_state_from.
    PEPIBTX_MICRO_LNS(Robots &robots, TimePoint end_time,
                      const std::vector<uint32_t> &operations,
                      const std::vector<uint32_t> &inherited_desires,
                      const std::vector<int> &prev_loc,
                      const std::vector<int> &prev_ori);

    void solve(uint64_t seed);

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<ActionType> get_actions() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;
};

} // namespace straple
