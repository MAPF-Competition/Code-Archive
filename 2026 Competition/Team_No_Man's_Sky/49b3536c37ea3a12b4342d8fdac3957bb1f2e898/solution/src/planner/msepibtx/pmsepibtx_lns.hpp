#pragma once

#include <environment/action_model.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// Parallel MSEPIBTX_LNS — портфолио-обёртка над MSEPIBTX_LNS.
//
// Запускает N инстансов MSEPIBTX_LNS в потоках, каждый поток получает
// собственную копию Robots и собственный seed (seed * (thr + 1) + const).
// Каждый поток ограничен общим end_time. После завершения всех потоков
// выбирается инстанс с максимальным cur_score, его get_action_horizon /
// get_desires экспортируются наружу.
//
// АРХИТЕКТУРА
//
//   1. MSEPIBTX_LNS внутри хранит Robots& — поэтому каждый поток должен
//      работать со своей копией Robots, иначе add_path / remove_path /
//      build_impl всех потоков будут гонять за одни и те же поля
//      Robot::node / Robot::move_phase.
//   2. used_pos / used_edge / agent_horizon / desired_op / concept_node —
//      это локальные поля каждого MSEPIBTX_LNS инстанса. Никаких shared
//      structures между потоками нет (в отличие от EPIBTX_LNS, где
//      smart_dist_dp / robot_desires могут быть пошарены).
//   3. seed внутри thread'а порождает permutation `order` и LNS-выборы;
//      разные seed → разные исследуемые регионы пространства решений.
//
// ВЫБОР ПОБЕДИТЕЛЯ
//
// best_score = -inf; for thr: if score[thr] > best_score → save action_horizon
// и desires этого потока. При полном тае выбирается самый ранний.
//
// Класс НЕ наследник MSEPIBTX_LNS: каждый поток требует собственного
// MSEPIBTX_LNS-объекта, а сам wrapper хранит только итоговые
// best_action_horizon / best_desires для запросов от bridge.
class PMSEPIBTX_LNS {

    Robots &robots;

    TimePoint end_time;

    uint32_t min_plan_steps;

    std::vector<uint32_t> initial_desires;

    std::vector<std::vector<ActionType>> best_action_horizon;

    std::vector<uint32_t> best_desires;

public:
    PMSEPIBTX_LNS(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                  uint32_t min_plan_steps);

    void solve(uint64_t seed);

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;
};

} // namespace straple
