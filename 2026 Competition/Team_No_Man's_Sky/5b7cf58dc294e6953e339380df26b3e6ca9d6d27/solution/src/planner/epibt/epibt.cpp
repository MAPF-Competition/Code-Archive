#include <planner/epibt/epibt.hpp>

#include <environment/heuristic_matrix.hpp>
#include <planner/epibt/operations_map.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <numeric>


namespace straple {
namespace {

[[nodiscard]] bool opsel_stats_enabled() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        const char *p = std::getenv("LORR_STRAPLE_OP_SELECT_STATS");
        enabled = (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
    }
    return enabled;
}

void log_opsel_stats_if_enabled(uint64_t run_considered, uint64_t run_accepted, uint64_t run_multi_skip) {
    if (!opsel_stats_enabled()) {
        return;
    }

    static uint64_t cum_considered = 0;
    static uint64_t cum_accepted = 0;
    static uint64_t cum_multi_skip = 0;

    cum_considered += run_considered;
    cum_accepted += run_accepted;
    cum_multi_skip += run_multi_skip;

    const double run_avg = (run_accepted > 0) ? static_cast<double>(run_considered) / static_cast<double>(run_accepted) : 0.0;
    const double run_skip_rate =
            (run_considered > 0) ? static_cast<double>(run_multi_skip) / static_cast<double>(run_considered) : 0.0;
    const double cum_avg = (cum_accepted > 0) ? static_cast<double>(cum_considered) / static_cast<double>(cum_accepted) : 0.0;
    const double cum_skip_rate =
            (cum_considered > 0) ? static_cast<double>(cum_multi_skip) / static_cast<double>(cum_considered) : 0.0;

    LOG(PLAN, DEBUG, "[straple_opsel_stats] planner=EPIBT",
        " run_considered=", run_considered,
        " run_accepted=", run_accepted,
        " run_multi_conflict_skip=", run_multi_skip,
        " run_avg_considered_per_accept=", run_avg,
        " run_multi_conflict_skip_rate=", run_skip_rate,
        " cum_considered=", cum_considered,
        " cum_accepted=", cum_accepted,
        " cum_multi_conflict_skip=", cum_multi_skip,
        " cum_avg_considered_per_accept=", cum_avg,
        " cum_multi_conflict_skip_rate=", cum_skip_rate);
}

} // namespace

bool EPIBT::validate_path(uint32_t r, uint32_t desired) const {
    ASSERT(0 <= r && r < robots.size(), 26, "invalid r");
    ASSERT(0 <= desired && desired < get_operations().size(), 27, "invalid desired");
    uint32_t node = robots[r].node;
    return oneshot_poses_path(node, desired)[0] > 0;
}

uint32_t EPIBT::get_used(uint32_t r) const {
    uint32_t answer = -1;

    const auto &poses_path = oneshot_poses_path(robots[r].node, desires[r]);
    for (uint32_t depth = 0; depth < get_config().planner.epibt.depth; depth++) {
        uint32_t to_pos = poses_path[depth];
        if (used_pos[to_pos][depth] != -1) {
            if (answer == -1) {
                answer = used_pos[to_pos][depth];
            } else if (answer != used_pos[to_pos][depth]) {
                return -2;
            }
        }
    }

    const auto &edges_path = oneshot_edges_path(robots[r].node, desires[r]);
    for (uint32_t depth = 0; depth < get_config().planner.epibt.depth; depth++) {
        uint32_t to_edge = edges_path[depth];
        if (used_edge[to_edge][depth] != -1) {
            if (answer == -1) {
                answer = used_edge[to_edge][depth];
            } else if (answer != used_edge[to_edge][depth]) {
                return -2;
            }
        }
    }
    return answer;
}

int64_t EPIBT::get_smart_dist_IMPL(uint32_t r, uint32_t desired) const {
    if (robots[r].is_disable()) {
        return desired;
    }

    const auto &path = oneshot_nodes_path(robots[r].node, desired);

    const uint32_t target = robots[r].target;

    int64_t dist = get_hm().get(path.back(), target);
    dist += get_config().planner.epibt.depth;
    for (uint32_t d = 0; d < get_config().planner.epibt.depth; d++) {
        if (get_graph().get_pos(path[d]).get_pos() == target) {
            dist = d;
            break;
        }
    }
    dist = dist * static_cast<int64_t>(get_operations().size()) - desired;
    return dist;
}

int64_t EPIBT::get_smart_dist(uint32_t r, uint32_t desired) const {
    return smart_dist_dp[r][desired];
}

void EPIBT::update_score(uint32_t r, uint32_t desired, int sign) {
    int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);
    cur_score += sign * diff * robot_power[r];
}

void EPIBT::add_path(uint32_t r) {
    ASSERT(0 <= r && r < robots.size(), 28, "invalid r");
    ASSERT(0 <= desires[r] && desires[r] < get_operations().size(), 29, "invalid desired");

    const auto &poses_path = oneshot_poses_path(robots[r].node, desires[r]);
    for (uint32_t depth = 0; depth < get_config().planner.epibt.depth; depth++) {
        uint32_t to_pos = poses_path[depth];
        ASSERT(to_pos < used_pos.size(), 30, "invalid to_pos");
        ASSERT(used_pos[to_pos][depth] == -1, 31, "already used");
        used_pos[to_pos][depth] = r;
    }

    const auto &edges_path = oneshot_edges_path(robots[r].node, desires[r]);
    for (uint32_t depth = 0; depth < get_config().planner.epibt.depth; depth++) {
        uint32_t to_edge = edges_path[depth];
        if (to_edge) {
            ASSERT(to_edge < used_edge.size(), 32, "invalid to_edge");
            ASSERT(used_edge[to_edge][depth] == -1, 33, "already used");
            used_edge[to_edge][depth] = r;
        }
    }

    update_score(r, desires[r], +1);
}

void EPIBT::remove_path(uint32_t r) {
    ASSERT(0 <= r && r < robots.size(), 34, "invalid r");
    ASSERT(0 <= desires[r] && desires[r] < get_operations().size(), 35, "invalid desired");

    const auto &poses_path = oneshot_poses_path(robots[r].node, desires[r]);
    for (uint32_t depth = 0; depth < get_config().planner.epibt.depth; depth++) {
        uint32_t to_pos = poses_path[depth];
        ASSERT(to_pos < used_pos.size(), 36, "invalid to_pos");
        ASSERT(used_pos[to_pos][depth] == r, 37, "invalid node");
        used_pos[to_pos][depth] = -1;
    }
    const auto &edges_path = oneshot_edges_path(robots[r].node, desires[r]);
    for (uint32_t depth = 0; depth < get_config().planner.epibt.depth; depth++) {
        uint32_t to_edge = edges_path[depth];
        if (to_edge) {
            ASSERT(to_edge < used_edge.size(), 38, "invalid to_edge");
            ASSERT(used_edge[to_edge][depth] == r, 39, "invalid edge");
            used_edge[to_edge][depth] = -1;
        }
    }
    update_score(r, desires[r], -1);
}

EPIBT::RetType EPIBT::build_impl(uint32_t r) {
    if (recursion_counter % 4 == 0 && get_now() >= end_time) {
        return RetType::REJECTED;
    }

    if (visited[r] != visited_counter) {
        visited_num[r] = 0;
    }
    visited_num[r]++;
    visited[r] = visited_counter;
    curr_visited[r] = visited_counter;

    uint32_t old_desired = desires[r];
    for (uint32_t desired: robot_desires[r]) {
        op_considered_run_++;
        desires[r] = desired;
        uint32_t to_r = get_used(r);
        if (to_r == -1) {
            op_accepted_run_++;
            add_path(r);
            return RetType::ACCEPTED;
        } else if (to_r == -2) {
            op_multi_conflict_skip_run_++;
        } else {
            ASSERT(0 <= to_r && to_r < robots.size(), 40, "invalid to_r: " + std::to_string(to_r));

            if (curr_visited[to_r] == visited_counter ||                                         // already build
                (visited[to_r] == visited_counter && visited_num[to_r] >= get_config().planner.epibt.revisit) ||// revisit limit
                robots[to_r].priority <= inheritance_priority                                    // priority inheritance
            ) {
                continue;
            }

            remove_path(to_r);
            add_path(r);

            recursion_counter++;
            RetType res = build_impl(to_r);
            if (res == RetType::ACCEPTED) {
                return res;
            } else if (res == RetType::REJECTED) {
                remove_path(r);
                add_path(to_r);
                desires[r] = old_desired;
                return res;
            }

            remove_path(r);
            add_path(to_r);
        }
    }

    desires[r] = old_desired;
    curr_visited[r] = 0;
    return RetType::FAILED;
}

void EPIBT::build(uint32_t r) {
    recursion_counter = 0;
    inheritance_priority = robots[r].priority;
    old_score = cur_score;
    remove_path(r);
    if (build_impl(r) != RetType::ACCEPTED) {
        add_path(r);
    }
}

EPIBT::EPIBT(Robots &new_robots, TimePoint end_time, const std::vector<uint32_t> &operations)
    : robots(new_robots), end_time(end_time), desires(operations), visited(robots.size()), visited_num(robots.size()), curr_visited(robots.size()) {

    {
        order.resize(robots.size());
        std::iota(order.begin(), order.end(), 0);
        std::stable_sort(order.begin(), order.end(), [&](uint32_t lhs, uint32_t rhs) {
            return robots[lhs].priority < robots[rhs].priority;
        });

        std::vector<int32_t> weight(robots.size());

        for (uint32_t i = 0; i < robots.size(); i++) {
            weight[order[i]] = i;
        }
        int32_t max_weight = robots.size() + 1;

        robot_power.resize(robots.size());
        for (uint32_t r = 0; r < robots.size(); r++) {
            double power = (max_weight - weight[r]) * 1.0 / max_weight;
            if (robots[r].is_disable()) {
                power = 0;
            }
            power = power * power;
            robot_power[r] = power;
        }

        std::stable_sort(order.begin(), order.end(), [&](uint32_t lhs, uint32_t rhs) {
            return std::tie(robot_power[lhs], lhs) > std::tie(robot_power[rhs], rhs);
        });
    }

    {
        const std::vector<uint32_t> value(get_config().planner.epibt.depth, static_cast<uint32_t>(-1));
        used_pos.assign(get_map().get_size(), value);
        used_edge.assign(get_graph().get_edges_size(), value);
    }

    // init smart_dist_dp
    {
        smart_dist_dp.resize(robots.size(), std::vector<int64_t>(get_operations().size()));

        for (uint32_t r = 0; r < robots.size(); r++) {
            for (uint32_t desired = 0; desired < get_operations().size(); desired++) {
                if (!validate_path(r, desired)) {
                    continue;
                }
                smart_dist_dp[r][desired] = get_smart_dist_IMPL(r, desired);
            }
        }
    }

    // init robot_desires
    {
        robot_desires.resize(robots.size());

        for (uint32_t r = 0; r < robots.size(); r++) {
            // (priority, desired)
            std::vector<std::pair<int64_t, uint32_t>> steps;
            for (uint32_t desired = 1; desired < get_operations().size(); desired++) {
                if (!validate_path(r, desired)) {
                    continue;
                }
                int64_t priority = get_smart_dist(r, desired);
                steps.emplace_back(priority, desired);
            }
            std::reverse(steps.begin(), steps.end());
            std::stable_sort(steps.begin(), steps.end());
            for (auto [priority, desired]: steps) {
                robot_desires[r].push_back(desired);
            }
        }
    }

    ASSERT(operations == desires, 41, "invalid desires");
    for (uint32_t r = 0; r < robots.size(); r++) {
        add_path(r);
    }
}

void EPIBT::solve() {
    op_considered_run_ = 0;
    op_accepted_run_ = 0;
    op_multi_conflict_skip_run_ = 0;

    visited_counter++;
    for (uint32_t r: order) {
        if (get_now() >= end_time) {
            break;
        }
        if (visited[r] != visited_counter) {
            build(r);
        }
    }

    log_opsel_stats_if_enabled(op_considered_run_, op_accepted_run_, op_multi_conflict_skip_run_);
}

double EPIBT::get_score() const {
    return cur_score;
}

std::vector<uint32_t> EPIBT::get_desires() const {
    return desires;
}

std::vector<ActionType> EPIBT::get_actions() const {
    std::vector<ActionType> answer(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        const auto &op = get_operations()[desires[r]];
        answer[r] = op[0];
    }
    return answer;
}

std::vector<std::vector<ActionType>> EPIBT::get_action_horizon() const {
    return expand_desires_to_action_horizon(desires);
}

} // namespace straple
