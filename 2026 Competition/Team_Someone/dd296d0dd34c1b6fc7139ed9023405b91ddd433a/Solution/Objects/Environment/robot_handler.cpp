#include <Objects/Environment/robot_handler.hpp>

#include <Objects/Basic/assert.hpp>
#include <Objects/Environment/graph.hpp>
#include <Objects/Environment/heuristic_matrix.hpp>

#include <algorithm>

bool Robot::is_disable() const {
    ASSERT((priority == -1) == !target, "invalid disable");
    return priority == -1;
}

RobotsHandler::RobotsHandler(uint32_t agents_num) : robots(agents_num) {
}

void RobotsHandler::update(const SharedEnvironment &env) {
    ASSERT(env.curr_states.size() == robots.size(), "invalid sizes");
    for (uint32_t r = 0; r < robots.size(); r++) {
        const State &state = env.curr_states[r];
        Position pos(state.location + 1, state.orientation);
        ASSERT(pos.is_valid(), "invalid position");

        robots[r].node = get_graph().get_node(pos);
        robots[r].target = 0;
        robots[r].priority = -1;

        const int task_id = env.curr_task_schedule[r];
        auto task_it = env.task_pool.find(task_id);
        if (task_it == env.task_pool.end()) {
            continue;
        }

        const Task &task = task_it->second;
        ASSERT(task.idx_next_loc < static_cast<int>(task.locations.size()), "invalid task progress");

        const uint32_t target = task.locations[task.idx_next_loc] + 1;
        ASSERT(0 < target && target < get_map().get_size(), "invalid target");

        uint32_t remaining_dist = 0;
        uint32_t node = robots[r].node;
        for (int i = task.idx_next_loc; i < static_cast<int>(task.locations.size()); i++) {
            const uint32_t to_pos = task.locations[i] + 1;
            remaining_dist += get_hm().get(node, to_pos);
            node = get_graph().get_node(Position(to_pos, 0));
        }

        robots[r].target = target;
        robots[r].priority = remaining_dist;
    }
}

const Robot &RobotsHandler::get_robot(uint32_t r) const {
    ASSERT(r < robots.size(), "invalid r");
    return robots[r];
}

const std::vector<Robot> &RobotsHandler::get_robots() const {
    return robots;
}

uint32_t RobotsHandler::size() const {
    return robots.size();
}

RobotsHandler &get_robots_handler() {
    static RobotsHandler rh;
    return rh;
}
