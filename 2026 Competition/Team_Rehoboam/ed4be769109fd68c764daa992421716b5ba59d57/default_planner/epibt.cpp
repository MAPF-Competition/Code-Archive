#include "epibt.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <deque>
#include <limits>
#include <numeric>
#include <sstream>
#include <unordered_map>

#include "evaluation_map_switches.h"
#include "heuristics.h"
#include "pibt.h"
#include "utils.h"

namespace DefaultPlanner {

namespace {

constexpr int EPIBT_MAX_DEPTH = 4;
constexpr int NO_CONFLICT = -1;
constexpr int MULTI_CONFLICT = -2;

using Operation = std::array<Action, EPIBT_MAX_DEPTH>;

struct OperationPath
{
    bool valid = false;
    int effective_depth = EPIBT_MAX_DEPTH;
    int score = std::numeric_limits<int>::max();
    std::array<int, EPIBT_MAX_DEPTH> locations{};
    std::array<int, EPIBT_MAX_DEPTH> orientations{};
    std::array<int, EPIBT_MAX_DEPTH> edges{};
};

std::vector<Operation> load_operations_for_depth(int max_depth)
{
    static const std::vector<std::string> operation_pool_strs = {
        "17 WWW RRF RWF CWF WWF RFW CFW WFW RFF CFF FWW WFF FRF FCF FWF FFW FFF",
        "48 WWWW RRWF RWWF CWWF WWWF RRFW RWFW CWFW WWFW RRFF RFWW RWFF CFWW CWFF WFWW WWFF "
        "RFRF RFCF CFRF CFCF RFWF CFWF WFRF WFCF FWWW WFWF FRRF RFFW CFFW FRWF FCWF FWWF WFFW "
        "RFFF CFFF FRFW FCFW FWFW WFFF FRFF FCFF FFWW FWFF FFRF FFCF FFWF FFFW FFFF"
    };

    assert(max_depth == 3 || max_depth == 4);
    std::stringstream input(operation_pool_strs.at(max_depth - 3));
    int num = 0;
    input >> num;
    std::vector<Operation> operations;
    operations.reserve(num);
    for (int i = 0; i < num; i++)
    {
        std::string encoded;
        input >> encoded;
        encoded.resize(EPIBT_MAX_DEPTH, 'W');
        Operation operation{};
        for (int d = 0; d < EPIBT_MAX_DEPTH; d++)
        {
            const char action = encoded[d];
            if (action == 'F')
                operation[d] = Action::FW;
            else if (action == 'R')
                operation[d] = Action::CR;
            else if (action == 'C')
                operation[d] = Action::CCR;
            else
                operation[d] = Action::W;
        }
        operations.push_back(operation);
    }
    return operations;
}

int operation_effective_depth(const Operation& operation)
{
    int depth = EPIBT_MAX_DEPTH;
    while (depth > 0 && operation[depth - 1] == Action::W)
        depth -= 1;
    return std::max(3, depth);
}

int movement_direction(const SharedEnvironment* env, int from, int to)
{
    if (env == nullptr || from == to)
        return -1;
    const int diff = to - from;
    if (diff == 1)
        return 0;
    if (diff == env->cols)
        return 1;
    if (diff == -1)
        return 2;
    if (diff == -env->cols)
        return 3;
    return -1;
}

int next_location_for_orientation(const SharedEnvironment* env, int location, int orientation)
{
    if (orientation == 0)
        return location + 1;
    if (orientation == 1)
        return location + env->cols;
    if (orientation == 2)
        return location - 1;
    return location - env->cols;
}

State simulate_single_action(const State& state, Action action, const SharedEnvironment* env)
{
    State next = state;
    next.timestep = state.timestep + 1;

    if (action == Action::CR)
    {
        next.orientation = (state.orientation + 1) % 4;
        return next;
    }
    if (action == Action::CCR)
    {
        next.orientation = (state.orientation + 3) % 4;
        return next;
    }
    if (action != Action::FW)
        return next;

    const int next_loc = next_location_for_orientation(env, state.location, state.orientation);
    if (next_loc >= 0 &&
        next_loc < static_cast<int>(env->map.size()) &&
        validateMove(state.location, next_loc, env))
    {
        next.location = next_loc;
    }
    return next;
}

std::array<int, EPIBT_MAX_DEPTH> empty_owner_array()
{
    std::array<int, EPIBT_MAX_DEPTH> value{};
    value.fill(-1);
    return value;
}

bool has_active_goal(const SharedEnvironment* env, int agent)
{
    return env != nullptr &&
           agent >= 0 &&
           agent < static_cast<int>(env->goal_locations.size()) &&
           !env->goal_locations[agent].empty();
}

class MazeEPIBT
{
public:
    MazeEPIBT(SharedEnvironment* env,
              TrajLNS& lns,
              const std::vector<double>& local_priority,
              int max_depth,
              const TimePoint& deadline)
        : env_(env),
          lns_(lns),
          local_priority_(local_priority),
          max_depth_(max_depth),
          deadline_(deadline),
          operations_(load_operations_for_depth(max_depth)),
          operation_depth_(operations_.size(), 3),
          desires_(env->num_of_agents, 0),
          visited_(env->num_of_agents, 0),
          disabled_(env->num_of_agents, true),
          target_location_(env->num_of_agents, -1),
          robot_priority_(env->num_of_agents, std::numeric_limits<int>::max()),
          robot_power_(env->num_of_agents, 0.0),
          order_(env->num_of_agents, 0),
          op_paths_(env->num_of_agents, std::vector<OperationPath>(operations_.size())),
          robot_desires_(env->num_of_agents)
    {
        assert(max_depth_ == 3 || max_depth_ == 4);
        build_edge_index();
        build_robot_model();
        build_order();
        build_operation_paths();
        used_pos_.assign(env_->map.size(), empty_owner_array());
        used_edge_.assign(edge_count_, empty_owner_array());
        for (int agent = 0; agent < env_->num_of_agents; agent++)
            add_path(agent);
    }

    std::vector<Action> solve()
    {
        for (available_depth_ = 3; available_depth_ <= max_depth_; available_depth_++)
        {
            for (int launch = 0; launch < 2; launch++)
            {
                visited_counter_ += 1;
                for (int agent : order_)
                {
                    if (std::chrono::steady_clock::now() >= deadline_)
                        break;
                    epibt_steps_ += 1;
                    if (visited_[agent] != visited_counter_)
                        build(agent);
                }
            }
        }

        std::vector<Action> actions(env_->num_of_agents, Action::W);
        for (int agent = 0; agent < env_->num_of_agents; agent++)
            actions[agent] = select_action(agent);
        return actions;
    }

private:
    enum class RetType {
        FAILED,
        ACCEPTED,
        REJECTED,
    };

    SharedEnvironment* env_;
    TrajLNS& lns_;
    const std::vector<double>& local_priority_;
    int max_depth_;
    TimePoint deadline_;

    std::vector<Operation> operations_;
    std::vector<int> operation_depth_;
    std::vector<int> desires_;
    std::vector<unsigned int> visited_;
    std::vector<bool> disabled_;
    std::vector<int> target_location_;
    std::vector<int> robot_priority_;
    std::vector<double> robot_power_;
    std::vector<int> order_;
    std::vector<std::vector<OperationPath>> op_paths_;
    std::vector<std::vector<int>> robot_desires_;
    std::vector<std::array<int, EPIBT_MAX_DEPTH>> used_pos_;
    std::vector<std::array<int, EPIBT_MAX_DEPTH>> used_edge_;
    std::unordered_map<std::uint64_t, int> edge_index_;
    mutable std::unordered_map<int, std::vector<int>> state_heuristic_cache_;

    unsigned int visited_counter_ = 1;
    int available_depth_ = 3;
    int edge_count_ = 0;
    int epibt_steps_ = 0;

    std::uint64_t edge_key(int a, int b) const
    {
        const int lo = std::min(a, b);
        const int hi = std::max(a, b);
        return (static_cast<std::uint64_t>(static_cast<unsigned int>(lo)) << 32) |
               static_cast<unsigned int>(hi);
    }

    void build_edge_index()
    {
        for (int location = 0; location < static_cast<int>(env_->map.size()); location++)
        {
            std::vector<int> neighbors;
            getNeighborLocs(&lns_.neighbors, neighbors, location);
            for (int next : neighbors)
            {
                const std::uint64_t key = edge_key(location, next);
                if (edge_index_.find(key) == edge_index_.end())
                    edge_index_[key] = edge_count_++;
            }
        }
    }

    int lookup_edge(int from, int to) const
    {
        if (from == to)
            return -1;
        const auto it = edge_index_.find(edge_key(from, to));
        assert(it != edge_index_.end());
        return it->second;
    }

    int state_index(int location, int orientation) const
    {
        return location * 4 + orientation;
    }

    const std::vector<int>& state_heuristic_table(int target) const
    {
        auto it = state_heuristic_cache_.find(target);
        if (it != state_heuristic_cache_.end())
            return it->second;

        const int inf = std::numeric_limits<int>::max() / 4;
        std::vector<int> dist(static_cast<int>(env_->map.size()) * 4, inf);
        std::deque<std::pair<int, int>> open;

        for (int orientation = 0; orientation < 4; orientation++)
        {
            const int index = state_index(target, orientation);
            dist[index] = 0;
            open.emplace_back(target, orientation);
        }

        while (!open.empty())
        {
            const auto [location, orientation] = open.front();
            open.pop_front();
            const int base_index = state_index(location, orientation);
            const int base_dist = dist[base_index];

            const int prev_cr_orientation = (orientation + 3) % 4;
            const int prev_ccr_orientation = (orientation + 1) % 4;
            const int cr_index = state_index(location, prev_cr_orientation);
            const int ccr_index = state_index(location, prev_ccr_orientation);
            if (dist[cr_index] > base_dist + 1)
            {
                dist[cr_index] = base_dist + 1;
                open.emplace_back(location, prev_cr_orientation);
            }
            if (dist[ccr_index] > base_dist + 1)
            {
                dist[ccr_index] = base_dist + 1;
                open.emplace_back(location, prev_ccr_orientation);
            }

            const int prev_location = location - next_location_for_orientation(env_, 0, orientation);
            if (prev_location >= 0 &&
                prev_location < static_cast<int>(env_->map.size()) &&
                validateMove(prev_location, location, env_))
            {
                const int fw_index = state_index(prev_location, orientation);
                if (dist[fw_index] > base_dist + 1)
                {
                    dist[fw_index] = base_dist + 1;
                    open.emplace_back(prev_location, orientation);
                }
            }
        }

        auto inserted = state_heuristic_cache_.emplace(target, std::move(dist));
        return inserted.first->second;
    }

    int state_heuristic(int location, int orientation, int target) const
    {
        if (target < 0)
            return std::numeric_limits<int>::max() / 4;
        assert(location >= 0 && location < static_cast<int>(env_->map.size()));
        assert(orientation >= 0 && orientation < 4);
        const auto& dist = state_heuristic_table(target);
        return dist[state_index(location, orientation)];
    }

    void build_robot_model()
    {
        for (int agent = 0; agent < env_->num_of_agents; agent++)
        {
            if (!has_active_goal(env_, agent))
                continue;

            disabled_[agent] = false;
            target_location_[agent] = env_->goal_locations[agent].front().first;

            int total_dist = 0;
            int current = env_->start_states[agent].location;
            for (const auto& goal : env_->goal_locations[agent])
            {
                total_dist += get_h(env_, current, goal.first);
                current = goal.first;
            }
            robot_priority_[agent] = total_dist;
        }
    }

    void build_order()
    {
        std::iota(order_.begin(), order_.end(), 0);
        std::stable_sort(order_.begin(), order_.end(), [&](int lhs, int rhs) {
            if (disabled_[lhs] != disabled_[rhs])
                return !disabled_[lhs] && disabled_[rhs];
            if (robot_priority_[lhs] == robot_priority_[rhs])
                return lhs < rhs;
            return robot_priority_[lhs] < robot_priority_[rhs];
        });

        const int max_weight = env_->num_of_agents + 1;
        std::vector<int> weight(env_->num_of_agents, 0);
        for (int rank = 0; rank < env_->num_of_agents; rank++)
            weight[order_[rank]] = rank;

        for (int agent = 0; agent < env_->num_of_agents; agent++)
        {
            double power = static_cast<double>(max_weight - weight[agent]) /
                           static_cast<double>(max_weight);
            if (disabled_[agent])
                power = 0.0;
            robot_power_[agent] = power * power;
        }

        std::stable_sort(order_.begin(), order_.end(), [&](int lhs, int rhs) {
            if (robot_power_[lhs] == robot_power_[rhs])
                return lhs < rhs;
            return robot_power_[lhs] > robot_power_[rhs];
        });
    }

    int compute_path_score(int agent,
                           int operation_id,
                           const Operation& operation,
                           const OperationPath& path) const
    {
        if (disabled_[agent])
            return operation_id;

        const int target = target_location_[agent];
        assert(target >= 0);
        int dist = state_heuristic(path.locations[path.effective_depth - 1],
                                   path.orientations[path.effective_depth - 1],
                                   target);

        const int last_action_index = max_depth_ - 1;
        if (operation[last_action_index] == Action::W)
        {
            const int probe_loc = path.locations[last_action_index - 1];
            const int probe_orientation = path.orientations[last_action_index - 1];
            dist = std::min(dist, state_heuristic(probe_loc, probe_orientation, target));

            State probe_state(probe_loc, probe_orientation, -1);
            const State turn_right = simulate_single_action(probe_state, Action::CR, env_);
            const State turn_left = simulate_single_action(probe_state, Action::CCR, env_);
            dist = std::min(dist, state_heuristic(turn_right.location, turn_right.orientation, target));
            dist = std::min(dist, state_heuristic(turn_left.location, turn_left.orientation, target));

            if (operation[last_action_index - 1] == Action::W)
            {
                const State second_right = simulate_single_action(turn_right, Action::CR, env_);
                const State second_left = simulate_single_action(turn_left, Action::CCR, env_);
                dist = std::min(dist, state_heuristic(second_right.location, second_right.orientation, target));
                dist = std::min(dist, state_heuristic(second_left.location, second_left.orientation, target));
            }
        }

        for (int depth = 0; depth < EPIBT_MAX_DEPTH; depth++)
        {
            if (path.locations[depth] == target)
            {
                dist = -depth;
                break;
            }
        }

        return dist * 50 - operation_id;
    }

    void build_operation_paths()
    {
        for (int operation_id = 0; operation_id < static_cast<int>(operations_.size()); operation_id++)
            operation_depth_[operation_id] = operation_effective_depth(operations_[operation_id]);

        for (int agent = 0; agent < env_->num_of_agents; agent++)
        {
            if (disabled_[agent])
                continue;

            std::vector<std::pair<int, int>> ranked_desires;
            for (int operation_id = 0; operation_id < static_cast<int>(operations_.size()); operation_id++)
            {
                OperationPath path = simulate_operation(agent, operation_id, operations_[operation_id]);
                op_paths_[agent][operation_id] = path;
                if (!path.valid || operation_id == 0)
                    continue;
                ranked_desires.emplace_back(path.score, operation_id);
            }

            std::stable_sort(ranked_desires.begin(), ranked_desires.end(),
                             [](const auto& lhs, const auto& rhs) {
                                 if (lhs.first == rhs.first)
                                     return lhs.second < rhs.second;
                                 return lhs.first < rhs.first;
                             });

            robot_desires_[agent].reserve(ranked_desires.size());
            for (const auto& [score, operation_id] : ranked_desires)
            {
                (void)score;
                robot_desires_[agent].push_back(operation_id);
            }
        }
    }

    Action select_action(int agent) const
    {
        const Operation& operation = operations_[desires_[agent]];
        if (disabled_[agent])
            return operation[0];

        Action best = operation[0];
        int best_score = std::numeric_limits<int>::max();
        const int target = target_location_[agent];
        const State current = env_->start_states[agent];

        auto consider = [&](Action action) {
            State next = current;
            if (action == Action::CR)
                next.orientation = (current.orientation + 1) % 4;
            else if (action == Action::CCR)
                next.orientation = (current.orientation + 3) % 4;
            else if (action == Action::FW)
            {
                const int next_loc = next_location_for_orientation(env_, current.location, current.orientation);
                if (!validateMove(current.location, next_loc, env_))
                    return;
                next.location = next_loc;
            }

            const int score = state_heuristic(next.location, next.orientation, target);
            if (score < best_score)
            {
                best_score = score;
                best = action;
            }
        };

        if (operation[0] == Action::CR || operation[0] == Action::CCR)
        {
            if (operation[0] == operation[1])
            {
                if (operation[2] == Action::W)
                {
                    consider(Action::W);
                    consider(Action::CR);
                    consider(Action::CCR);
                }
                else
                {
                    consider(Action::CR);
                    consider(Action::CCR);
                }
            }
            else if (operation[1] == Action::W)
            {
                consider(Action::W);
                consider(operation[0]);
            }
        }
        else if (desires_[agent] == 0)
        {
            consider(Action::W);
            consider(Action::CR);
            consider(Action::CCR);
        }

        return best;
    }

    OperationPath simulate_operation(int agent,
                                     int operation_id,
                                     const Operation& operation) const
    {
        OperationPath path;
        path.locations.fill(-1);
        path.orientations.fill(-1);
        path.edges.fill(-1);

        State current = env_->start_states[agent];
        for (int depth = 0; depth < EPIBT_MAX_DEPTH; depth++)
        {
            const Action action = operation[depth];
            State next = current;
            if (action == Action::CR)
            {
                next.orientation = (current.orientation + 1) % 4;
            }
            else if (action == Action::CCR)
            {
                next.orientation = (current.orientation + 3) % 4;
            }
            else if (action == Action::FW)
            {
                const int next_loc = next_location_for_orientation(env_, current.location, current.orientation);
                if (!validateMove(current.location, next_loc, env_))
                    return path;
                next.location = next_loc;
                next.orientation = current.orientation;
                path.edges[depth] = lookup_edge(current.location, next_loc);
            }
            else
            {
                next.location = current.location;
                next.orientation = current.orientation;
            }

            path.locations[depth] = next.location;
            path.orientations[depth] = next.orientation;
            current = next;
        }

        path.valid = true;
        path.effective_depth = operation_effective_depth(operation);
        path.score = compute_path_score(agent, operation_id, operation, path);
        return path;
    }

    void add_path(int agent)
    {
        const OperationPath& path = op_paths_[agent][desires_[agent]];
        assert(path.valid);
        for (int depth = 0; depth < EPIBT_MAX_DEPTH; depth++)
        {
            const int to_pos = path.locations[depth];
            assert(to_pos >= 0 && to_pos < static_cast<int>(used_pos_.size()));
            assert(used_pos_[to_pos][depth] == -1);
            used_pos_[to_pos][depth] = agent;

            const int edge_id = path.edges[depth];
            if (edge_id >= 0)
            {
                assert(edge_id < static_cast<int>(used_edge_.size()));
                assert(used_edge_[edge_id][depth] == -1);
                used_edge_[edge_id][depth] = agent;
            }
        }
    }

    void remove_path(int agent)
    {
        const OperationPath& path = op_paths_[agent][desires_[agent]];
        assert(path.valid);
        for (int depth = 0; depth < EPIBT_MAX_DEPTH; depth++)
        {
            const int to_pos = path.locations[depth];
            assert(used_pos_[to_pos][depth] == agent);
            used_pos_[to_pos][depth] = -1;

            const int edge_id = path.edges[depth];
            if (edge_id >= 0)
            {
                assert(used_edge_[edge_id][depth] == agent);
                used_edge_[edge_id][depth] = -1;
            }
        }
    }

    int get_used(int agent) const
    {
        int blocker = NO_CONFLICT;
        const OperationPath& path = op_paths_[agent][desires_[agent]];
        for (int depth = 0; depth < EPIBT_MAX_DEPTH; depth++)
        {
            const int to_pos = path.locations[depth];
            const int pos_owner = used_pos_[to_pos][depth];
            if (pos_owner != -1)
            {
                if (blocker == NO_CONFLICT)
                    blocker = pos_owner;
                else if (blocker != pos_owner)
                    return MULTI_CONFLICT;
            }

            const int edge_id = path.edges[depth];
            if (edge_id >= 0)
            {
                const int edge_owner = used_edge_[edge_id][depth];
                if (edge_owner != -1)
                {
                    if (blocker == NO_CONFLICT)
                        blocker = edge_owner;
                    else if (blocker != edge_owner)
                        return MULTI_CONFLICT;
                }
            }
        }
        return blocker;
    }

    RetType build_recursive(int agent, unsigned int& counter)
    {
        if ((counter % 4 == 0) && std::chrono::steady_clock::now() >= deadline_)
            return RetType::REJECTED;

        visited_[agent] = visited_counter_;
        const int old_desired = desires_[agent];

        for (int desired : robot_desires_[agent])
        {
            if (operation_depth_[desired] > available_depth_)
                continue;

            desires_[agent] = desired;
            const int blocker = get_used(agent);
            if (blocker == NO_CONFLICT)
            {
                add_path(agent);
                return RetType::ACCEPTED;
            }
            if (blocker == MULTI_CONFLICT)
                continue;

            assert(blocker >= 0 && blocker < env_->num_of_agents);
            if (visited_[blocker] == visited_counter_ || counter > 3000)
                continue;

            remove_path(blocker);
            add_path(agent);
            counter += 1;
            const RetType result = build_recursive(blocker, counter);
            if (result == RetType::ACCEPTED)
                return result;

            remove_path(agent);
            add_path(blocker);

            if (result == RetType::REJECTED)
            {
                desires_[agent] = old_desired;
                return result;
            }
        }

        desires_[agent] = old_desired;
        visited_[agent] = 0;
        return RetType::FAILED;
    }

    void build(int agent)
    {
        remove_path(agent);
        unsigned int counter = 0;
        if (build_recursive(agent, counter) != RetType::ACCEPTED)
            add_path(agent);
    }
};

} // namespace

std::vector<Action> run_maze_epibt_step(SharedEnvironment* env,
                                        TrajLNS& lns,
                                        const std::vector<double>& local_priority,
                                        int max_depth,
                                        const TimePoint& deadline)
{
    assert(max_depth == 3 || max_depth == 4);
    MazeEPIBT solver(env, lns, local_priority, max_depth, deadline);
    return solver.solve();
}

} // namespace DefaultPlanner
