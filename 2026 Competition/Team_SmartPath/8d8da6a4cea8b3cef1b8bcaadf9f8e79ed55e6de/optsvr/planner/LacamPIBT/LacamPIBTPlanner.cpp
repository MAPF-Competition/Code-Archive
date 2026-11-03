#include "LacamPIBTPlanner.h"

#include "HeuristicMatrix.h"
#include "MapProfile.h"
#include "RuntimeConfig.h"
#include "../GameDirectionalPlanner/orz_highway.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numeric>
#include <unordered_set>

namespace optsvr {

namespace {

constexpr int NO_AGENT = -1;

std::uint64_t mix64(std::uint64_t x) {
    x ^= x >> 30;
    x *= 0xbf58476d1ce4e5b9ULL;
    x ^= x >> 27;
    x *= 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}

} // namespace

int LacamPIBTPlanner::env_int(const char* name, int fallback, int min_value) {
    const char* value = std::getenv(name);
    if (value == nullptr || *value == '\0') return fallback;
    return std::max(min_value, std::atoi(value));
}

double LacamPIBTPlanner::env_double(const char* name, double fallback,
                                    double min_value) {
    const char* value = std::getenv(name);
    if (value == nullptr || *value == '\0') return fallback;
    return std::max(min_value, std::atof(value));
}

void LacamPIBTPlanner::initialize(int /*preprocess_time_limit*/, SharedEnvironment* env) {
    env_ = env;
    initialized_ = env_ != nullptr && env_->num_of_agents > 0;
    game_map_ = initialized_ && map_profile().type == MapType::GAME_DOMAIN;

    candidate_count_ = env_int("OPT_LACAM_BOUNDED_CANDIDATES", 3, 1);
    beam_width_ = env_int("OPT_LACAM_BOUNDED_BEAM", 3, 1);
    max_expansions_ = env_int("OPT_LACAM_BOUNDED_MAX_EXPANSIONS", 24, 1);
    deadline_reserve_ms_ = env_int("OPT_LACAM_BOUNDED_RESERVE_MS", 30, 0);
    wait_penalty_ = env_double("OPT_LACAM_BOUNDED_WAIT_PENALTY", 1.0, 0.0);
    turn_penalty_ = env_double("OPT_LACAM_BOUNDED_TURN_PENALTY", 0.25, 0.0);
    priority_noise_ = env_double("OPT_LACAM_BOUNDED_PRIORITY_NOISE", 0.05, 0.0);

    if (!initialized_) return;

    const int n = env_->num_of_agents;
    const int map_size = static_cast<int>(env_->map.size());
    goals_.assign(n, -1);
    has_real_goal_.assign(n, 0);
    order_.resize(n);
    work_states_.resize(n);
    work_actions_.resize(n, Action::W);
    work_decided_.resize(n, 0);
    occupied_now_.assign(map_size, NO_AGENT);
    occupied_next_.assign(map_size, NO_AGENT);
    touched_now_.reserve(n);
    touched_next_.reserve(n);
    assignment_log_.reserve(n);

    if (game_map_ && cfg().game_highway_enabled) ORZ_Highway::init();

    std::cerr << "[LacamPIBTPlanner] bounded-action initialized"
              << " candidates=" << candidate_count_
              << " beam=" << beam_width_
              << " max_expand=" << max_expansions_
              << " reserve_ms=" << deadline_reserve_ms_
              << " guide=off"
              << " directed=" << (game_map_ && cfg().game_highway_enabled ? 1 : 0)
              << "\n";
}

int LacamPIBTPlanner::orientation_to(int from, int to) const {
    const int delta = to - from;
    if (delta == 1) return 0;
    if (delta == env_->cols) return 1;
    if (delta == -1) return 2;
    if (delta == -env_->cols) return 3;
    return -1;
}

int LacamPIBTPlanner::turn_distance(int from, int to) const {
    if (from < 0 || from >= 4 || to < 0 || to >= 4) return 0;
    const int diff = std::abs(from - to);
    return std::min(diff, 4 - diff);
}

bool LacamPIBTPlanner::move_allowed(int from, int to) const {
    if (env_ == nullptr || from < 0 || to < 0 ||
        from >= static_cast<int>(env_->map.size()) ||
        to >= static_cast<int>(env_->map.size()) ||
        env_->map[from] != 0 || env_->map[to] != 0) {
        return false;
    }
    const int fr = from / env_->cols;
    const int fc = from % env_->cols;
    const int tr = to / env_->cols;
    const int tc = to % env_->cols;
    if (std::abs(fr - tr) + std::abs(fc - tc) != 1) return false;
    if (!game_map_ || !cfg().game_highway_enabled) return true;

    const int direction = orientation_to(from, to);
    const std::uint8_t forbid = ORZ_Highway::get_forbid(from);
    if (direction == 0 && (forbid & 2)) return false;
    if (direction == 1 && (forbid & 8)) return false;
    if (direction == 2 && (forbid & 1)) return false;
    if (direction == 3 && (forbid & 4)) return false;
    return true;
}

State LacamPIBTPlanner::apply_action(const State& state, Action action) const {
    State next = state;
    next.timestep = state.timestep + 1;
    next.counter.count = 0;
    next.current_action = Action::NA;
    if (action == Action::CR) {
        next.orientation = (state.orientation + 1) % 4;
    } else if (action == Action::CCR) {
        next.orientation = (state.orientation + 3) % 4;
    } else if (action == Action::FW) {
        static const int dir_row[4] = {0, 1, 0, -1};
        static const int dir_col[4] = {1, 0, -1, 0};
        if (state.orientation >= 0 && state.orientation < 4) {
            const int next_loc = state.location +
                dir_row[state.orientation] * env_->cols + dir_col[state.orientation];
            if (move_allowed(state.location, next_loc)) next.location = next_loc;
        }
    }
    return next;
}

int LacamPIBTPlanner::heuristic(int agent, int location) const {
    if (env_ == nullptr || agent < 0 || agent >= static_cast<int>(goals_.size()) ||
        location < 0 || location >= static_cast<int>(env_->map.size())) {
        return 100000000;
    }
    const int goal = goals_[agent];
    if (goal < 0 || goal >= static_cast<int>(env_->map.size())) return 0;
    const auto& matrix = heuristic_matrix();
    if (matrix.is_ready()) {
        const std::uint16_t d = matrix.get(location, goal);
        if (d != DIST_UNREACHABLE) return static_cast<int>(d);
        if (matrix.is_direction_constrained()) return 100000000;
    }
    const int r1 = location / env_->cols;
    const int c1 = location % env_->cols;
    const int r2 = goal / env_->cols;
    const int c2 = goal % env_->cols;
    return std::abs(r1 - r2) + std::abs(c1 - c2);
}

double LacamPIBTPlanner::evaluate_node(const SearchNode& node) const {
    double score = 0.0;
    if (node.states.empty()) return std::numeric_limits<double>::infinity();
    const std::vector<Action>* last_actions =
        node.steps.empty() ? nullptr : &node.steps.back();
    for (int agent = 0; agent < env_->num_of_agents; agent++) {
        if (!has_real_goal_[agent]) continue;
        const int h = heuristic(agent, node.states[agent].location);
        score += std::min(h, 1000000);
        if (last_actions != nullptr && (*last_actions)[agent] == Action::W && h > 0) {
            score += wait_penalty_;
        }
    }
    return score;
}

std::uint64_t LacamPIBTPlanner::hash_states(const std::vector<State>& states) const {
    std::uint64_t hash = 0x9e3779b97f4a7c15ULL;
    for (const State& state : states) {
        const std::uint64_t value =
            (static_cast<std::uint64_t>(static_cast<std::uint32_t>(state.location)) << 3) ^
            static_cast<std::uint64_t>(state.orientation & 7);
        hash ^= mix64(value + hash);
    }
    return hash;
}

void LacamPIBTPlanner::clear_workspace() {
    for (int loc : touched_now_) occupied_now_[loc] = NO_AGENT;
    for (int loc : touched_next_) occupied_next_[loc] = NO_AGENT;
    touched_now_.clear();
    touched_next_.clear();
    assignment_log_.clear();
    std::fill(work_decided_.begin(), work_decided_.end(), 0);
    std::fill(work_actions_.begin(), work_actions_.end(), Action::NA);
}

void LacamPIBTPlanner::rollback_assignments(std::size_t marker) {
    while (assignment_log_.size() > marker) {
        const AssignmentChange change = assignment_log_.back();
        assignment_log_.pop_back();
        if (change.next_location >= 0 &&
            change.next_location < static_cast<int>(occupied_next_.size()) &&
            occupied_next_[change.next_location] == change.agent) {
            occupied_next_[change.next_location] = NO_AGENT;
        }
        work_states_[change.agent] = change.previous_state;
        work_actions_[change.agent] = Action::NA;
        work_decided_[change.agent] = 0;
        if (!touched_next_.empty()) touched_next_.pop_back();
    }
}

std::vector<LacamPIBTPlanner::CandidateAction>
LacamPIBTPlanner::make_candidates(int agent) {
    const State& state = work_states_[agent];
    std::vector<CandidateAction> candidates;
    candidates.reserve(4);

    if (!has_real_goal_[agent]) {
        State next = apply_action(state, Action::W);
        candidates.push_back({Action::W, next, -1.0, rng_()});
    }

    const int current_h = heuristic(agent, state.location);
    int preferred_direction = state.orientation;
    int preferred_h = current_h;
    const int delta[4] = {1, env_->cols, -1, -env_->cols};
    int neighbor_h[4] = {100000000, 100000000, 100000000, 100000000};
    for (int direction = 0; direction < 4; direction++) {
        const int next_loc = state.location + delta[direction];
        if (!move_allowed(state.location, next_loc)) continue;
        const int h = heuristic(agent, next_loc);
        neighbor_h[direction] = h;
        if (h < preferred_h ||
            (h == preferred_h &&
             turn_distance(state.orientation, direction) <
                 turn_distance(state.orientation, preferred_direction))) {
            preferred_h = h;
            preferred_direction = direction;
        }
    }

    auto add = [&](Action action, double extra) {
        State next = apply_action(state, action);
        if (action == Action::FW && next.location == state.location) return;
        const int next_h = action == Action::FW && state.orientation >= 0 &&
                state.orientation < 4
            ? neighbor_h[state.orientation]
            : current_h;
        double score = static_cast<double>(next_h);
        score += turn_penalty_ *
            turn_distance(next.orientation, preferred_direction) + extra;
        candidates.push_back({action, next, score, rng_()});
    };

    add(Action::FW, 0.0);
    add(Action::CR, 0.0);
    add(Action::CCR, 0.0);
    if (has_real_goal_[agent]) {
        add(Action::W, state.location == goals_[agent] ? 0.0 : wait_penalty_);
    }

    std::sort(candidates.begin(), candidates.end(),
        [](const CandidateAction& left, const CandidateAction& right) {
            if (left.score != right.score) return left.score < right.score;
            return left.tie < right.tie;
        });
    return candidates;
}

bool LacamPIBTPlanner::assign_agent(
        int agent, std::chrono::steady_clock::time_point deadline) {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    if (work_decided_[agent]) return true;
    const State original = work_states_[agent];
    auto candidates = make_candidates(agent);

    for (const CandidateAction& candidate : candidates) {
        const std::size_t marker = assignment_log_.size();
        const int next_loc = candidate.next.location;
        if (next_loc < 0 || next_loc >= static_cast<int>(occupied_next_.size()) ||
            occupied_next_[next_loc] != NO_AGENT) {
            continue;
        }

        const int blocker = occupied_now_[next_loc];
        if (blocker != NO_AGENT && blocker != agent && work_decided_[blocker] &&
            work_states_[blocker].location == original.location) {
            continue; // edge swap
        }

        occupied_next_[next_loc] = agent;
        touched_next_.push_back(next_loc);
        work_decided_[agent] = 1;
        work_actions_[agent] = candidate.action;
        work_states_[agent] = candidate.next;
        assignment_log_.push_back({agent, next_loc, original});

        bool success = true;
        if (blocker != NO_AGENT && blocker != agent && next_loc != original.location &&
            !work_decided_[blocker]) {
            success = assign_agent(blocker, deadline);
        }
        if (success) return true;

        rollback_assignments(marker);
        if (std::chrono::steady_clock::now() >= deadline) return false;
    }
    return false;
}

void LacamPIBTPlanner::update_priorities(const SearchNode& parent,
                                         SearchNode& child) const {
    child.priorities = parent.priorities;
    for (int agent = 0; agent < env_->num_of_agents; agent++) {
        if (!has_real_goal_[agent]) {
            child.priorities[agent] = 0.0;
        } else if (child.states[agent].location == goals_[agent]) {
            child.priorities[agent] -= std::floor(child.priorities[agent]);
        } else {
            child.priorities[agent] += 1.0;
        }
    }
}

bool LacamPIBTPlanner::generate_successor(
        const SearchNode& parent, int trial, SearchNode& child,
        std::chrono::steady_clock::time_point deadline) {
    clear_workspace();
    work_states_ = parent.states;
    rng_.seed(static_cast<std::uint32_t>(
        mix64(parent.hash ^ static_cast<std::uint64_t>(trial + 1) ^
              static_cast<std::uint64_t>(env_->system_timestep + 1))));

    for (int agent = 0; agent < env_->num_of_agents; agent++) {
        if ((agent & 63) == 0 && std::chrono::steady_clock::now() >= deadline) {
            clear_workspace();
            return false;
        }
        const int loc = work_states_[agent].location;
        if (loc < 0 || loc >= static_cast<int>(occupied_now_.size()) ||
            occupied_now_[loc] != NO_AGENT) {
            clear_workspace();
            return false;
        }
        occupied_now_[loc] = agent;
        touched_now_.push_back(loc);
    }

    std::iota(order_.begin(), order_.end(), 0);
    std::vector<double> noisy_priority(parent.priorities);
    for (double& priority : noisy_priority) {
        priority += priority_noise_ * std::generate_canonical<double, 24>(rng_);
    }
    std::sort(order_.begin(), order_.end(), [&](int left, int right) {
        double lp = noisy_priority[left];
        double rp = noisy_priority[right];
        if (game_map_ && cfg().game_highway_enabled) {
            const int ll = parent.states[left].location;
            const int rl = parent.states[right].location;
            const std::uint8_t lf = ORZ_Highway::get_forbid(ll);
            const std::uint8_t rf = ORZ_Highway::get_forbid(rl);
            if (lf && lf != 15) lp += 5000.0;
            if (rf && rf != 15) rp += 5000.0;
            if (ORZ_Highway::is_exit_cell(ll)) lp = 1e9;
            if (ORZ_Highway::is_exit_cell(rl)) rp = 1e9;
        }
        if (lp != rp) return lp > rp;
        return left < right;
    });

    for (int pos = 0; pos < static_cast<int>(order_.size()); ++pos) {
        if ((pos & 63) == 0 && std::chrono::steady_clock::now() >= deadline) {
            clear_workspace();
            return false;
        }
        const int agent = order_[pos];
        if (!work_decided_[agent] && !assign_agent(agent, deadline)) {
            clear_workspace();
            return false;
        }
    }

    child.states = work_states_;
    child.steps = parent.steps;
    child.steps.push_back(work_actions_);
    update_priorities(parent, child);
    child.hash = hash_states(child.states);
    child.score = evaluate_node(child);
    clear_workspace();
    return true;
}

void LacamPIBTPlanner::plan(int time_limit,
                            std::vector<std::vector<Action>>& actions,
                            SharedEnvironment* env, int num_steps) {
    actions.assign(env != nullptr ? env->num_of_agents : 0, {});
    if (!initialized_ || env == nullptr || env != env_ || num_steps <= 0) return;
    const std::uint64_t call = plan_calls_++;

    const auto start = std::chrono::steady_clock::now();
    const auto deadline = start + std::chrono::milliseconds(
        std::max(0, time_limit - deadline_reserve_ms_));
    const int n = env_->num_of_agents;
    const int base_steps = std::max(1, static_cast<int>(
        env_->min_planner_communication_time /
        std::max(1, env_->action_time * env_->max_counter)) + 1);
    const int fallback_steps = std::min(num_steps, base_steps);

    auto fill_fallback_waits = [&]() {
        for (int agent = 0; agent < n; ++agent) {
            actions[agent].assign(fallback_steps, Action::W);
        }
    };
    if (time_limit <= deadline_reserve_ms_) {
        fill_fallback_waits();
        if (cfg().debug_level >= 1 && (call < 5 || call % 10 == 0)) {
            std::cerr << "[LacamPIBTPlanner] step=" << env_->system_timestep
                      << " actions=0/" << num_steps
                      << " expanded=0 beam=0 ms=0 budget_skip=1\n";
        }
        return;
    }

    for (int agent = 0; agent < n; agent++) {
        has_real_goal_[agent] = !env_->goal_locations[agent].empty();
        goals_[agent] = has_real_goal_[agent]
            ? env_->goal_locations[agent].front().first
            : env_->start_states[agent].location;
    }

    SearchNode root;
    root.states = env_->start_states;
    root.priorities.resize(n, 0.0);
    for (int agent = 0; agent < n; agent++) {
        if (has_real_goal_[agent]) {
            root.priorities[agent] =
                static_cast<double>(heuristic(agent, root.states[agent].location)) / 10000.0;
        }
    }
    root.hash = hash_states(root.states);
    root.score = evaluate_node(root);

    std::vector<SearchNode> beam;
    beam.push_back(std::move(root));
    SearchNode best = beam.front();
    int reached_depth = 0;
    int expansions = 0;

    for (int depth = 0; depth < num_steps; depth++) {
        std::vector<SearchNode> next_beam;
        std::unordered_set<std::uint64_t> seen;

        for (const SearchNode& parent : beam) {
            for (int trial = 0; trial < candidate_count_; trial++) {
                if (expansions >= max_expansions_) break;
                if (std::chrono::steady_clock::now() >= deadline) break;

                SearchNode child;
                expansions++;
                if (!generate_successor(parent, trial, child, deadline)) continue;
                if (!seen.insert(child.hash).second) continue;
                next_beam.push_back(std::move(child));
            }
            if (expansions >= max_expansions_ ||
                std::chrono::steady_clock::now() >= deadline) {
                break;
            }
        }

        if (next_beam.empty()) break;
        std::sort(next_beam.begin(), next_beam.end(),
            [](const SearchNode& left, const SearchNode& right) {
                if (left.score != right.score) return left.score < right.score;
                return left.hash < right.hash;
            });
        if (static_cast<int>(next_beam.size()) > beam_width_) {
            next_beam.resize(beam_width_);
        }
        beam = std::move(next_beam);
        best = beam.front();
        reached_depth = depth + 1;

        if (expansions >= max_expansions_ ||
            std::chrono::steady_clock::now() >= deadline) {
            break;
        }
    }

    for (int step = 0; step < reached_depth; step++) {
        for (int agent = 0; agent < n; agent++) {
            actions[agent].push_back(best.steps[step][agent]);
        }
    }
    for (int agent = 0; agent < n; agent++) {
        while (static_cast<int>(actions[agent].size()) < fallback_steps) {
            actions[agent].push_back(Action::W);
        }
    }

    if (cfg().debug_level >= 1 && (call < 5 || call % 10 == 0)) {
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start).count();
        std::cerr << "[LacamPIBTPlanner] step=" << env_->system_timestep
                  << " actions=" << reached_depth << "/" << num_steps
                  << " expanded=" << expansions
                  << " beam=" << beam.size()
                  << " ms=" << elapsed << "\n";
    }
}

} // namespace optsvr
