#pragma once

#include "flow.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <utility>
#include <vector>

namespace DPFork {
namespace RaceWriteback {

enum class Mode {
    Off,
    Traj,
    Commit,
};

enum class BuildStatus {
    Built,
    SkippedInvalid,
    SkippedNoGoal,
    SkippedNoJoin,
};

struct BuildResult {
    BuildStatus status = BuildStatus::SkippedInvalid;
    std::vector<int> traj;
};

struct ApplyStats {
    int written = 0;
    int skipped_goal = 0;
    int skipped_join = 0;
    int skipped_invalid = 0;
    int skipped_threshold = 0;
    int d2p_rebuilt = 0;
    int soc_delta = 0;
};

struct CommitStats {
    bool supported = true;
    bool active = false;
    int written = 0;
    int skipped_goal = 0;
    int skipped_invalid = 0;
    int horizon = 0;
    long long age = 0;
    const char* reason = "empty";
};

struct CommitEntry {
    bool active = false;
    long long episode = 0;
    int horizon = 0;
    std::vector<int> goals;
    std::vector<State> start_states;
    std::vector<std::vector<Action>> actions;
};

inline Mode mode() {
    static const Mode v = [] {
        const char* p = std::getenv("LORR_RACE_WRITEBACK");
        if (p == nullptr) return Mode::Off;
        if (std::strcmp(p, "traj") == 0) return Mode::Traj;
        if (std::strcmp(p, "commit") == 0) return Mode::Commit;
        return Mode::Off;
    }();
    return v;
}

inline const char* mode_name() {
    switch (mode()) {
        case Mode::Traj:
            return "traj";
        case Mode::Commit:
            return "commit";
        case Mode::Off:
        default:
            return "off";
    }
}

inline bool traj_enabled() {
    return mode() == Mode::Traj;
}

inline bool commit_enabled() {
    return mode() == Mode::Commit;
}

inline CommitEntry& commit_store() {
    static CommitEntry entry;
    return entry;
}

inline void clear_commit_store() {
    commit_store() = CommitEntry{};
}

inline State replay_one(const SharedEnvironment* env, const State& state,
                        Action action, bool* valid) {
    State next = state;
    next.timestep = state.timestep + 1;
    if (action == Action::CR) {
        next.orientation = (state.orientation + 1) & 3;
        return next;
    }
    if (action == Action::CCR) {
        next.orientation = (state.orientation + 3) & 3;
        return next;
    }
    if (action != Action::FW) {
        return next;
    }

    int delta = 0;
    if (state.orientation == 0) delta = 1;
    if (state.orientation == 1) delta = env->cols;
    if (state.orientation == 2) delta = -1;
    if (state.orientation == 3) delta = -env->cols;
    const int next_loc = state.location + delta;
    if (next_loc < 0 || next_loc >= static_cast<int>(env->map.size()) ||
        !validateMove(state.location, next_loc, env)) {
        if (valid != nullptr) *valid = false;
        return next;
    }
    next.location = next_loc;
    return next;
}

inline std::vector<int> current_goals(const SharedEnvironment* env) {
    std::vector<int> goals;
    if (env == nullptr) return goals;
    goals.assign(static_cast<std::size_t>(env->num_of_agents), -1);
    for (int i = 0; i < env->num_of_agents; ++i) {
        if (i < static_cast<int>(env->goal_locations.size()) &&
            !env->goal_locations[i].empty()) {
            goals[static_cast<std::size_t>(i)] =
                env->goal_locations[i].front().first;
        }
    }
    return goals;
}

inline int action_horizon(const std::vector<std::vector<Action>>& actions) {
    int horizon = 0;
    for (const std::vector<Action>& row : actions) {
        horizon = std::max(horizon, static_cast<int>(row.size()));
    }
    return horizon;
}

inline bool same_pose(const State& a, const State& b) {
    return a.location == b.location && a.orientation == b.orientation;
}

inline bool goals_match(const std::vector<int>& a, const std::vector<int>& b) {
    return a == b;
}

inline CommitStats apply_commit_writeback(
    const SharedEnvironment* env,
    const std::vector<State>& original_states,
    const std::vector<std::vector<Action>>& actions) {
    CommitStats stats;
    clear_commit_store();
    if (env == nullptr || env->num_of_agents <= 0 || actions.empty()) {
        stats.reason = "empty_actions";
        return stats;
    }
    const int n = env->num_of_agents;
    if (static_cast<int>(actions.size()) < n ||
        static_cast<int>(original_states.size()) < n) {
        stats.skipped_invalid = n;
        stats.reason = "invalid_shape";
        return stats;
    }
    const int horizon = action_horizon(actions);
    if (horizon <= 1) {
        stats.reason = "short_horizon";
        return stats;
    }

    CommitEntry entry;
    entry.active = true;
    entry.episode = env->system_timestep;
    entry.horizon = horizon;
    entry.goals = current_goals(env);
    entry.start_states.assign(original_states.begin(), original_states.end());
    entry.actions = actions;

    stats.active = true;
    stats.horizon = horizon;
    stats.reason = "stored";
    for (int i = 0; i < n; ++i) {
        if (entry.goals[static_cast<std::size_t>(i)] < 0) {
            ++stats.skipped_goal;
        } else if (!actions[static_cast<std::size_t>(i)].empty()) {
            ++stats.written;
        }
    }
    commit_store() = std::move(entry);
    return stats;
}

inline CommitStats apply_committed_actions(
    const SharedEnvironment* env,
    std::vector<std::vector<Action>>& actions) {
    CommitStats stats;
    CommitEntry& entry = commit_store();
    if (!entry.active) return stats;
    stats.active = true;
    if (env == nullptr || env->num_of_agents <= 0) {
        entry.active = false;
        stats.reason = "invalid_env";
        return stats;
    }
    const int n = env->num_of_agents;
    stats.horizon = entry.horizon;
    stats.age = env->system_timestep - entry.episode;
    if (stats.age <= 0) {
        stats.reason = "same_episode";
        return stats;
    }
    if (stats.age >= entry.horizon) {
        clear_commit_store();
        stats.reason = "expired";
        return stats;
    }
    if (static_cast<int>(actions.size()) < n ||
        static_cast<int>(entry.actions.size()) < n ||
        static_cast<int>(entry.start_states.size()) < n ||
        !goals_match(entry.goals, current_goals(env))) {
        clear_commit_store();
        stats.skipped_goal = n;
        stats.reason = "goal_changed";
        return stats;
    }

    for (int i = 0; i < n; ++i) {
        State expected = entry.start_states[static_cast<std::size_t>(i)];
        bool valid = true;
        const std::vector<Action>& row = entry.actions[static_cast<std::size_t>(i)];
        const int replay_steps =
            std::min<int>(static_cast<int>(stats.age), row.size());
        for (int t = 0; t < replay_steps; ++t) {
            expected = replay_one(env, expected, row[static_cast<std::size_t>(t)],
                                  &valid);
            if (!valid) break;
        }
        if (!valid || i >= static_cast<int>(env->curr_states.size()) ||
            !same_pose(expected, env->curr_states[static_cast<std::size_t>(i)])) {
            clear_commit_store();
            stats.skipped_invalid = n;
            stats.reason = "state_mismatch";
            return stats;
        }
    }

    for (int i = 0; i < n; ++i) {
        std::vector<Action>& out = actions[static_cast<std::size_t>(i)];
        const std::vector<Action>& row = entry.actions[static_cast<std::size_t>(i)];
        bool wrote_agent = false;
        for (std::size_t t = 0; t < out.size(); ++t) {
            const std::size_t src = static_cast<std::size_t>(stats.age) + t;
            if (src >= row.size()) break;
            out[t] = row[src];
            wrote_agent = true;
        }
        if (wrote_agent) ++stats.written;
    }
    stats.reason = stats.written > 0 ? "applied" : "no_slots";
    return stats;
}

inline void append_compressed(std::vector<int>& out, int loc) {
    if (out.empty() || out.back() != loc) out.push_back(loc);
}

inline BuildResult build_task_ending_traj(
    const SharedEnvironment* env,
    const State& start,
    const std::vector<Action>& block,
    int goal,
    const std::vector<int>& old_traj) {
    if (goal < 0) return {BuildStatus::SkippedNoGoal, {}};
    if (start.location < 0 ||
        start.location >= static_cast<int>(env->map.size())) {
        return {BuildStatus::SkippedInvalid, {}};
    }

    std::vector<int> prefix;
    prefix.reserve(block.size() + 1);
    append_compressed(prefix, start.location);
    State state = start;
    bool valid = true;
    for (Action action : block) {
        state = replay_one(env, state, action, &valid);
        if (!valid) return {BuildStatus::SkippedInvalid, {}};
        append_compressed(prefix, state.location);
        if (state.location == goal) return {BuildStatus::Built, prefix};
    }

    if (old_traj.empty() || old_traj.back() != goal) {
        return {BuildStatus::SkippedNoJoin, {}};
    }
    const int endpoint = prefix.back();
    for (std::size_t j = 0; j < old_traj.size(); ++j) {
        if (old_traj[j] != endpoint) continue;
        std::vector<int> joined = prefix;
        joined.insert(joined.end(), old_traj.begin() + static_cast<long>(j + 1),
                      old_traj.end());
        return {BuildStatus::Built, joined};
    }
    return {BuildStatus::SkippedNoJoin, {}};
}

inline ApplyStats apply_traj_writeback(
    TrajLNS& lns,
    const SharedEnvironment* env,
    const std::vector<State>& original_states,
    const std::vector<std::vector<Action>>& actions) {
    ApplyStats stats;
    const int n = env->num_of_agents;
    const int old_soc = lns.soc;
    for (int i = 0; i < n; ++i) {
        if (i >= static_cast<int>(actions.size()) ||
            i >= static_cast<int>(original_states.size()) ||
            i >= static_cast<int>(lns.trajs.size()) ||
            i >= static_cast<int>(lns.tasks.size())) {
            ++stats.skipped_invalid;
            continue;
        }
        const int env_goal = env->goal_locations[i].empty()
            ? -1 : env->goal_locations[i].front().first;
        const int task_goal = lns.tasks[i];
        if (env_goal < 0 || env_goal != task_goal) {
            ++stats.skipped_goal;
            continue;
        }

        const std::vector<int> old_traj = lns.trajs[i];
        const BuildResult built = build_task_ending_traj(
            env, original_states[i], actions[i], task_goal, old_traj);
        if (built.status == BuildStatus::SkippedNoGoal) {
            ++stats.skipped_goal;
            continue;
        }
        if (built.status == BuildStatus::SkippedNoJoin) {
            ++stats.skipped_join;
            continue;
        }
        if (built.status != BuildStatus::Built || built.traj.empty()) {
            ++stats.skipped_invalid;
            continue;
        }
        if (built.traj == old_traj) {
            ++stats.skipped_threshold;
            continue;
        }

        if (!lns.trajs[i].empty()) remove_traj(lns, i);
        lns.trajs[i] = built.traj;
        add_traj(lns, i);
        update_dist_2_path(lns, i);
        ++stats.written;
        ++stats.d2p_rebuilt;
    }
    stats.soc_delta = lns.soc - old_soc;
    return stats;
}

}  // namespace RaceWriteback
}  // namespace DPFork
