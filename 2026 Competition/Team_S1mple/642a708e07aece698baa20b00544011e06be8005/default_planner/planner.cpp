// Default planner baseline implementation.
//
// For each planning episode, this module updates guide paths with a bounded
// traffic-flow phase (Frank-Wolfe optimisation), then runs PIBT to produce
// a multi-step plan. Internal rollout builds future steps; the environment
// snapshot is restored after planning.
//
// References:
//   Chen, Z., Harabor, D., Li, J., & Stuckey, P. J. (2024). Traffic flow
//   optimisation for lifelong multi-agent path finding. AAAI Conference on
//   Artificial Intelligence, Vol. 38, No. 18, pp. 20674-20682.
//   https://ojs.aaai.org/index.php/AAAI/article/view/30054/31856
//
//   Okumura, K., et al. (2022). Priority Inheritance with Backtracking (PIBT)
//   for iterative multi-agent path finding. Artificial Intelligence, Vol. 310.

#include "planner.h"
#include "heuristics.h"
#include "SharedEnv.h"
#include "pibt.h"
#include "flow.h"
#include "const.h"
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <unordered_map>


namespace DefaultPlanner{

    static const char* debug_action_to_string(Action action)
    {
        switch (action)
        {
            case Action::FW: return "FW";
            case Action::CR: return "CR";
            case Action::CCR: return "CCR";
            case Action::W: return "W";
            case Action::NA: return "NA";
            default: return "UNKNOWN";
        }
    }

    //default planner data
    std::vector<int> decision; 
    std::vector<int> prev_decision;
    std::vector<double> p;
    std::vector<State> prev_states;
    std::vector<State> next_states;
    std::vector<int> ids;
    std::vector<double> p_copy;
    std::vector<bool> occupied;
    std::vector<DCR> decided;
    std::vector<bool> checked;
    std::vector<bool> require_guide_path;
    std::vector<int> dummy_goals;
    TrajLNS trajLNS;
    std::mt19937 mt1;

    static std::string lowercase_copy(std::string value)
    {
        std::transform(value.begin(), value.end(), value.begin(),
            [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return value;
    }

    static int env_int_or_default(const char* name, int default_value)
    {
        const char* raw = std::getenv(name);
        if (raw == nullptr)
            return default_value;
        try
        {
            return std::stoi(raw);
        }
        catch (...)
        {
            return default_value;
        }
    }

    static bool default_planner_maze_a_scope(const SharedEnvironment* env)
    {
        if (env == nullptr)
            return false;

        const char* forced_instance = std::getenv("LORR_COMBINED_OFFICIAL_INSTANCE");
        if (forced_instance != nullptr)
        {
            const std::string forced = lowercase_copy(forced_instance);
            return forced == "maze-a" || forced == "maze_a";
        }

        const std::string map_name = lowercase_copy(env->map_name);
        return map_name.find("maze") != std::string::npos &&
               env->num_of_agents > 0 &&
               env->num_of_agents <= 80;
    }

    static bool default_planner_iron_scope(const SharedEnvironment* env)
    {
        if (env == nullptr)
            return false;

        const char* forced_profile = std::getenv("LORR_COMBINED_SCENE_PROFILE");
        if (forced_profile != nullptr)
        {
            const std::string forced = lowercase_copy(forced_profile);
            if (forced == "iron" ||
                forced == "iron_harvest" ||
                forced == "iron-harvest" ||
                forced == "harvest")
            {
                return true;
            }
        }

        const char* forced_instance = std::getenv("LORR_COMBINED_OFFICIAL_INSTANCE");
        if (forced_instance != nullptr)
        {
            const std::string forced = lowercase_copy(forced_instance);
            return forced == "iron" ||
                   forced == "iron-a" ||
                   forced == "iron_harvest" ||
                   forced == "iron-harvest";
        }

        const std::string map_name = lowercase_copy(env->map_name);
        return map_name.find("iron") != std::string::npos ||
               map_name.find("harvest") != std::string::npos ||
               map_name.find("scene_mp") != std::string::npos;
    }

    static bool default_planner_priority_bonus_window_allowed(const SharedEnvironment* env)
    {
        const int start_timestep = env_int_or_default(
            "LORR_MAZE_A_DEFAULT_PLANNER_PRIORITY_BONUS_START_TIMESTEP", 0);
        const int end_timestep = env_int_or_default(
            "LORR_MAZE_A_DEFAULT_PLANNER_PRIORITY_BONUS_END_TIMESTEP", 0);
        return env->curr_timestep >= start_timestep &&
               (end_timestep <= 0 || env->curr_timestep < end_timestep);
    }

    static double default_planner_topology_priority_bonus(
        const SharedEnvironment* env,
        int location)
    {
        if (!default_planner_maze_a_scope(env) ||
            !default_planner_priority_bonus_window_allowed(env) ||
            location < 0 ||
            location >= static_cast<int>(trajLNS.neighbors.size()))
        {
            return 0.0;
        }

        const int degree = static_cast<int>(trajLNS.neighbors[location].size());
        if (degree == 1)
        {
            return static_cast<double>(env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_DEAD_END_PRIORITY_BONUS", 0));
        }
        if (degree == 2)
        {
            return static_cast<double>(env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_CORRIDOR_PRIORITY_BONUS", 0));
        }
        return 0.0;
    }

    static double default_planner_blocked_corridor_priority_bonus(
        const SharedEnvironment* env,
        int agent_id,
        int location)
    {
        if (!default_planner_maze_a_scope(env) ||
            !default_planner_priority_bonus_window_allowed(env) ||
            agent_id < 0 ||
            agent_id >= static_cast<int>(trajLNS.tasks.size()) ||
            location < 0 ||
            location >= static_cast<int>(trajLNS.neighbors.size()))
        {
            return 0.0;
        }

        const int degree = static_cast<int>(trajLNS.neighbors[location].size());
        if (degree > 2)
            return 0.0;

        const int bonus = env_int_or_default(
            "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKED_CORRIDOR_PRIORITY_BONUS", 0);
        if (bonus == 0)
            return 0.0;

        const int current_h = get_gp_h(trajLNS, agent_id, location);
        int best_neighbor = -1;
        int best_h = current_h;
        for (int neighbor : trajLNS.neighbors[location])
        {
            const int neighbor_h = get_gp_h(trajLNS, agent_id, neighbor);
            if (neighbor_h < best_h)
            {
                best_h = neighbor_h;
                best_neighbor = neighbor;
            }
        }

        if (best_neighbor < 0 ||
            best_neighbor >= static_cast<int>(prev_decision.size()) ||
            prev_decision[best_neighbor] < 0 ||
            prev_decision[best_neighbor] == agent_id)
        {
            return 0.0;
        }

        return static_cast<double>(bonus);
    }

    struct DefaultPlannerBranchExitTopologyCache
    {
        int max_depth = -1;
        std::size_t topology_size = 0;
        std::vector<int> mouth_by_location;
        std::vector<std::vector<int>> cells_by_location;
    };

    static DefaultPlannerBranchExitTopologyCache&
    default_planner_branch_exit_topology_cache()
    {
        static DefaultPlannerBranchExitTopologyCache cache;
        return cache;
    }

    static void rebuild_default_planner_branch_exit_topology_cache(
        int max_depth)
    {
        DefaultPlannerBranchExitTopologyCache& cache =
            default_planner_branch_exit_topology_cache();
        cache.max_depth = max_depth;
        cache.topology_size = trajLNS.neighbors.size();
        cache.mouth_by_location.assign(trajLNS.neighbors.size(), -1);
        cache.cells_by_location.assign(
            trajLNS.neighbors.size(),
            std::vector<int>{});

        std::vector<int> distance(trajLNS.neighbors.size(), -1);
        std::vector<int> touched;
        std::vector<int> frontier;
        touched.reserve(static_cast<std::size_t>(max_depth + 1) * 2);
        frontier.reserve(static_cast<std::size_t>(max_depth + 1) * 2);

        for (int start_location = 0;
             start_location < static_cast<int>(trajLNS.neighbors.size());
             ++start_location)
        {
            const int start_degree =
                static_cast<int>(trajLNS.neighbors[start_location].size());
            if (start_degree <= 0 || start_degree > 2)
                continue;

            frontier.clear();
            touched.clear();
            frontier.push_back(start_location);
            touched.push_back(start_location);
            distance[start_location] = 0;
            cache.cells_by_location[start_location].push_back(start_location);

            for (std::size_t index = 0; index < frontier.size(); ++index)
            {
                const int current = frontier[index];
                const int depth = distance[current];
                if (depth >= max_depth)
                    continue;
                for (int neighbor : trajLNS.neighbors[current])
                {
                    if (neighbor < 0 ||
                        neighbor >= static_cast<int>(distance.size()) ||
                        distance[neighbor] >= 0)
                    {
                        continue;
                    }
                    const int degree =
                        static_cast<int>(trajLNS.neighbors[neighbor].size());
                    if (degree >= 3)
                    {
                        if (cache.mouth_by_location[start_location] < 0)
                            cache.mouth_by_location[start_location] = neighbor;
                        continue;
                    }
                    if (degree <= 0 || degree > 2)
                        continue;
                    distance[neighbor] = depth + 1;
                    touched.push_back(neighbor);
                    frontier.push_back(neighbor);
                    cache.cells_by_location[start_location].push_back(neighbor);
                }
            }

            for (int location : touched)
                distance[location] = -1;
        }
    }

    static const DefaultPlannerBranchExitTopologyCache&
    default_planner_branch_exit_cached_topology(int max_depth)
    {
        DefaultPlannerBranchExitTopologyCache& cache =
            default_planner_branch_exit_topology_cache();
        if (cache.max_depth != max_depth ||
            cache.topology_size != trajLNS.neighbors.size())
        {
            rebuild_default_planner_branch_exit_topology_cache(max_depth);
        }
        return cache;
    }

    static int default_planner_branch_mouth_location(
        int start_location,
        int max_depth)
    {
        if (max_depth <= 0 ||
            start_location < 0 ||
            start_location >= static_cast<int>(trajLNS.neighbors.size()))
        {
            return -1;
        }
        const int start_degree =
            static_cast<int>(trajLNS.neighbors[start_location].size());
        if (start_degree >= 3)
            return start_location;
        if (start_degree <= 0)
            return -1;

        const DefaultPlannerBranchExitTopologyCache& cache =
            default_planner_branch_exit_cached_topology(max_depth);
        return cache.mouth_by_location[start_location];
    }

    static int default_planner_count_agents_in_branch_component(
        const SharedEnvironment* env,
        int branch_location,
        int max_depth,
        int stop_after)
    {
        if (env == nullptr ||
            max_depth <= 0 ||
            branch_location < 0 ||
            branch_location >= static_cast<int>(trajLNS.neighbors.size()) ||
            trajLNS.neighbors[branch_location].size() > 2)
        {
            return 0;
        }

        const DefaultPlannerBranchExitTopologyCache& cache =
            default_planner_branch_exit_cached_topology(max_depth);
        const std::vector<int>& branch_cells =
            cache.cells_by_location[branch_location];
        int agents = 0;
        for (const State& state : env->start_states)
        {
            if (std::find(
                    branch_cells.begin(),
                    branch_cells.end(),
                    state.location) != branch_cells.end())
            {
                agents += 1;
                if (stop_after >= 0 && agents > stop_after)
                    break;
            }
        }
        return agents;
    }

    static double default_planner_branch_exit_priority_bonus(
        const SharedEnvironment* env,
        int agent_id,
        int location)
    {
        if (!default_planner_maze_a_scope(env) ||
            !default_planner_priority_bonus_window_allowed(env) ||
            agent_id < 0 ||
            agent_id >= static_cast<int>(trajLNS.tasks.size()) ||
            location < 0 ||
            location >= static_cast<int>(trajLNS.neighbors.size()) ||
            trajLNS.neighbors[location].size() > 2)
        {
            return 0.0;
        }

        const int bonus = env_int_or_default(
            "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_EXIT_PRIORITY_BONUS",
            0);
        if (bonus == 0)
            return 0.0;

        const int max_depth = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_EXIT_PRIORITY_MAX_DEPTH",
                16));
        const int mouth =
            default_planner_branch_mouth_location(location, max_depth);
        if (mouth < 0)
            return 0.0;

        const int min_agents = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_EXIT_PRIORITY_MIN_AGENTS",
                2));
        if (default_planner_count_agents_in_branch_component(
                env,
                location,
                max_depth,
                min_agents - 1) < min_agents)
        {
            return 0.0;
        }

        const int current_h = get_gp_h(trajLNS, agent_id, location);
        const int mouth_h = get_gp_h(trajLNS, agent_id, mouth);
        if (current_h == INT_MAX || mouth_h >= current_h)
            return 0.0;

        return static_cast<double>(bonus);
    }

    static int default_planner_agent_at_location(
        const SharedEnvironment* env,
        int location)
    {
        if (env == nullptr || location < 0)
            return -1;
        for (int agent_id = 0;
             agent_id < static_cast<int>(env->start_states.size());
             ++agent_id)
        {
            if (env->start_states[agent_id].location == location)
                return agent_id;
        }
        return -1;
    }

    static bool default_planner_agent_has_guide_improving_exit(
        int agent_id,
        int location,
        int excluded_location)
    {
        if (agent_id < 0 ||
            agent_id >= static_cast<int>(trajLNS.tasks.size()) ||
            location < 0 ||
            location >= static_cast<int>(trajLNS.neighbors.size()))
        {
            return false;
        }
        const int current_h = get_gp_h(trajLNS, agent_id, location);
        for (int neighbor : trajLNS.neighbors[location])
        {
            if (neighbor == excluded_location)
                continue;
            if (get_gp_h(trajLNS, agent_id, neighbor) < current_h)
                return true;
        }
        return false;
    }

    struct BranchEntryBlockerPriorityDiagnostics
    {
        int bucket = -1;
        long long calls = 0;
        long long branch_blockers = 0;
        long long requester_candidates = 0;
        long long requester_improves = 0;
        long long requester_forward_aligned = 0;
        long long no_headon = 0;
        long long blocker_has_exit = 0;
        long long admitted_candidates = 0;
        long long applied_bonus = 0;
        long long mouth_sum = 0;
        int mouth_min = INT_MAX;
        int mouth_max = -1;
    };

    static BranchEntryBlockerPriorityDiagnostics&
    branch_entry_blocker_priority_diagnostics()
    {
        static BranchEntryBlockerPriorityDiagnostics diagnostics;
        return diagnostics;
    }

    static bool default_planner_branch_entry_blocker_priority_diagnostics_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_maze_a_scope(env) &&
               env_int_or_default(
                   "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_DIAGNOSTICS_ENABLE",
                   0) > 0;
    }

    static void flush_branch_entry_blocker_priority_diagnostics_if_due(
        BranchEntryBlockerPriorityDiagnostics& diagnostics)
    {
        if (diagnostics.bucket < 0 || diagnostics.calls == 0)
            return;

        std::cout
            << "[LORR_MAZE_A_BRANCH_ENTRY_BLOCKER_PRIORITY_DIAGNOSTICS]"
            << " timestep=" << diagnostics.bucket
            << " calls=" << diagnostics.calls
            << " branch_blockers=" << diagnostics.branch_blockers
            << " requester_candidates=" << diagnostics.requester_candidates
            << " requester_improves=" << diagnostics.requester_improves
            << " requester_forward_aligned="
            << diagnostics.requester_forward_aligned
            << " no_headon=" << diagnostics.no_headon
            << " blocker_has_exit=" << diagnostics.blocker_has_exit
            << " admitted_candidates=" << diagnostics.admitted_candidates
            << " applied_bonus=" << diagnostics.applied_bonus
            << " mouth_avg="
            << (diagnostics.branch_blockers == 0
                    ? 0
                    : diagnostics.mouth_sum / diagnostics.branch_blockers)
            << " mouth_min="
            << (diagnostics.mouth_min == INT_MAX ? -1 : diagnostics.mouth_min)
            << " mouth_max=" << diagnostics.mouth_max
            << std::endl;
    }

    static void advance_branch_entry_blocker_priority_diagnostics(
        const SharedEnvironment* env,
        BranchEntryBlockerPriorityDiagnostics& diagnostics)
    {
        const int interval = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_DIAGNOSTICS_INTERVAL",
                100));
        const int bucket =
            (std::max(0, env->curr_timestep) / interval) * interval;
        if (diagnostics.bucket != bucket)
        {
            flush_branch_entry_blocker_priority_diagnostics_if_due(
                diagnostics);
            diagnostics = BranchEntryBlockerPriorityDiagnostics{};
            diagnostics.bucket = bucket;
        }
        diagnostics.calls += 1;
        if (diagnostics.calls >= interval)
        {
            flush_branch_entry_blocker_priority_diagnostics_if_due(
                diagnostics);
            diagnostics = BranchEntryBlockerPriorityDiagnostics{};
            diagnostics.bucket = bucket;
        }
    }

    static void record_branch_entry_blocker_priority_mouth(
        BranchEntryBlockerPriorityDiagnostics* diagnostics,
        int mouth)
    {
        if (diagnostics == nullptr)
            return;
        diagnostics->branch_blockers += 1;
        diagnostics->mouth_sum += mouth;
        diagnostics->mouth_min = std::min(diagnostics->mouth_min, mouth);
        diagnostics->mouth_max = std::max(diagnostics->mouth_max, mouth);
    }

    static double default_planner_branch_entry_blocker_priority_bonus(
        const SharedEnvironment* env,
        int blocker_id,
        int blocker_location)
    {
        const bool diagnostics_enabled =
            default_planner_branch_entry_blocker_priority_diagnostics_enabled(
                env);
        BranchEntryBlockerPriorityDiagnostics* diagnostics = nullptr;
        if (diagnostics_enabled)
        {
            diagnostics = &branch_entry_blocker_priority_diagnostics();
            advance_branch_entry_blocker_priority_diagnostics(
                env,
                *diagnostics);
        }

        if (!default_planner_maze_a_scope(env) ||
            !default_planner_priority_bonus_window_allowed(env) ||
            blocker_id < 0 ||
            blocker_id >= static_cast<int>(trajLNS.tasks.size()) ||
            blocker_location < 0 ||
            blocker_location >= static_cast<int>(trajLNS.neighbors.size()) ||
            trajLNS.neighbors[blocker_location].size() > 2)
        {
            return 0.0;
        }

        const int bonus = env_int_or_default(
            "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_BONUS",
            0);
        if (bonus == 0 && !diagnostics_enabled)
            return 0.0;

        const int max_depth = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_MAX_DEPTH",
                16));
        const int mouth =
            default_planner_branch_mouth_location(blocker_location, max_depth);
        if (mouth < 0)
            return 0.0;
        record_branch_entry_blocker_priority_mouth(diagnostics, mouth);

        const bool require_requester_fw =
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_REQUIRE_REQUESTER_FW",
                1) > 0;
        const bool require_requester_improves =
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_REQUIRE_REQUESTER_IMPROVES",
                1) > 0;
        const bool require_blocker_exit =
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKER_PRIORITY_REQUIRE_EXIT",
                1) > 0;

        const int blocker_h = get_gp_h(trajLNS, blocker_id, blocker_location);
        for (int requester_location : trajLNS.neighbors[blocker_location])
        {
            if (requester_location < 0 ||
                requester_location >= static_cast<int>(trajLNS.neighbors.size()) ||
                trajLNS.neighbors[requester_location].size() < 3)
            {
                continue;
            }

            if (diagnostics != nullptr)
                diagnostics->requester_candidates += 1;

            const int requester_id =
                default_planner_agent_at_location(env, requester_location);
            if (requester_id < 0 ||
                requester_id >= static_cast<int>(trajLNS.tasks.size()) ||
                requester_id >= static_cast<int>(env->start_states.size()) ||
                requester_id >= static_cast<int>(env->goal_locations.size()) ||
                requester_id == blocker_id ||
                env->goal_locations[requester_id].empty())
            {
                continue;
            }

            const bool requester_improves =
                get_gp_h(trajLNS, requester_id, blocker_location) <
                get_gp_h(trajLNS, requester_id, requester_location);
            if (!requester_improves && require_requester_improves)
            {
                continue;
            }
            if (diagnostics != nullptr && requester_improves)
                diagnostics->requester_improves += 1;

            if (require_requester_fw)
            {
                State requester_state = env->start_states[requester_id];
                if (getAction(
                        requester_state,
                        blocker_location,
                        const_cast<SharedEnvironment*>(env)) != Action::FW)
                {
                    continue;
                }
            }
            if (diagnostics != nullptr)
                diagnostics->requester_forward_aligned += 1;

            if (get_gp_h(trajLNS, blocker_id, requester_location) < blocker_h)
                continue;
            if (blocker_h == INT_MAX)
                continue;
            if (diagnostics != nullptr)
                diagnostics->no_headon += 1;

            if (require_blocker_exit &&
                !default_planner_agent_has_guide_improving_exit(
                    blocker_id,
                    blocker_location,
                    requester_location))
            {
                continue;
            }
            if (diagnostics != nullptr)
            {
                diagnostics->blocker_has_exit += 1;
                diagnostics->admitted_candidates += 1;
                if (bonus != 0)
                    diagnostics->applied_bonus += 1;
            }

            return static_cast<double>(bonus);
        }

        return 0.0;
    }

    static std::vector<int>& branch_entry_blocked_history_until()
    {
        static std::vector<int> until;
        return until;
    }

    static std::vector<int>& branch_entry_blocked_history_location()
    {
        static std::vector<int> location;
        return location;
    }

    static std::vector<int>& branch_entry_blocked_history_count()
    {
        static std::vector<int> count;
        return count;
    }

    static std::vector<int>& branch_entry_requester_cooldown_until()
    {
        static std::vector<int> until;
        return until;
    }

    static std::vector<int>& branch_entry_requester_cooldown_location()
    {
        static std::vector<int> location;
        return location;
    }

    static std::vector<int>& branch_entry_blocked_mouth_until()
    {
        static std::vector<int> until;
        return until;
    }

    bool default_planner_branch_entry_blocked_mouth_recent(
        int mouth,
        int timestep)
    {
        return mouth >= 0 &&
               mouth < static_cast<int>(branch_entry_blocked_mouth_until().size()) &&
               timestep <= branch_entry_blocked_mouth_until()[mouth];
    }

    static int default_planner_branch_entry_blocked_history_bonus_value(
        const SharedEnvironment* env)
    {
        if (!default_planner_maze_a_scope(env))
            return 0;
        return env_int_or_default(
            "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_PRIORITY_BONUS",
            0);
    }

    static bool default_planner_branch_entry_blocked_history_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_branch_entry_blocked_history_bonus_value(env) != 0;
    }

    static int default_planner_branch_entry_requester_cooldown_penalty_value(
        const SharedEnvironment* env)
    {
        if (!default_planner_maze_a_scope(env))
            return 0;
        return env_int_or_default(
            "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_REQUESTER_COOLDOWN_PRIORITY_PENALTY",
            0);
    }

    static bool default_planner_branch_entry_requester_cooldown_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_branch_entry_requester_cooldown_penalty_value(env) != 0;
    }

    static bool default_planner_branch_entry_blocked_mouth_history_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_maze_a_scope(env) &&
               env_int_or_default(
                   "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_ENABLE",
                   0) > 0;
    }

    static void ensure_default_planner_branch_entry_blocked_mouth_history(
        const SharedEnvironment* env)
    {
        if (env == nullptr)
            return;
        if (branch_entry_blocked_mouth_until().size() !=
            static_cast<std::size_t>(env->map.size()))
        {
            branch_entry_blocked_mouth_until().assign(env->map.size(), -1);
        }
    }

    static void reset_default_planner_branch_entry_blocked_history(
        const SharedEnvironment* env)
    {
        if (env == nullptr)
            return;
        branch_entry_blocked_history_until().assign(env->num_of_agents, -1);
        branch_entry_blocked_history_location().assign(env->num_of_agents, -1);
        branch_entry_blocked_history_count().assign(env->num_of_agents, 0);
    }

    static void reset_default_planner_branch_entry_requester_cooldown(
        const SharedEnvironment* env)
    {
        if (env == nullptr)
            return;
        branch_entry_requester_cooldown_until().assign(env->num_of_agents, -1);
        branch_entry_requester_cooldown_location().assign(env->num_of_agents, -1);
    }

    static double default_planner_branch_entry_blocked_history_priority_bonus(
        const SharedEnvironment* env,
        int agent_id,
        int location)
    {
        const int bonus =
            default_planner_branch_entry_blocked_history_bonus_value(env);
        if (bonus == 0 ||
            env == nullptr ||
            agent_id < 0 ||
            agent_id >= static_cast<int>(branch_entry_blocked_history_until().size()) ||
            agent_id >= static_cast<int>(branch_entry_blocked_history_location().size()) ||
            agent_id >= static_cast<int>(branch_entry_blocked_history_count().size()) ||
            location < 0 ||
            location != branch_entry_blocked_history_location()[agent_id] ||
            env->curr_timestep > branch_entry_blocked_history_until()[agent_id] ||
            branch_entry_blocked_history_count()[agent_id] <= 0)
        {
            return 0.0;
        }

        const int max_count = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_MAX_COUNT",
                1));
        return static_cast<double>(
            bonus *
            std::min(
                max_count,
                branch_entry_blocked_history_count()[agent_id]));
    }

    static double default_planner_branch_entry_requester_cooldown_penalty(
        const SharedEnvironment* env,
        int agent_id,
        int location)
    {
        const int penalty =
            default_planner_branch_entry_requester_cooldown_penalty_value(env);
        if (penalty == 0 ||
            env == nullptr ||
            agent_id < 0 ||
            agent_id >= static_cast<int>(branch_entry_requester_cooldown_until().size()) ||
            agent_id >= static_cast<int>(branch_entry_requester_cooldown_location().size()) ||
            location < 0 ||
            location != branch_entry_requester_cooldown_location()[agent_id] ||
            env->curr_timestep > branch_entry_requester_cooldown_until()[agent_id])
        {
            return 0.0;
        }

        return static_cast<double>(penalty);
    }

    static bool default_planner_replan_after_turn_enabled(const SharedEnvironment* env)
    {
        return default_planner_maze_a_scope(env) &&
               env_int_or_default(
                   "LORR_MAZE_A_DEFAULT_PLANNER_REPLAN_AFTER_TURN", 0) != 0;
    }

    static int default_planner_effective_num_steps(
        const SharedEnvironment* env,
        int requested_num_steps)
    {
        int effective_num_steps = requested_num_steps;
        if (default_planner_maze_a_scope(env))
        {
            const int scoped_num_steps = env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_NUM_STEPS", 0);
            if (scoped_num_steps > 0)
            {
                effective_num_steps = scoped_num_steps;
            }
        }
        return std::max(1, effective_num_steps);
    }

    static bool default_planner_timestep_window_enabled(
        const SharedEnvironment* env,
        const char* start_key,
        const char* end_key)
    {
        if (env == nullptr)
            return false;
        const int start_timestep = env_int_or_default(start_key, 0);
        const int end_timestep = env_int_or_default(end_key, 0);
        return env->curr_timestep >= start_timestep &&
               (end_timestep <= 0 || env->curr_timestep < end_timestep);
    }

    static bool default_planner_branch_entry_wait_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_maze_a_scope(env) &&
               env_int_or_default(
                   "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_ENABLE",
                   0) > 0 &&
               default_planner_timestep_window_enabled(
                   env,
                   "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_START_TIMESTEP",
                   "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_END_TIMESTEP");
    }

    static bool default_planner_branch_entry_wait_diagnostics_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_maze_a_scope(env) &&
               env_int_or_default(
                   "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_DIAGNOSTICS_ENABLE",
                   0) > 0;
    }

    static bool default_planner_sync_move_check_waits_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_maze_a_scope(env) &&
               env_int_or_default(
                   "LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_ENABLE",
                   0) > 0;
    }

    static bool default_planner_blocker_turn_release_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_maze_a_scope(env) &&
               env_int_or_default(
                   "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RELEASE_ENABLE",
                   0) > 0;
    }

    static bool default_planner_blocker_turn_pair_release_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_maze_a_scope(env) &&
               env_int_or_default(
                   "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_ENABLE",
                   0) > 0 &&
               default_planner_timestep_window_enabled(
                   env,
                   "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_START_TIMESTEP",
                   "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_END_TIMESTEP");
    }

    static bool default_planner_blocker_turn_reservation_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_maze_a_scope(env) &&
               env_int_or_default(
                   "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_ENABLE",
                   0) > 0 &&
               default_planner_timestep_window_enabled(
                   env,
                   "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_START_TIMESTEP",
                   "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_END_TIMESTEP");
    }

    static bool default_planner_blocker_wants_requester_cell(
        int blocker_id,
        int blocker_location,
        int requester_location)
    {
        return blocker_id >= 0 &&
               blocker_id < static_cast<int>(trajLNS.tasks.size()) &&
               blocker_location >= 0 &&
               requester_location >= 0 &&
               blocker_location < static_cast<int>(trajLNS.neighbors.size()) &&
               requester_location < static_cast<int>(trajLNS.neighbors.size()) &&
               get_gp_h(trajLNS, blocker_id, requester_location) <
                   get_gp_h(trajLNS, blocker_id, blocker_location);
    }

    static bool default_planner_has_shadow_improving_exit(
        int agent_id,
        int location,
        const std::vector<int>& shadow_occupant_by_location)
    {
        if (agent_id < 0 ||
            agent_id >= static_cast<int>(trajLNS.tasks.size()) ||
            location < 0 ||
            location >= static_cast<int>(trajLNS.neighbors.size()))
        {
            return false;
        }

        const int current_h = get_gp_h(trajLNS, agent_id, location);
        for (int neighbor : trajLNS.neighbors[location])
        {
            if (neighbor < 0 ||
                neighbor >= static_cast<int>(shadow_occupant_by_location.size()) ||
                shadow_occupant_by_location[neighbor] != -1)
            {
                continue;
            }
            if (get_gp_h(trajLNS, agent_id, neighbor) < current_h)
                return true;
        }
        return false;
    }

    static bool default_planner_pair_release_two_step_shadow_ok(
        int requester_id,
        int requester_location,
        int blocked_target,
        int blocker_id,
        int blocker_destination)
    {
        if (requester_id < 0 ||
            blocker_id < 0 ||
            requester_location < 0 ||
            blocked_target < 0 ||
            blocker_destination < 0 ||
            requester_id >= static_cast<int>(trajLNS.tasks.size()) ||
            blocker_id >= static_cast<int>(trajLNS.tasks.size()) ||
            requester_location >= static_cast<int>(prev_decision.size()) ||
            blocked_target >= static_cast<int>(prev_decision.size()) ||
            blocker_destination >= static_cast<int>(prev_decision.size()) ||
            blocked_target >= static_cast<int>(trajLNS.neighbors.size()) ||
            blocker_destination >= static_cast<int>(trajLNS.neighbors.size()))
        {
            return false;
        }

        std::vector<int> shadow_occupant_by_location = prev_decision;
        if (requester_location < static_cast<int>(shadow_occupant_by_location.size()))
            shadow_occupant_by_location[requester_location] = -1;
        shadow_occupant_by_location[blocked_target] = requester_id;
        shadow_occupant_by_location[blocker_destination] = blocker_id;

        const bool blocker_has_exit =
            default_planner_has_shadow_improving_exit(
                blocker_id,
                blocker_destination,
                shadow_occupant_by_location);
        if (!blocker_has_exit)
            return false;

        const int requester_h =
            get_gp_h(trajLNS, requester_id, blocked_target);
        for (int neighbor : trajLNS.neighbors[blocked_target])
        {
            if (neighbor < 0 ||
                neighbor >= static_cast<int>(shadow_occupant_by_location.size()) ||
                get_gp_h(trajLNS, requester_id, neighbor) >= requester_h)
            {
                continue;
            }
            if (shadow_occupant_by_location[neighbor] == -1)
                return true;
            if (neighbor == blocker_destination)
                return true;
        }
        return false;
    }

    static bool default_planner_pair_release_blocker_shadow_ok(
        int requester_location,
        int blocked_target,
        int blocker_id,
        int blocker_destination)
    {
        if (blocker_id < 0 ||
            requester_location < 0 ||
            blocked_target < 0 ||
            blocker_destination < 0 ||
            blocker_id >= static_cast<int>(trajLNS.tasks.size()) ||
            requester_location >= static_cast<int>(prev_decision.size()) ||
            blocked_target >= static_cast<int>(prev_decision.size()) ||
            blocker_destination >= static_cast<int>(prev_decision.size()))
        {
            return false;
        }

        std::vector<int> shadow_occupant_by_location = prev_decision;
        shadow_occupant_by_location[requester_location] = -1;
        shadow_occupant_by_location[blocked_target] = -1;
        shadow_occupant_by_location[blocker_destination] = blocker_id;
        return default_planner_has_shadow_improving_exit(
            blocker_id,
            blocker_destination,
            shadow_occupant_by_location);
    }

    static bool default_planner_turn_reservation_release_shadow_ok(
        int requester_location,
        int blocked_target,
        int blocker_id,
        int blocker_reservation)
    {
        if (blocker_id < 0 ||
            requester_location < 0 ||
            blocked_target < 0 ||
            blocker_reservation < 0 ||
            blocker_id >= static_cast<int>(trajLNS.tasks.size()) ||
            requester_location >= static_cast<int>(prev_decision.size()) ||
            blocked_target >= static_cast<int>(prev_decision.size()) ||
            blocker_reservation >= static_cast<int>(prev_decision.size()))
        {
            return false;
        }

        std::vector<int> shadow_occupant_by_location = prev_decision;
        shadow_occupant_by_location[requester_location] = -1;
        shadow_occupant_by_location[blocked_target] = -1;
        shadow_occupant_by_location[blocker_reservation] = blocker_id;
        return default_planner_has_shadow_improving_exit(
            blocker_id,
            blocker_reservation,
            shadow_occupant_by_location);
    }

    static bool degree_in_env_window(
        int degree,
        const char* min_key,
        const char* max_key)
    {
        const int min_degree = env_int_or_default(min_key, 0);
        const int max_degree = env_int_or_default(max_key, -1);
        return degree >= min_degree &&
               (max_degree < 0 || degree <= max_degree);
    }

    struct BranchEntryWaitDiagnostics
    {
        int timestep = -1;
        std::int64_t calls = 0;
        std::int64_t fw_actions = 0;
        std::int64_t entry_candidates = 0;
        std::int64_t congested_candidates = 0;
        std::int64_t applied_waits = 0;
    };

    struct MoveCheckWaitDiagnostics
    {
        int timestep = -1;
        std::int64_t calls = 0;
        std::int64_t fw_before = 0;
        std::int64_t demoted_waits = 0;
        std::int64_t current_dead_end = 0;
        std::int64_t current_corridor = 0;
        std::int64_t current_junction = 0;
        std::int64_t target_dead_end = 0;
        std::int64_t target_corridor = 0;
        std::int64_t target_junction = 0;
        std::int64_t chain_depth_sum = 0;
        std::int64_t chain_depth_1 = 0;
        std::int64_t chain_depth_2 = 0;
        std::int64_t chain_depth_3 = 0;
        std::int64_t chain_depth_4plus = 0;
        std::int64_t followup_target_checks = 0;
        std::int64_t followup_target_free = 0;
        std::int64_t followup_target_occupied = 0;
        std::int64_t followup_target_invalid = 0;
        std::int64_t blocker_valid = 0;
        std::int64_t blocker_before_fw = 0;
        std::int64_t blocker_before_wait = 0;
        std::int64_t blocker_before_turn = 0;
        std::int64_t blocker_before_other = 0;
        std::int64_t blocker_empty_neighbor_sum = 0;
        std::int64_t blocker_has_empty_neighbor = 0;
        std::int64_t blocker_improving_empty_neighbor_sum = 0;
        std::int64_t blocker_has_improving_empty_neighbor = 0;
        std::int64_t blocker_wants_requester_cell = 0;
        std::int64_t blocker_has_other_improving_neighbor = 0;
        std::int64_t blocker_other_improving_neighbor_sum = 0;
        std::int64_t branch_entry_demoted_waits = 0;
        std::int64_t corridor_head_on_demoted_waits = 0;
        int chain_depth_max = 0;
    };

    static BranchEntryWaitDiagnostics& branch_entry_wait_diagnostics()
    {
        static BranchEntryWaitDiagnostics diagnostics;
        return diagnostics;
    }

    static MoveCheckWaitDiagnostics& move_check_wait_diagnostics()
    {
        static MoveCheckWaitDiagnostics diagnostics;
        return diagnostics;
    }

    static bool default_planner_move_check_wait_diagnostics_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_maze_a_scope(env) &&
               env_int_or_default(
                   "LORR_MAZE_A_DEFAULT_PLANNER_MOVE_CHECK_WAIT_DIAGNOSTICS_ENABLE",
                   0) > 0;
    }

    static std::vector<int>& pending_move_check_wait_targets()
    {
        static std::vector<int> targets;
        return targets;
    }

    static void flush_branch_entry_wait_diagnostics_if_due(
        BranchEntryWaitDiagnostics& diagnostics)
    {
        if (diagnostics.timestep < 0 || diagnostics.calls == 0)
            return;
        std::cout << "[LORR_MAZE_A_BRANCH_ENTRY_WAIT_DIAGNOSTICS]"
                  << " timestep=" << diagnostics.timestep
                  << " calls=" << diagnostics.calls
                  << " fw_actions=" << diagnostics.fw_actions
                  << " entry_candidates=" << diagnostics.entry_candidates
                  << " congested_candidates="
                  << diagnostics.congested_candidates
                  << " applied_waits=" << diagnostics.applied_waits
                  << std::endl;
    }

    static void advance_branch_entry_wait_diagnostics(
        const SharedEnvironment* env,
        BranchEntryWaitDiagnostics& diagnostics)
    {
        const int timestep = env == nullptr ? 0 : env->curr_timestep;
        const int interval = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_DIAGNOSTICS_INTERVAL",
                100));
        if (diagnostics.calls >= interval)
        {
            flush_branch_entry_wait_diagnostics_if_due(diagnostics);
            diagnostics = BranchEntryWaitDiagnostics{};
        }
        if (diagnostics.timestep < 0)
            diagnostics.timestep = timestep;
        diagnostics.calls += 1;
    }

    static void flush_move_check_wait_diagnostics_if_due(
        MoveCheckWaitDiagnostics& diagnostics)
    {
        if (diagnostics.timestep < 0 || diagnostics.calls == 0)
            return;
        std::cout << "[LORR_MAZE_A_MOVE_CHECK_WAIT_DIAGNOSTICS]"
                  << " timestep=" << diagnostics.timestep
                  << " calls=" << diagnostics.calls
                  << " fw_before=" << diagnostics.fw_before
                  << " demoted_waits=" << diagnostics.demoted_waits
                  << " current_dead_end=" << diagnostics.current_dead_end
                  << " current_corridor=" << diagnostics.current_corridor
                  << " current_junction=" << diagnostics.current_junction
                  << " target_dead_end=" << diagnostics.target_dead_end
                  << " target_corridor=" << diagnostics.target_corridor
                  << " target_junction=" << diagnostics.target_junction
                  << " chain_depth_sum=" << diagnostics.chain_depth_sum
                  << " chain_depth_max=" << diagnostics.chain_depth_max
                  << " chain_depth_1=" << diagnostics.chain_depth_1
                  << " chain_depth_2=" << diagnostics.chain_depth_2
                  << " chain_depth_3=" << diagnostics.chain_depth_3
                  << " chain_depth_4plus=" << diagnostics.chain_depth_4plus
                  << " followup_target_checks="
                  << diagnostics.followup_target_checks
                  << " followup_target_free="
                  << diagnostics.followup_target_free
                  << " followup_target_occupied="
                  << diagnostics.followup_target_occupied
                  << " followup_target_invalid="
                  << diagnostics.followup_target_invalid
                  << " blocker_valid=" << diagnostics.blocker_valid
                  << " blocker_before_fw=" << diagnostics.blocker_before_fw
                  << " blocker_before_wait=" << diagnostics.blocker_before_wait
                  << " blocker_before_turn=" << diagnostics.blocker_before_turn
                  << " blocker_before_other=" << diagnostics.blocker_before_other
                  << " blocker_empty_neighbor_sum="
                  << diagnostics.blocker_empty_neighbor_sum
                  << " blocker_has_empty_neighbor="
                  << diagnostics.blocker_has_empty_neighbor
                  << " blocker_improving_empty_neighbor_sum="
                  << diagnostics.blocker_improving_empty_neighbor_sum
                  << " blocker_has_improving_empty_neighbor="
                  << diagnostics.blocker_has_improving_empty_neighbor
                  << " blocker_wants_requester_cell="
                  << diagnostics.blocker_wants_requester_cell
                  << " blocker_has_other_improving_neighbor="
                  << diagnostics.blocker_has_other_improving_neighbor
                  << " blocker_other_improving_neighbor_sum="
                  << diagnostics.blocker_other_improving_neighbor_sum
                  << " branch_entry_demoted_waits="
                  << diagnostics.branch_entry_demoted_waits
                  << " corridor_head_on_demoted_waits="
                  << diagnostics.corridor_head_on_demoted_waits
                  << std::endl;
    }

    static void advance_move_check_wait_diagnostics(
        const SharedEnvironment* env,
        MoveCheckWaitDiagnostics& diagnostics)
    {
        const int timestep = env == nullptr ? 0 : env->curr_timestep;
        const int interval = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_MOVE_CHECK_WAIT_DIAGNOSTICS_INTERVAL",
                100));
        if (diagnostics.calls >= interval)
        {
            flush_move_check_wait_diagnostics_if_due(diagnostics);
            diagnostics = MoveCheckWaitDiagnostics{};
        }
        if (diagnostics.timestep < 0)
            diagnostics.timestep = timestep;
        diagnostics.calls += 1;
    }

    static void add_degree_bucket(
        int degree,
        std::int64_t& dead_end,
        std::int64_t& corridor,
        std::int64_t& junction)
    {
        if (degree == 1)
            dead_end += 1;
        else if (degree == 2)
            corridor += 1;
        else if (degree >= 3)
            junction += 1;
    }

    static int move_check_wait_chain_depth(
        int agent_id,
        const std::vector<Action>& actions_before_move_check)
    {
        int depth = 0;
        int current_agent = agent_id;
        std::vector<char> seen(actions_before_move_check.size(), 0);
        while (current_agent >= 0 &&
               current_agent < static_cast<int>(actions_before_move_check.size()) &&
               current_agent < static_cast<int>(decided.size()) &&
               actions_before_move_check[current_agent] == Action::FW &&
               !seen[current_agent])
        {
            seen[current_agent] = 1;
            depth += 1;
            const int target = decided[current_agent].loc;
            if (target < 0 ||
                target >= static_cast<int>(prev_decision.size()))
            {
                break;
            }
            const int next_agent = prev_decision[target];
            if (next_agent < 0 || next_agent == current_agent)
                break;
            current_agent = next_agent;
        }
        return depth;
    }

    static void record_pending_move_check_wait_targets(
        MoveCheckWaitDiagnostics& diagnostics)
    {
        std::vector<int>& pending_targets =
            pending_move_check_wait_targets();
        for (int target : pending_targets)
        {
            diagnostics.followup_target_checks += 1;
            if (target < 0 ||
                target >= static_cast<int>(prev_decision.size()))
            {
                diagnostics.followup_target_invalid += 1;
            }
            else if (prev_decision[target] == -1)
            {
                diagnostics.followup_target_free += 1;
            }
            else
            {
                diagnostics.followup_target_occupied += 1;
            }
        }
        pending_targets.clear();
    }

    static bool default_planner_branch_window_is_congested(
        const SharedEnvironment* env,
        int previous_location,
        int entry_location,
        int max_depth,
        int min_occupied,
        int max_empty)
    {
        if (env == nullptr ||
            previous_location < 0 ||
            entry_location < 0 ||
            previous_location >= static_cast<int>(trajLNS.neighbors.size()) ||
            entry_location >= static_cast<int>(trajLNS.neighbors.size()))
        {
            return false;
        }

        int occupied_count = 0;
        int empty_count = 0;
        int previous = previous_location;
        int current = entry_location;
        for (int depth = 0; depth < max_depth; ++depth)
        {
            if (current < 0 ||
                current >= static_cast<int>(trajLNS.neighbors.size()) ||
                current >= static_cast<int>(prev_decision.size()))
            {
                break;
            }

            if (prev_decision[current] >= 0)
                occupied_count += 1;
            else
                empty_count += 1;

            if (trajLNS.neighbors[current].size() >= 3)
                break;

            int next = -1;
            for (int neighbor : trajLNS.neighbors[current])
            {
                if (neighbor != previous)
                {
                    next = neighbor;
                    break;
                }
            }
            if (next < 0)
                break;
            previous = current;
            current = next;
        }

        return occupied_count >= min_occupied &&
               (max_empty < 0 || empty_count <= max_empty);
    }

    static void apply_default_planner_branch_entry_wait_pacing(
        SharedEnvironment* env,
        std::vector<Action>& one_step_actions)
    {
        const bool pacing_enabled =
            default_planner_branch_entry_wait_enabled(env);
        const bool diagnostics_enabled =
            default_planner_branch_entry_wait_diagnostics_enabled(env);
        if (!pacing_enabled && !diagnostics_enabled)
            return;
        BranchEntryWaitDiagnostics& diagnostics =
            branch_entry_wait_diagnostics();
        if (diagnostics_enabled)
            advance_branch_entry_wait_diagnostics(env, diagnostics);

        const int max_depth = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MAX_DEPTH",
                8));
        const int min_occupied = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MIN_OCCUPIED",
                2));
        const int max_empty = env_int_or_default(
            "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MAX_EMPTY",
            2);
        const int max_waits_per_step = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_WAIT_MAX_AGENTS_PER_STEP",
                1));

        int applied_waits = 0;
        for (int agent_id : ids)
        {
            if (applied_waits >= max_waits_per_step)
                break;
            if (agent_id < 0 ||
                agent_id >= static_cast<int>(one_step_actions.size()) ||
                one_step_actions[agent_id] != Action::FW)
            {
                continue;
            }
            if (diagnostics_enabled)
                diagnostics.fw_actions += 1;

            const int current_location = prev_states[agent_id].location;
            const int entry_location = decided[agent_id].loc;
            if (current_location < 0 ||
                entry_location < 0 ||
                current_location >= static_cast<int>(trajLNS.neighbors.size()) ||
                entry_location >= static_cast<int>(trajLNS.neighbors.size()) ||
                trajLNS.neighbors[current_location].size() < 3 ||
                trajLNS.neighbors[entry_location].size() > 2 ||
                get_gp_h(trajLNS, agent_id, entry_location) >=
                    get_gp_h(trajLNS, agent_id, current_location))
            {
                continue;
            }
            if (diagnostics_enabled)
                diagnostics.entry_candidates += 1;

            if (!default_planner_branch_window_is_congested(
                    env,
                    current_location,
                    entry_location,
                    max_depth,
                    min_occupied,
                    max_empty))
            {
                continue;
            }
            if (diagnostics_enabled)
                diagnostics.congested_candidates += 1;
            if (!pacing_enabled || applied_waits >= max_waits_per_step)
                continue;

            bool other_agent_enters_current_location = false;
            for (int other_id = 0;
                 other_id < static_cast<int>(one_step_actions.size());
                 ++other_id)
            {
                if (other_id != agent_id &&
                    one_step_actions[other_id] == Action::FW &&
                    other_id < static_cast<int>(decided.size()) &&
                    decided[other_id].loc == current_location)
                {
                    other_agent_enters_current_location = true;
                    break;
                }
            }
            if (other_agent_enters_current_location)
                continue;

            one_step_actions[agent_id] = Action::W;
            decided[agent_id] = DCR({current_location, DONE::DONE});
            next_states[agent_id] = State(current_location, -1, -1);
            applied_waits += 1;
            if (diagnostics_enabled)
                diagnostics.applied_waits += 1;
        }
    }

    static void sync_default_planner_move_check_waits(
        SharedEnvironment* env,
        const std::vector<Action>& actions_before_move_check,
        const std::vector<Action>& one_step_actions)
    {
        if (!default_planner_sync_move_check_waits_enabled(env))
            return;

        const int min_chain_depth = std::max(
            0,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_MIN_CHAIN_DEPTH",
                0));
        const int max_chain_depth = env_int_or_default(
            "LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_MAX_CHAIN_DEPTH",
            -1);
        for (int agent_id = 0;
             agent_id < static_cast<int>(one_step_actions.size());
             ++agent_id)
        {
            if (one_step_actions[agent_id] != Action::W ||
                agent_id >= static_cast<int>(actions_before_move_check.size()) ||
                actions_before_move_check[agent_id] != Action::FW ||
                agent_id >= static_cast<int>(prev_states.size()) ||
                agent_id >= static_cast<int>(decided.size()) ||
                agent_id >= static_cast<int>(next_states.size()))
            {
                continue;
            }

            const int current_location = prev_states[agent_id].location;
            const int target_location = decided[agent_id].loc;
            if (current_location < 0 ||
                target_location < 0 ||
                target_location == current_location ||
                current_location >= static_cast<int>(trajLNS.neighbors.size()) ||
                target_location >= static_cast<int>(trajLNS.neighbors.size()))
            {
                continue;
            }
            const int chain_depth =
                move_check_wait_chain_depth(agent_id, actions_before_move_check);
            if (chain_depth < min_chain_depth ||
                (max_chain_depth >= 0 && chain_depth > max_chain_depth))
            {
                continue;
            }
            if (!degree_in_env_window(
                    static_cast<int>(trajLNS.neighbors[current_location].size()),
                    "LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_CURRENT_MIN_DEGREE",
                    "LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_CURRENT_MAX_DEGREE") ||
                !degree_in_env_window(
                    static_cast<int>(trajLNS.neighbors[target_location].size()),
                    "LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_TARGET_MIN_DEGREE",
                    "LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_TARGET_MAX_DEGREE"))
            {
                continue;
            }
            if (env_int_or_default(
                    "LORR_MAZE_A_DEFAULT_PLANNER_SYNC_MOVE_CHECK_WAITS_REQUIRE_BLOCKER_WANTS_REQUESTER_CELL",
                    0) > 0)
            {
                const int blocker_id =
                    target_location >= 0 &&
                    target_location < static_cast<int>(prev_decision.size())
                        ? prev_decision[target_location]
                        : -1;
                if (blocker_id < 0 ||
                    blocker_id >= static_cast<int>(trajLNS.tasks.size()) ||
                    get_gp_h(trajLNS, blocker_id, current_location) >=
                        get_gp_h(trajLNS, blocker_id, target_location))
                {
                    continue;
                }
            }

            decided[agent_id] = DCR({current_location, DONE::DONE});
            next_states[agent_id] = State(current_location, -1, -1);
        }
    }

    static bool default_planner_location_has_inbound_fw(
        int location,
        int ignored_agent_id,
        const std::vector<Action>& one_step_actions)
    {
        for (int agent_id = 0;
             agent_id < static_cast<int>(one_step_actions.size()) &&
             agent_id < static_cast<int>(decided.size());
             ++agent_id)
        {
            if (agent_id != ignored_agent_id &&
                one_step_actions[agent_id] == Action::FW &&
                decided[agent_id].loc == location)
            {
                return true;
            }
        }
        return false;
    }

    static void apply_default_planner_blocker_turn_release(
        SharedEnvironment* env,
        const std::vector<Action>& actions_before_move_check,
        std::vector<Action>& one_step_actions)
    {
        if (!default_planner_blocker_turn_release_enabled(env) ||
            actions_before_move_check.empty())
        {
            return;
        }

        const int max_repairs_per_step = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RELEASE_MAX_REPAIRS_PER_STEP",
                1));
        int applied_repairs = 0;
        std::vector<char> repaired(one_step_actions.size(), 0);
        std::vector<char> reserved_locations(prev_decision.size(), 0);

        for (int requester_id = 0;
             requester_id < static_cast<int>(one_step_actions.size()) &&
             requester_id < static_cast<int>(actions_before_move_check.size()) &&
             requester_id < static_cast<int>(prev_states.size()) &&
             requester_id < static_cast<int>(decided.size()) &&
             applied_repairs < max_repairs_per_step;
             ++requester_id)
        {
            if (actions_before_move_check[requester_id] != Action::FW ||
                one_step_actions[requester_id] != Action::W)
            {
                continue;
            }

            const int blocked_target = decided[requester_id].loc;
            if (blocked_target < 0 ||
                blocked_target >= static_cast<int>(prev_decision.size()) ||
                blocked_target >= static_cast<int>(trajLNS.neighbors.size()))
            {
                continue;
            }

            const int blocker_id = prev_decision[blocked_target];
            if (blocker_id < 0 ||
                blocker_id >= static_cast<int>(one_step_actions.size()) ||
                blocker_id >= static_cast<int>(actions_before_move_check.size()) ||
                blocker_id >= static_cast<int>(prev_states.size()) ||
                blocker_id >= static_cast<int>(decided.size()) ||
                repaired[blocker_id])
            {
                continue;
            }
            if (prev_states[blocker_id].location != blocked_target ||
                (actions_before_move_check[blocker_id] != Action::CR &&
                 actions_before_move_check[blocker_id] != Action::CCR))
            {
                continue;
            }

            const int blocker_current_h =
                get_gp_h(trajLNS, blocker_id, blocked_target);
            int best_neighbor = -1;
            int best_neighbor_h = blocker_current_h;
            for (int neighbor : trajLNS.neighbors[blocked_target])
            {
                if (neighbor < 0 ||
                    neighbor >= static_cast<int>(prev_decision.size()) ||
                    prev_decision[neighbor] != -1 ||
                    reserved_locations[neighbor] ||
                    default_planner_location_has_inbound_fw(
                        neighbor,
                        blocker_id,
                        one_step_actions))
                {
                    continue;
                }

                const int neighbor_h =
                    get_gp_h(trajLNS, blocker_id, neighbor);
                if (neighbor_h >= best_neighbor_h)
                    continue;

                Action release_action =
                    getAction(prev_states[blocker_id], neighbor, env);
                if (release_action != Action::FW)
                    continue;

                best_neighbor = neighbor;
                best_neighbor_h = neighbor_h;
            }
            if (best_neighbor < 0)
                continue;

            one_step_actions[blocker_id] = Action::FW;
            decided[blocker_id] = DCR({best_neighbor, DONE::NOT_DONE});
            next_states[blocker_id] = State(best_neighbor, -1, -1);
            repaired[blocker_id] = 1;
            reserved_locations[best_neighbor] = 1;
            applied_repairs += 1;
        }
    }

    static void apply_default_planner_blocker_turn_pair_release(
        SharedEnvironment* env,
        const std::vector<Action>& actions_before_move_check,
        std::vector<Action>& one_step_actions)
    {
        if (!default_planner_blocker_turn_pair_release_enabled(env) ||
            actions_before_move_check.empty())
        {
            return;
        }

        const int max_repairs_per_step = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_MAX_REPAIRS_PER_STEP",
                1));
        int applied_repairs = 0;
        std::vector<char> repaired(one_step_actions.size(), 0);
        std::vector<char> reserved_locations(prev_decision.size(), 0);

        for (int requester_id = 0;
             requester_id < static_cast<int>(one_step_actions.size()) &&
             requester_id < static_cast<int>(actions_before_move_check.size()) &&
             requester_id < static_cast<int>(prev_states.size()) &&
             requester_id < static_cast<int>(decided.size()) &&
             applied_repairs < max_repairs_per_step;
             ++requester_id)
        {
            if (actions_before_move_check[requester_id] != Action::FW ||
                one_step_actions[requester_id] != Action::W)
            {
                continue;
            }

            const int requester_current = prev_states[requester_id].location;
            const int blocked_target = decided[requester_id].loc;
            if (requester_current < 0 ||
                blocked_target < 0 ||
                requester_current == blocked_target ||
                requester_current >=
                    static_cast<int>(trajLNS.neighbors.size()) ||
                blocked_target >= static_cast<int>(prev_decision.size()) ||
                blocked_target >= static_cast<int>(trajLNS.neighbors.size()) ||
                default_planner_location_has_inbound_fw(
                    blocked_target,
                    requester_id,
                    one_step_actions))
            {
                continue;
            }
            if (!degree_in_env_window(
                    static_cast<int>(trajLNS.neighbors[requester_current].size()),
                    "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_CURRENT_MIN_DEGREE",
                    "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_CURRENT_MAX_DEGREE") ||
                !degree_in_env_window(
                    static_cast<int>(trajLNS.neighbors[blocked_target].size()),
                    "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_TARGET_MIN_DEGREE",
                    "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_TARGET_MAX_DEGREE"))
            {
                continue;
            }

            const int blocker_id = prev_decision[blocked_target];
            if (blocker_id < 0 ||
                blocker_id >= static_cast<int>(one_step_actions.size()) ||
                blocker_id >= static_cast<int>(actions_before_move_check.size()) ||
                blocker_id >= static_cast<int>(prev_states.size()) ||
                blocker_id >= static_cast<int>(decided.size()) ||
                repaired[blocker_id] ||
                repaired[requester_id])
            {
                continue;
            }
            if (prev_states[blocker_id].location != blocked_target ||
                (actions_before_move_check[blocker_id] != Action::CR &&
                 actions_before_move_check[blocker_id] != Action::CCR))
            {
                continue;
            }

            const int blocker_current_h =
                get_gp_h(trajLNS, blocker_id, blocked_target);
            const int blocker_wants_requester_mode = env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_BLOCKER_WANTS_REQUESTER_MODE",
                0);
            if (blocker_wants_requester_mode != 0)
            {
                const bool blocker_wants_requester =
                    default_planner_blocker_wants_requester_cell(
                        blocker_id,
                        blocked_target,
                        requester_current);
                if ((blocker_wants_requester_mode > 0 &&
                     !blocker_wants_requester) ||
                    (blocker_wants_requester_mode < 0 &&
                     blocker_wants_requester))
                {
                    continue;
                }
            }
            int best_neighbor = -1;
            int best_neighbor_h = blocker_current_h;
            for (int neighbor : trajLNS.neighbors[blocked_target])
            {
                if (neighbor < 0 ||
                    neighbor >= static_cast<int>(prev_decision.size()) ||
                    neighbor == requester_current ||
                    prev_decision[neighbor] != -1 ||
                    reserved_locations[neighbor] ||
                    default_planner_location_has_inbound_fw(
                        neighbor,
                        blocker_id,
                        one_step_actions))
                {
                    continue;
                }

                const int neighbor_h =
                    get_gp_h(trajLNS, blocker_id, neighbor);
                if (neighbor_h >= best_neighbor_h)
                    continue;

                Action release_action =
                    getAction(prev_states[blocker_id], neighbor, env);
                if (release_action != Action::FW)
                    continue;

                best_neighbor = neighbor;
                best_neighbor_h = neighbor_h;
            }
            if (best_neighbor < 0)
                continue;
            int two_step_shadow_mode = env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_TWO_STEP_SHADOW_MODE",
                0);
            if (two_step_shadow_mode == 0 &&
                env_int_or_default(
                    "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_PAIR_RELEASE_REQUIRE_TWO_STEP_SHADOW",
                    0) > 0)
            {
                two_step_shadow_mode = 2;
            }
            if ((two_step_shadow_mode == 1 &&
                 !default_planner_pair_release_blocker_shadow_ok(
                     requester_current,
                     blocked_target,
                     blocker_id,
                     best_neighbor)) ||
                (two_step_shadow_mode >= 2 &&
                 !default_planner_pair_release_two_step_shadow_ok(
                     requester_id,
                     requester_current,
                     blocked_target,
                     blocker_id,
                     best_neighbor)))
            {
                continue;
            }

            one_step_actions[blocker_id] = Action::FW;
            decided[blocker_id] = DCR({best_neighbor, DONE::NOT_DONE});
            next_states[blocker_id] = State(best_neighbor, -1, -1);

            one_step_actions[requester_id] = Action::FW;
            decided[requester_id] = DCR({blocked_target, DONE::NOT_DONE});
            next_states[requester_id] = State(blocked_target, -1, -1);

            repaired[blocker_id] = 1;
            repaired[requester_id] = 1;
            reserved_locations[best_neighbor] = 1;
            reserved_locations[blocked_target] = 1;
            applied_repairs += 1;
        }
    }

    static void apply_default_planner_blocker_turn_reservation(
        SharedEnvironment* env,
        const std::vector<Action>& actions_before_move_check,
        std::vector<Action>& one_step_actions)
    {
        if (!default_planner_blocker_turn_reservation_enabled(env) ||
            actions_before_move_check.empty())
        {
            return;
        }

        const int max_reservations_per_step = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_MAX_PER_STEP",
                1));
        const bool require_same_turn_action =
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_REQUIRE_SAME_TURN_ACTION",
                1) > 0;
        int applied_reservations = 0;
        std::vector<char> reserved_locations(prev_decision.size(), 0);
        std::vector<char> repaired(one_step_actions.size(), 0);

        for (int requester_id = 0;
             requester_id < static_cast<int>(one_step_actions.size()) &&
             requester_id < static_cast<int>(actions_before_move_check.size()) &&
             requester_id < static_cast<int>(prev_states.size()) &&
             requester_id < static_cast<int>(decided.size()) &&
             applied_reservations < max_reservations_per_step;
             ++requester_id)
        {
            if (actions_before_move_check[requester_id] != Action::FW ||
                one_step_actions[requester_id] != Action::W)
            {
                continue;
            }

            const int requester_current = prev_states[requester_id].location;
            const int blocked_target = decided[requester_id].loc;
            if (requester_current < 0 ||
                blocked_target < 0 ||
                requester_current == blocked_target ||
                requester_current >=
                    static_cast<int>(trajLNS.neighbors.size()) ||
                blocked_target >= static_cast<int>(prev_decision.size()) ||
                blocked_target >= static_cast<int>(trajLNS.neighbors.size()))
            {
                continue;
            }
            if (!degree_in_env_window(
                    static_cast<int>(trajLNS.neighbors[requester_current].size()),
                    "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_CURRENT_MIN_DEGREE",
                    "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_CURRENT_MAX_DEGREE") ||
                !degree_in_env_window(
                    static_cast<int>(trajLNS.neighbors[blocked_target].size()),
                    "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_TARGET_MIN_DEGREE",
                    "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_TARGET_MAX_DEGREE"))
            {
                continue;
            }
            const int min_chain_depth = std::max(
                0,
                env_int_or_default(
                    "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_MIN_CHAIN_DEPTH",
                    0));
            const int max_chain_depth = env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_MAX_CHAIN_DEPTH",
                -1);
            const int chain_depth =
                move_check_wait_chain_depth(requester_id, actions_before_move_check);
            if (chain_depth < min_chain_depth ||
                (max_chain_depth >= 0 && chain_depth > max_chain_depth))
            {
                continue;
            }

            const int blocker_id = prev_decision[blocked_target];
            if (blocker_id < 0 ||
                blocker_id >= static_cast<int>(one_step_actions.size()) ||
                blocker_id >= static_cast<int>(actions_before_move_check.size()) ||
                blocker_id >= static_cast<int>(prev_states.size()) ||
                blocker_id >= static_cast<int>(decided.size()) ||
                repaired[blocker_id] ||
                repaired[requester_id])
            {
                continue;
            }
            if (prev_states[blocker_id].location != blocked_target ||
                (actions_before_move_check[blocker_id] != Action::CR &&
                 actions_before_move_check[blocker_id] != Action::CCR))
            {
                continue;
            }

            const int blocker_wants_requester_mode = env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_BLOCKER_WANTS_REQUESTER_MODE",
                0);
            if (blocker_wants_requester_mode != 0)
            {
                const bool blocker_wants_requester =
                    default_planner_blocker_wants_requester_cell(
                        blocker_id,
                        blocked_target,
                        requester_current);
                if ((blocker_wants_requester_mode > 0 &&
                     !blocker_wants_requester) ||
                    (blocker_wants_requester_mode < 0 &&
                     blocker_wants_requester))
                {
                    continue;
                }
            }

            const int blocker_current_h =
                get_gp_h(trajLNS, blocker_id, blocked_target);
            int best_neighbor = -1;
            int best_neighbor_h = blocker_current_h;
            Action best_action = Action::NA;
            for (int neighbor : trajLNS.neighbors[blocked_target])
            {
                if (neighbor < 0 ||
                    neighbor >= static_cast<int>(prev_decision.size()) ||
                    neighbor == requester_current ||
                    prev_decision[neighbor] != -1 ||
                    reserved_locations[neighbor] ||
                    default_planner_location_has_inbound_fw(
                        neighbor,
                        blocker_id,
                        one_step_actions))
                {
                    continue;
                }

                const int neighbor_h =
                    get_gp_h(trajLNS, blocker_id, neighbor);
                if (neighbor_h >= best_neighbor_h)
                    continue;

                const Action action_to_neighbor =
                    getAction(prev_states[blocker_id], neighbor, env);
                if (action_to_neighbor != Action::CR &&
                    action_to_neighbor != Action::CCR)
                {
                    continue;
                }
                if (require_same_turn_action &&
                    action_to_neighbor != actions_before_move_check[blocker_id])
                {
                    continue;
                }

                best_neighbor = neighbor;
                best_neighbor_h = neighbor_h;
                best_action = action_to_neighbor;
            }
            if (best_neighbor < 0)
                continue;
            if (env_int_or_default(
                    "LORR_MAZE_A_DEFAULT_PLANNER_BLOCKER_TURN_RESERVATION_REQUIRE_RELEASE_SHADOW",
                    0) > 0 &&
                !default_planner_turn_reservation_release_shadow_ok(
                    requester_current,
                    blocked_target,
                    blocker_id,
                    best_neighbor))
            {
                continue;
            }

            one_step_actions[blocker_id] = best_action;
            decided[blocker_id] = DCR({best_neighbor, DONE::NOT_DONE});
            next_states[blocker_id] = State(best_neighbor, -1, -1);
            repaired[blocker_id] = 1;
            reserved_locations[best_neighbor] = 1;
            applied_reservations += 1;
        }
    }

    static void record_default_planner_move_check_wait_diagnostics(
        SharedEnvironment* env,
        const std::vector<Action>& actions_before_move_check,
        const std::vector<Action>& one_step_actions)
    {
        if (!default_planner_move_check_wait_diagnostics_enabled(env))
            return;

        MoveCheckWaitDiagnostics& diagnostics =
            move_check_wait_diagnostics();
        advance_move_check_wait_diagnostics(env, diagnostics);
        record_pending_move_check_wait_targets(diagnostics);
        std::vector<int>& pending_targets =
            pending_move_check_wait_targets();
        for (int agent_id = 0;
             agent_id < static_cast<int>(one_step_actions.size()) &&
             agent_id < static_cast<int>(actions_before_move_check.size()) &&
             agent_id < static_cast<int>(prev_states.size()) &&
             agent_id < static_cast<int>(decided.size());
             ++agent_id)
        {
            if (actions_before_move_check[agent_id] != Action::FW)
                continue;
            diagnostics.fw_before += 1;
            if (one_step_actions[agent_id] != Action::W)
                continue;

            diagnostics.demoted_waits += 1;
            const int current_location = prev_states[agent_id].location;
            const int target_location = decided[agent_id].loc;
            pending_targets.push_back(target_location);
            const int blocker_id =
                target_location >= 0 &&
                target_location < static_cast<int>(prev_decision.size())
                    ? prev_decision[target_location]
                    : -1;
            if (blocker_id >= 0 &&
                blocker_id < static_cast<int>(actions_before_move_check.size()) &&
                blocker_id < static_cast<int>(trajLNS.tasks.size()) &&
                target_location >= 0 &&
                target_location < static_cast<int>(trajLNS.neighbors.size()))
            {
                diagnostics.blocker_valid += 1;
                const Action blocker_action =
                    actions_before_move_check[blocker_id];
                if (blocker_action == Action::FW)
                    diagnostics.blocker_before_fw += 1;
                else if (blocker_action == Action::W)
                    diagnostics.blocker_before_wait += 1;
                else if (blocker_action == Action::CR ||
                         blocker_action == Action::CCR)
                    diagnostics.blocker_before_turn += 1;
                else
                    diagnostics.blocker_before_other += 1;

                const int blocker_current_h =
                    get_gp_h(trajLNS, blocker_id, target_location);
                int empty_neighbors = 0;
                int improving_empty_neighbors = 0;
                int other_improving_neighbors = 0;
                if (current_location >= 0 &&
                    current_location < static_cast<int>(trajLNS.neighbors.size()) &&
                    get_gp_h(trajLNS, blocker_id, current_location) <
                        blocker_current_h)
                {
                    diagnostics.blocker_wants_requester_cell += 1;
                }
                for (int neighbor : trajLNS.neighbors[target_location])
                {
                    if (neighbor < 0 ||
                        neighbor >= static_cast<int>(prev_decision.size()))
                    {
                        continue;
                    }
                    if (neighbor != current_location &&
                        get_gp_h(trajLNS, blocker_id, neighbor) <
                            blocker_current_h)
                    {
                        other_improving_neighbors += 1;
                    }
                    if (prev_decision[neighbor] != -1)
                        continue;
                    empty_neighbors += 1;
                    if (get_gp_h(trajLNS, blocker_id, neighbor) <
                        blocker_current_h)
                    {
                        improving_empty_neighbors += 1;
                    }
                }
                diagnostics.blocker_empty_neighbor_sum += empty_neighbors;
                diagnostics.blocker_improving_empty_neighbor_sum +=
                    improving_empty_neighbors;
                if (empty_neighbors > 0)
                    diagnostics.blocker_has_empty_neighbor += 1;
                if (improving_empty_neighbors > 0)
                    diagnostics.blocker_has_improving_empty_neighbor += 1;
                diagnostics.blocker_other_improving_neighbor_sum +=
                    other_improving_neighbors;
                if (other_improving_neighbors > 0)
                    diagnostics.blocker_has_other_improving_neighbor += 1;
            }
            if (current_location >= 0 &&
                current_location < static_cast<int>(trajLNS.neighbors.size()))
            {
                add_degree_bucket(
                    static_cast<int>(trajLNS.neighbors[current_location].size()),
                    diagnostics.current_dead_end,
                    diagnostics.current_corridor,
                    diagnostics.current_junction);
            }
            if (target_location >= 0 &&
                target_location < static_cast<int>(trajLNS.neighbors.size()))
            {
                add_degree_bucket(
                    static_cast<int>(trajLNS.neighbors[target_location].size()),
                    diagnostics.target_dead_end,
                    diagnostics.target_corridor,
                    diagnostics.target_junction);
            }
            if (current_location >= 0 &&
                target_location >= 0 &&
                current_location < static_cast<int>(trajLNS.neighbors.size()) &&
                target_location < static_cast<int>(trajLNS.neighbors.size()))
            {
                const int current_degree =
                    static_cast<int>(trajLNS.neighbors[current_location].size());
                const int target_degree =
                    static_cast<int>(trajLNS.neighbors[target_location].size());
                if (current_degree >= 3 && target_degree <= 2)
                    diagnostics.branch_entry_demoted_waits += 1;
                if (current_degree <= 2 && target_degree <= 2)
                    diagnostics.corridor_head_on_demoted_waits += 1;
            }

            const int chain_depth =
                move_check_wait_chain_depth(agent_id, actions_before_move_check);
            diagnostics.chain_depth_sum += chain_depth;
            diagnostics.chain_depth_max =
                std::max(diagnostics.chain_depth_max, chain_depth);
            if (chain_depth <= 1)
                diagnostics.chain_depth_1 += 1;
            else if (chain_depth == 2)
                diagnostics.chain_depth_2 += 1;
            else if (chain_depth == 3)
                diagnostics.chain_depth_3 += 1;
            else
                diagnostics.chain_depth_4plus += 1;
        }
    }

    static void record_default_planner_branch_entry_blocked_history(
        SharedEnvironment* env,
        const std::vector<Action>& actions_before_move_check,
        const std::vector<Action>& one_step_actions)
    {
        if ((!default_planner_branch_entry_blocked_history_enabled(env) &&
             !default_planner_branch_entry_blocked_mouth_history_enabled(env) &&
             !default_planner_branch_entry_requester_cooldown_enabled(env)) ||
            actions_before_move_check.empty())
        {
            return;
        }
        if (default_planner_branch_entry_blocked_mouth_history_enabled(env))
            ensure_default_planner_branch_entry_blocked_mouth_history(env);

        if (default_planner_branch_entry_blocked_history_enabled(env) &&
            (branch_entry_blocked_history_until().size() !=
                static_cast<std::size_t>(env->num_of_agents) ||
            branch_entry_blocked_history_location().size() !=
                static_cast<std::size_t>(env->num_of_agents) ||
            branch_entry_blocked_history_count().size() !=
                static_cast<std::size_t>(env->num_of_agents)))
        {
            reset_default_planner_branch_entry_blocked_history(env);
        }
        if (default_planner_branch_entry_requester_cooldown_enabled(env) &&
            (branch_entry_requester_cooldown_until().size() !=
                static_cast<std::size_t>(env->num_of_agents) ||
             branch_entry_requester_cooldown_location().size() !=
                static_cast<std::size_t>(env->num_of_agents)))
        {
            reset_default_planner_branch_entry_requester_cooldown(env);
        }

        const int ttl_steps = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_TTL_STEPS",
                1));
        const int requester_cooldown_ttl_steps = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_REQUESTER_COOLDOWN_TTL_STEPS",
                ttl_steps));
        const int blocked_mouth_ttl_steps = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_TTL_STEPS",
                ttl_steps));
        const int blocked_mouth_max_depth = std::max(
            1,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_MOUTH_HISTORY_MAX_DEPTH",
                16));
        const int min_chain_depth = std::max(
            0,
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_MIN_CHAIN_DEPTH",
                0));
        const int max_chain_depth = env_int_or_default(
            "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_MAX_CHAIN_DEPTH",
            -1);
        const bool require_blocker_turn =
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_BLOCKER_TURN",
                1) > 0;
        const bool require_no_headon =
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_NO_HEADON",
                1) > 0;
        const bool require_blocker_exit =
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_BLOCKER_EXIT",
                1) > 0;
        const bool require_requester_improves =
            env_int_or_default(
                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_REQUIRE_REQUESTER_IMPROVES",
                0) > 0;

        for (int requester_id = 0;
             requester_id < static_cast<int>(one_step_actions.size()) &&
             requester_id < static_cast<int>(actions_before_move_check.size()) &&
             requester_id < static_cast<int>(prev_states.size()) &&
             requester_id < static_cast<int>(decided.size());
             ++requester_id)
        {
            if (actions_before_move_check[requester_id] != Action::FW ||
                one_step_actions[requester_id] != Action::W)
            {
                continue;
            }

            const int requester_location =
                prev_states[requester_id].location;
            const int blocked_location = decided[requester_id].loc;
            if (requester_location < 0 ||
                blocked_location < 0 ||
                requester_location >= static_cast<int>(trajLNS.neighbors.size()) ||
                blocked_location >= static_cast<int>(trajLNS.neighbors.size()) ||
                blocked_location >= static_cast<int>(prev_decision.size()) ||
                trajLNS.neighbors[requester_location].size() < 3 ||
                trajLNS.neighbors[blocked_location].size() > 2)
            {
                continue;
            }

            const int chain_depth =
                move_check_wait_chain_depth(
                    requester_id,
                    actions_before_move_check);
            if (chain_depth < min_chain_depth ||
                (max_chain_depth >= 0 && chain_depth > max_chain_depth))
            {
                continue;
            }

            if (require_requester_improves &&
                get_gp_h(trajLNS, requester_id, blocked_location) >=
                    get_gp_h(trajLNS, requester_id, requester_location))
            {
                continue;
            }

            const int blocker_id = prev_decision[blocked_location];
            if (blocker_id < 0 ||
                blocker_id >= static_cast<int>(actions_before_move_check.size()) ||
                blocker_id >= static_cast<int>(branch_entry_blocked_history_until().size()) ||
                blocker_id >= static_cast<int>(trajLNS.tasks.size()) ||
                blocker_id == requester_id)
            {
                continue;
            }

            if (require_blocker_turn &&
                actions_before_move_check[blocker_id] != Action::CR &&
                actions_before_move_check[blocker_id] != Action::CCR)
            {
                continue;
            }

            if (require_no_headon &&
                default_planner_blocker_wants_requester_cell(
                    blocker_id,
                    blocked_location,
                    requester_location))
            {
                continue;
            }

            if (require_blocker_exit &&
                !default_planner_agent_has_guide_improving_exit(
                    blocker_id,
                    blocked_location,
                    requester_location))
            {
                continue;
            }

            if (default_planner_branch_entry_blocked_history_enabled(env))
            {
                branch_entry_blocked_history_until()[blocker_id] =
                    env->curr_timestep + ttl_steps;
                branch_entry_blocked_history_location()[blocker_id] =
                    blocked_location;
                branch_entry_blocked_history_count()[blocker_id] =
                    std::min(
                        branch_entry_blocked_history_count()[blocker_id] + 1,
                        std::max(
                            1,
                            env_int_or_default(
                                "LORR_MAZE_A_DEFAULT_PLANNER_BRANCH_ENTRY_BLOCKED_HISTORY_MAX_COUNT",
                                1)));
            }
            if (default_planner_branch_entry_requester_cooldown_enabled(env))
            {
                branch_entry_requester_cooldown_until()[requester_id] =
                    env->curr_timestep + requester_cooldown_ttl_steps;
                branch_entry_requester_cooldown_location()[requester_id] =
                    requester_location;
            }
            if (default_planner_branch_entry_blocked_mouth_history_enabled(env))
            {
                const int mouth =
                    default_planner_branch_mouth_location(
                        blocked_location,
                        blocked_mouth_max_depth);
                if (mouth >= 0 &&
                    mouth < static_cast<int>(branch_entry_blocked_mouth_until().size()))
                {
                    branch_entry_blocked_mouth_until()[mouth] =
                        std::max(
                            branch_entry_blocked_mouth_until()[mouth],
                            env->curr_timestep + blocked_mouth_ttl_steps);
                }
            }
        }
    }

    static State rollout_next_state(const State& state, Action action, const SharedEnvironment* env)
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
        {
            return next;
        }

        int delta = 0;
        if (state.orientation == 0) delta = 1;
        if (state.orientation == 1) delta = env->cols;
        if (state.orientation == 2) delta = -1;
        if (state.orientation == 3) delta = -env->cols;

        int next_loc = state.location + delta;
        if (next_loc >= 0 && next_loc < env->map.size() && validateMove(state.location, next_loc, env))
        {
            next.location = next_loc;
        }
        return next;
    }

    struct IronFinalLegStablePriorityMemory
    {
        int task_id = -1;
        int target_location = -1;
        int desired_orientation = -1;
        int last_seen_key = -1;
        int last_bonus_key = -1;
        int stable_ticks = 0;
    };

    static std::unordered_map<const SharedEnvironment*,
                              std::vector<IronFinalLegStablePriorityMemory>>&
    iron_final_leg_stable_priority_memory()
    {
        static std::unordered_map<
            const SharedEnvironment*,
            std::vector<IronFinalLegStablePriorityMemory>> memory;
        return memory;
    }

    static int default_planner_observed_timestep(const SharedEnvironment* env)
    {
        if (env == nullptr)
            return 0;
        return env->system_timestep > 0 ? env->system_timestep : env->curr_timestep;
    }

    static int default_planner_stability_key(const SharedEnvironment* env)
    {
        if (env == nullptr)
            return 0;
        return env->planner_cycle > 0
            ? env->planner_cycle
            : default_planner_observed_timestep(env);
    }

    static bool default_planner_iron_final_leg_stable_priority_enabled(
        const SharedEnvironment* env)
    {
        return default_planner_iron_scope(env) &&
               env_int_or_default(
                   "LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_ENABLE",
                   0) > 0;
    }

    static int default_planner_iron_final_leg_stable_priority_desired_orientation(
        const SharedEnvironment* env,
        const State& state,
        int target_location)
    {
        if (env == nullptr ||
            state.location < 0 ||
            target_location < 0 ||
            state.location >= static_cast<int>(env->map.size()) ||
            target_location >= static_cast<int>(env->map.size()))
        {
            return -1;
        }

        const int current_row = state.location / env->cols;
        const int current_col = state.location % env->cols;
        const int target_row = target_location / env->cols;
        const int target_col = target_location % env->cols;
        const int current_distance =
            std::abs(current_row - target_row) +
            std::abs(current_col - target_col);
        int best_orientation = -1;
        int best_distance = current_distance;
        const int deltas[4] = {1, env->cols, -1, -env->cols};
        for (int orientation = 0; orientation < 4; ++orientation)
        {
            const int next_location = state.location + deltas[orientation];
            if (next_location < 0 ||
                next_location >= static_cast<int>(env->map.size()) ||
                !validateMove(state.location, next_location, env))
            {
                continue;
            }
            const int next_row = next_location / env->cols;
            const int next_col = next_location % env->cols;
            const int distance =
                std::abs(next_row - target_row) +
                std::abs(next_col - target_col);
            if (distance < best_distance ||
                (distance == best_distance &&
                 orientation == state.orientation &&
                 best_orientation != state.orientation))
            {
                best_distance = distance;
                best_orientation = orientation;
            }
        }
        return best_orientation;
    }

    static void apply_default_planner_iron_final_leg_stable_priority(
        SharedEnvironment* env,
        std::vector<double>& local_priority)
    {
        if (!default_planner_iron_final_leg_stable_priority_enabled(env) ||
            env == nullptr ||
            env->num_of_agents <= 0 ||
            local_priority.size() < static_cast<std::size_t>(env->num_of_agents))
        {
            return;
        }

        const int timestep = default_planner_observed_timestep(env);
        const int start_timestep = std::max(
            0,
            env_int_or_default(
                "LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_START_TIMESTEP",
                500));
        if (timestep < start_timestep)
            return;

        const int min_distance = std::max(
            0,
            env_int_or_default(
                "LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_MIN_DISTANCE",
                64));
        const int min_stable_ticks = std::max(
            0,
            env_int_or_default(
                "LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_MIN_STABLE_TICKS",
                2));
        const int max_agents = std::max(
            0,
            env_int_or_default(
                "LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_MAX_AGENTS",
                256));
        const int bonus = env_int_or_default(
            "LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_BONUS",
            5);
        if (max_agents <= 0 || bonus == 0)
            return;

        auto& memory = iron_final_leg_stable_priority_memory()[env];
        if (memory.size() < static_cast<std::size_t>(env->num_of_agents))
            memory.resize(env->num_of_agents);

        const int stability_key = default_planner_stability_key(env);
        int candidates = 0;
        int stable_candidates = 0;
        int applied = 0;
        int no_orientation = 0;
        for (int agent_id = 0;
             agent_id < env->num_of_agents && applied < max_agents;
             ++agent_id)
        {
            if (agent_id >= static_cast<int>(env->start_states.size()) ||
                agent_id >= static_cast<int>(env->curr_task_schedule.size()))
            {
                continue;
            }

            IronFinalLegStablePriorityMemory& slot = memory[agent_id];
            const int task_id = env->curr_task_schedule[agent_id];
            const auto task_it = env->task_pool.find(task_id);
            if (task_id < 0 || task_it == env->task_pool.end())
            {
                slot = IronFinalLegStablePriorityMemory{};
                continue;
            }
            const Task& task = task_it->second;
            const bool final_leg =
                task.idx_next_loc > 0 &&
                task.idx_next_loc < static_cast<int>(task.locations.size()) &&
                task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
            if (!final_leg)
            {
                slot = IronFinalLegStablePriorityMemory{};
                continue;
            }

            const State& state = env->start_states[agent_id];
            const int target_location = task.locations[task.idx_next_loc];
            const int current_row = state.location / env->cols;
            const int current_col = state.location % env->cols;
            const int target_row = target_location / env->cols;
            const int target_col = target_location % env->cols;
            const int distance =
                std::abs(current_row - target_row) +
                std::abs(current_col - target_col);
            if (distance < min_distance)
            {
                slot = IronFinalLegStablePriorityMemory{};
                continue;
            }

            const int desired_orientation =
                default_planner_iron_final_leg_stable_priority_desired_orientation(
                    env,
                    state,
                    target_location);
            if (desired_orientation < 0)
            {
                slot = IronFinalLegStablePriorityMemory{};
                no_orientation += 1;
                continue;
            }

            candidates += 1;
            if (slot.task_id == task_id &&
                slot.target_location == target_location &&
                slot.desired_orientation == desired_orientation)
            {
                if (slot.last_seen_key != stability_key)
                    slot.stable_ticks += 1;
            }
            else
            {
                slot.task_id = task_id;
                slot.target_location = target_location;
                slot.desired_orientation = desired_orientation;
                slot.stable_ticks = 0;
            }
            slot.last_seen_key = stability_key;

            if (slot.stable_ticks < min_stable_ticks)
                continue;

            stable_candidates += 1;
            if (slot.last_bonus_key == stability_key)
                continue;
            local_priority[agent_id] += static_cast<double>(bonus);
            slot.last_bonus_key = stability_key;
            applied += 1;
        }

        if (env_int_or_default(
                "LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_STDOUT",
                0) > 0 &&
            (timestep % std::max(
                 1,
                 env_int_or_default(
                     "LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY_INTERVAL",
                     100))) == 0)
        {
            std::cout << "[LORR_IRON_DEFAULT_PLANNER_FINAL_LEG_STABLE_PRIORITY]"
                      << " timestep=" << timestep
                      << " stability_key=" << stability_key
                      << " candidates=" << candidates
                      << " stable_candidates=" << stable_candidates
                      << " no_orientation=" << no_orientation
                      << " applied=" << applied
                      << " bonus=" << bonus
                      << std::endl;
        }
    }

    static void initialize_dummy_goals_if_needed(SharedEnvironment* env)
    {
        if (env->curr_timestep != 0)
            return;
        dummy_goals.resize(env->num_of_agents);
        for(int i=0; i<env->num_of_agents; i++)
        {
            dummy_goals.at(i) = env->start_states.at(i).location;
        }
    }

    static void hydrate_start_states_if_needed(SharedEnvironment* env)
    {
        if (env->start_states.size() == static_cast<size_t>(env->num_of_agents))
            return;
        if (env->curr_states.size() != static_cast<size_t>(env->num_of_agents))
            return;
        env->start_states = env->curr_states;
    }

    static void setup_multistep_episode_state(SharedEnvironment* env, TimePoint flow_end_time,
                                              std::vector<double>& local_priority)
    {
        prev_decision.clear();
        prev_decision.resize(env->map.size(), -1);
        for(int i=0; i<env->num_of_agents; i++)
        {
            // initialise heuristic tables for goals
            if (std::chrono::steady_clock::now() < flow_end_time){
                for (int j = 0; j < env->goal_locations[i].size(); j++)
                {
                    int goal_loc = env->goal_locations[i][j].first;
                    if (trajLNS.heuristics.find(goal_loc) == trajLNS.heuristics.end() ||
                        trajLNS.heuristics[goal_loc].empty()){
                        init_heuristic(trajLNS.heuristics[goal_loc], env, goal_loc);
                    }
                }
            }

            // set goals/tasks
            if (env->goal_locations[i].empty()){
                trajLNS.tasks[i] = dummy_goals.at(i);
                local_priority[i] = p_copy[i];
            }
            else{
                trajLNS.tasks[i] = env->goal_locations[i].front().first;
            }

            // detect guide-path mismatch (goal changed or no guide path)
            require_guide_path[i] = false;
            if (trajLNS.trajs[i].empty() || trajLNS.trajs[i].back() != trajLNS.tasks[i])
                require_guide_path[i] = true;

            // update per-agent transient planning state
            assert(env->start_states[i].location >=0);
            prev_states[i] = env->start_states[i];
            next_states[i] = State();
            prev_decision[env->start_states[i].location] = i;
            if (decided[i].loc == -1){
                decided[i].loc = env->start_states[i].location;
                assert(decided[i].state == DONE::DONE);
            }
            if (prev_states[i].location == decided[i].loc){
                decided[i].state = DONE::DONE;
            }
            if (decided[i].state == DONE::NOT_DONE){
                decision.at(decided[i].loc) = i;
                next_states[i] = State(decided[i].loc,-1,-1);
            }

            // cross-episode priority update
            if(require_guide_path[i])
                local_priority[i] = p_copy[i];
            else if (!env->goal_locations[i].empty())
                local_priority[i] = local_priority[i]+1;

            if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1){
                local_priority[i] = local_priority[i] + 10;
            }
            if (!env->goal_locations[i].empty()){
                local_priority[i] = local_priority[i] +
                    default_planner_topology_priority_bonus(env, env->start_states[i].location) +
                    default_planner_blocked_corridor_priority_bonus(env, i, env->start_states[i].location) +
                    default_planner_branch_exit_priority_bonus(env, i, env->start_states[i].location) +
                    default_planner_branch_entry_blocker_priority_bonus(env, i, env->start_states[i].location) +
                    default_planner_branch_entry_blocked_history_priority_bonus(env, i, env->start_states[i].location) -
                    default_planner_branch_entry_requester_cooldown_penalty(env, i, env->start_states[i].location);
            }
        }
        apply_default_planner_iron_final_leg_stable_priority(env, local_priority);
    }

    static void update_guide_paths_once_for_multistep(SharedEnvironment* env, TimePoint flow_end_time)
    {
        // one-time guide-path update for goal-changed agents
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (std::chrono::steady_clock::now() > flow_end_time)
                break;
            if (require_guide_path[i]){
                std::vector<int> old_traj = trajLNS.trajs[i];
                if (!trajLNS.trajs[i].empty())
                    remove_traj(trajLNS, i);
                if (!update_traj(trajLNS, i, &flow_end_time)){
                    trajLNS.trajs[i] = old_traj;
                    if (!old_traj.empty()){
                        add_traj(trajLNS, i);
                    }
                    break;
                }
            }
        }

        // one-time FW optimization in the flow allocation phase
        std::unordered_set<int> updated;
        frank_wolfe(trajLNS, updated, flow_end_time);
    }

    static void refresh_multistep_step_state(SharedEnvironment* env, std::vector<double>& local_priority)
    {
        prev_decision.clear();
        prev_decision.resize(env->map.size(), -1);
        for(int i=0; i<env->num_of_agents; i++)
        {
            if (env->goal_locations[i].empty()){
                trajLNS.tasks[i] = dummy_goals.at(i);
                local_priority[i] = p_copy[i];
            }
            else{
                trajLNS.tasks[i] = env->goal_locations[i].front().first;
                local_priority[i] = local_priority[i] + 1;
            }

            assert(env->start_states[i].location >=0);
            prev_states[i] = env->start_states[i];
            next_states[i] = State();
            prev_decision[env->start_states[i].location] = i;

            if (prev_states[i].location == decided[i].loc){
                decided[i].state = DONE::DONE;
            }
            if (decided[i].state == DONE::NOT_DONE){
                decision.at(decided[i].loc) = i;
                next_states[i] = State(decided[i].loc,-1,-1);
            }

            if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1){
                local_priority[i] = local_priority[i] + 10;
            }
            if (!env->goal_locations[i].empty()){
                local_priority[i] = local_priority[i] +
                    default_planner_topology_priority_bonus(env, env->start_states[i].location) +
                    default_planner_blocked_corridor_priority_bonus(env, i, env->start_states[i].location) +
                    default_planner_branch_exit_priority_bonus(env, i, env->start_states[i].location) +
                    default_planner_branch_entry_blocker_priority_bonus(env, i, env->start_states[i].location) +
                    default_planner_branch_entry_blocked_history_priority_bonus(env, i, env->start_states[i].location) -
                    default_planner_branch_entry_requester_cooldown_penalty(env, i, env->start_states[i].location);
            }
        }
        apply_default_planner_iron_final_leg_stable_priority(env, local_priority);
    }

    static void run_multistep_pibt_once(SharedEnvironment* env, std::vector<double>& local_priority,
                                        std::vector<Action>& one_step_actions)
    {
        const auto start_time = std::chrono::steady_clock::now();
        std::sort(ids.begin(), ids.end(), [&](int a, int b) {
                return local_priority.at(a) > local_priority.at(b);
            }
        );
        //clear reset occupied
        std::fill(occupied.begin(), occupied.end(), false);

        for (int i : ids){
            if (decided[i].state == DONE::NOT_DONE){
                continue;
            }
            if (next_states[i].location==-1){
                assert(prev_states[i].location >=0 && prev_states[i].location < env->map.size());
                causalPIBT(i,-1,prev_states,next_states,
                    prev_decision,decision,
                    occupied, trajLNS);
            }
        }

        one_step_actions.resize(env->num_of_agents);
        for (int id : ids){
            if (next_states.at(id).location!= -1)
                decision.at(next_states.at(id).location) = -1;
            if (next_states.at(id).location >=0){
                decided.at(id) = DCR({next_states.at(id).location,DONE::NOT_DONE});
            }
            one_step_actions.at(id) = getAction(prev_states.at(id),decided.at(id).loc, env);
            if (default_planner_replan_after_turn_enabled(env) &&
                (one_step_actions.at(id) == Action::CR ||
                 one_step_actions.at(id) == Action::CCR))
            {
                decided.at(id) = DCR({prev_states.at(id).location, DONE::DONE});
            }
            checked.at(id) = false;
        }

        const bool move_check_wait_diagnostics_enabled =
            default_planner_move_check_wait_diagnostics_enabled(env);
        const bool sync_move_check_waits_enabled =
            default_planner_sync_move_check_waits_enabled(env);
        const bool blocker_turn_release_enabled =
            default_planner_blocker_turn_release_enabled(env);
        const bool blocker_turn_pair_release_enabled =
            default_planner_blocker_turn_pair_release_enabled(env);
        const bool blocker_turn_reservation_enabled =
            default_planner_blocker_turn_reservation_enabled(env);
        const bool branch_entry_blocked_history_enabled =
            default_planner_branch_entry_blocked_history_enabled(env);
        const bool branch_entry_requester_cooldown_enabled =
            default_planner_branch_entry_requester_cooldown_enabled(env);
        const bool branch_entry_blocked_mouth_history_enabled =
            default_planner_branch_entry_blocked_mouth_history_enabled(env);
        const std::vector<Action> actions_before_move_check =
            (move_check_wait_diagnostics_enabled ||
             sync_move_check_waits_enabled ||
             blocker_turn_release_enabled ||
             blocker_turn_pair_release_enabled ||
             blocker_turn_reservation_enabled ||
             branch_entry_blocked_history_enabled ||
             branch_entry_requester_cooldown_enabled ||
             branch_entry_blocked_mouth_history_enabled)
                ? one_step_actions
                : std::vector<Action>{};
        for (int id=0;id < env->num_of_agents ; id++){
            if (!checked.at(id) && one_step_actions.at(id) == Action::FW){
                moveCheck(id,checked,decided,one_step_actions,prev_decision);
            }
        }
        if (move_check_wait_diagnostics_enabled)
            record_default_planner_move_check_wait_diagnostics(
                env,
                actions_before_move_check,
                one_step_actions);
        record_default_planner_branch_entry_blocked_history(
            env,
            actions_before_move_check,
            one_step_actions);
        apply_default_planner_blocker_turn_release(
            env,
            actions_before_move_check,
            one_step_actions);
        apply_default_planner_blocker_turn_pair_release(
            env,
            actions_before_move_check,
            one_step_actions);
        apply_default_planner_blocker_turn_reservation(
            env,
            actions_before_move_check,
            one_step_actions);
        apply_default_planner_branch_entry_wait_pacing(env, one_step_actions);
        sync_default_planner_move_check_waits(
            env,
            actions_before_move_check,
            one_step_actions);

        prev_states = next_states;

        const auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time).count();
    }

    static void append_actions_and_rollout_states(SharedEnvironment* env,
                                                   std::vector<std::vector<Action>> & actions,
                                                   const std::vector<Action>& one_step_actions)
    {
        for (int aid = 0; aid < env->num_of_agents; aid++){
            actions[aid].push_back(one_step_actions[aid]);
        }

        std::vector<State> rolled_states(env->num_of_agents);
        for (int aid = 0; aid < env->num_of_agents; aid++){
            rolled_states[aid] = rollout_next_state(env->start_states[aid], one_step_actions[aid], env);
        }
        env->start_states = rolled_states;
        env->curr_timestep += 1;
    }

    /**
     * @brief Default planner initialization
     * 
     * @param preprocess_time_limit time limit for preprocessing in milliseconds
     * @param env shared environment object
     * 
     * The initialization function initializes the default planner data structures and heuristics tables.
     */
    void initialize(int preprocess_time_limit, SharedEnvironment* env){
            //initialise all required data structures
            assert(env->num_of_agents != 0);
            p.resize(env->num_of_agents);
            decision.resize(env->map.size(), -1);
            prev_states.resize(env->num_of_agents);
            next_states.resize(env->num_of_agents);
            decided.resize(env->num_of_agents,DCR({-1,DONE::DONE}));
            occupied.resize(env->map.size(),false);
            checked.resize(env->num_of_agents,false);
            ids.resize(env->num_of_agents);
            require_guide_path.resize(env->num_of_agents,false);
            for (int i = 0; i < ids.size();i++){
                ids[i] = i;
            }

            // initialise the heuristics tables containers
            init_heuristics(env);
            mt1.seed(0);
            srand(0);

            new (&trajLNS) TrajLNS(env, global_heuristictable, global_neighbors);
            trajLNS.init_mem();

            //assign intial priority to each agent
            std::shuffle(ids.begin(), ids.end(), mt1);
            for (int i = 0; i < ids.size();i++){
                p[ids[i]] = ((double)(ids.size() - i))/((double)(ids.size()+1));
            }
            p_copy = p;
            return;
    };

    /**
     * @brief Default planner plan function
     * 
     * @param time_limit time limit for planning in milliseconds
     * @param actions vector of actions to be populated by the planner
     * @param env shared environment object
     * @param num_steps number of steps to plan
     * 
     * The plan function is the main function of the default planner. 
     * It computes the actions for the agents based on the current state of the environment.
     * The function first checks assignments/goal location changes and perform the necessary updates.
     * It then computes and optimises traffic flow optimised guide paths for the agents.
     * Finally, it computes the actions for the agents using PIBT that follows the guide path heuristics and returns the actions.
     * Note that the default planner ignores the turning action costs, and post-processes turning actions as additional delays on top of original plan.
     */
    void plan(int time_limit, std::vector<std::vector<Action>> & actions,
                         SharedEnvironment* env, int num_steps){
        actions.clear();
        //cout<<"num of steps to plan "<<num_steps<<endl;
        if (env == nullptr || env->num_of_agents <= 0){
            return;
        }

        num_steps = default_planner_effective_num_steps(env, num_steps);

        actions.resize(env->num_of_agents);
        if (num_steps <= 0){
            return;
        }
        hydrate_start_states_if_needed(env);
        if (env->start_states.size() != static_cast<size_t>(env->num_of_agents)){
            return;
        }

        const auto episode_start = std::chrono::steady_clock::now();
        const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));
        int pibt_time = PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents/100;
        if (pibt_time <= 0){
            pibt_time = 1;
        }
        const int flow_budget_ms = std::max(0, time_limit - std::max(MIN_PIBT_TIME, pibt_time * num_steps) - TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
        TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);

        std::vector<double> local_priority = p;

        const std::vector<State> original_states = env->start_states;
        const int original_timestep = env->curr_timestep;
        const std::vector<DCR> original_decided = decided;

        // Fresh execution tracking for each multi-step planning episode:
        // no ongoing orientation-compensation actions are carried across episodes.
        decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));
        if (default_planner_move_check_wait_diagnostics_enabled(env))
            pending_move_check_wait_targets().clear();
        if (default_planner_branch_entry_blocked_history_enabled(env))
            reset_default_planner_branch_entry_blocked_history(env);
        if (default_planner_branch_entry_requester_cooldown_enabled(env))
            reset_default_planner_branch_entry_requester_cooldown(env);

        // --- One-time setup for this planning episode ---
        initialize_dummy_goals_if_needed(env);
        setup_multistep_episode_state(env, flow_end_time, local_priority);
        update_guide_paths_once_for_multistep(env, flow_end_time);

        const auto after_setup = std::chrono::steady_clock::now();
        const auto setup_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(after_setup - episode_start).count();
        // commit only cross-episode priority update (internal rollout keeps using local_priority only)
        p = local_priority;

        for (int step = 0; step < num_steps; step++){
            if (std::chrono::steady_clock::now() >= episode_deadline){
                break;
            }
            std::vector<Action> one_step_actions;
            // After step 0, only run PIBT + rollout (no guide path recompute and no FW)
            if (step > 0){
                refresh_multistep_step_state(env, local_priority);
            }
            run_multistep_pibt_once(env, local_priority, one_step_actions);
            append_actions_and_rollout_states(env, actions, one_step_actions);
        }

        // restore env state after internal rollout simulation
        env->start_states = original_states;
        env->curr_timestep = original_timestep;
        decided = original_decided;
    }
}
