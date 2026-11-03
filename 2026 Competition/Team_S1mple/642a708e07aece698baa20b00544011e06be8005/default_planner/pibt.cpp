


#include "pibt.h"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>





namespace DefaultPlanner{

int get_gp_h(TrajLNS& lns, int ai, int target);

namespace {

std::string pibt_lowercase_copy(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

int pibt_env_int_or_default(const char* name, int default_value)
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

bool pibt_maze_a_scope(const SharedEnvironment* env)
{
    if (env == nullptr)
        return false;

    const char* forced_instance = std::getenv("LORR_COMBINED_OFFICIAL_INSTANCE");
    if (forced_instance != nullptr)
    {
        const std::string forced = pibt_lowercase_copy(forced_instance);
        return forced == "maze-a" || forced == "maze_a";
    }

    const std::string map_name = pibt_lowercase_copy(env->map_name);
    return map_name.find("maze") != std::string::npos &&
           env->num_of_agents > 0 &&
           env->num_of_agents <= 80;
}

int pibt_current_timestep(const TrajLNS& lns)
{
    if (lns.env == nullptr)
        return 0;
    return lns.env->system_timestep > 0
        ? lns.env->system_timestep
        : lns.env->curr_timestep;
}

bool pibt_timestep_window_enabled(
    const char* start_key,
    const char* end_key,
    const TrajLNS& lns)
{
    const int start_timestep = pibt_env_int_or_default(start_key, 0);
    const int end_timestep = pibt_env_int_or_default(end_key, 0);
    const int timestep = pibt_current_timestep(lns);
    return timestep >= start_timestep &&
           (end_timestep <= 0 || timestep < end_timestep);
}

struct MazePibtBlockerDiagnostics
{
    int timestep = -1;
    std::int64_t calls = 0;
    std::int64_t inherited_calls = 0;
    std::int64_t inherited_corridor_calls = 0;
    std::int64_t inherited_corridor_empty_candidate_sum = 0;
    std::int64_t inherited_corridor_no_empty_candidate = 0;
    std::int64_t inherited_corridor_forward_candidate_sum = 0;
    std::int64_t inherited_corridor_side_candidate_sum = 0;
    std::int64_t inherited_corridor_best_regret_sum = 0;
    std::int64_t strict_requester_calls = 0;
    std::int64_t strict_requester_empty_candidate_sum = 0;
    std::int64_t strict_requester_no_empty_candidate = 0;
    std::int64_t strict_requester_forward_candidate_sum = 0;
    std::int64_t strict_requester_side_candidate_sum = 0;
    std::int64_t strict_requester_chain_failure = 0;
    std::int64_t strict_requester_false_returns = 0;
    std::int64_t best_regret_sum = 0;
    int best_regret_min = std::numeric_limits<int>::max();
    int best_regret_max = std::numeric_limits<int>::min();
    int max_recursion_depth = 0;
};

MazePibtBlockerDiagnostics& maze_pibt_blocker_diagnostics()
{
    static MazePibtBlockerDiagnostics diagnostics;
    return diagnostics;
}

thread_local int maze_pibt_recursion_depth = 0;

class MazePibtRecursionScope
{
public:
    MazePibtRecursionScope() { maze_pibt_recursion_depth += 1; }
    ~MazePibtRecursionScope() { maze_pibt_recursion_depth -= 1; }
};

bool pibt_blocker_diagnostics_enabled(const TrajLNS& lns)
{
    return pibt_maze_a_scope(lns.env) &&
           pibt_env_int_or_default(
               "LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_ENABLE", 0) > 0 &&
           pibt_timestep_window_enabled(
               "LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_START_TIMESTEP",
               "LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_END_TIMESTEP",
               lns);
}

void pibt_flush_blocker_diagnostics_if_needed(const TrajLNS& lns)
{
    MazePibtBlockerDiagnostics& diagnostics =
        maze_pibt_blocker_diagnostics();
    const int timestep = pibt_current_timestep(lns);
    if (diagnostics.timestep == timestep)
        return;

    const int interval = std::max(
        1,
        pibt_env_int_or_default(
            "LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS_INTERVAL", 100));
    if (diagnostics.timestep >= 0 &&
        diagnostics.timestep % interval == 0 &&
        diagnostics.calls > 0)
    {
        const double empty_mean =
            diagnostics.strict_requester_calls == 0
                ? 0.0
                : static_cast<double>(
                      diagnostics.strict_requester_empty_candidate_sum) /
                      static_cast<double>(diagnostics.strict_requester_calls);
        const double forward_mean =
            diagnostics.strict_requester_calls == 0
                ? 0.0
                : static_cast<double>(
                      diagnostics.strict_requester_forward_candidate_sum) /
                      static_cast<double>(diagnostics.strict_requester_calls);
        const double side_mean =
            diagnostics.strict_requester_calls == 0
                ? 0.0
                : static_cast<double>(
                      diagnostics.strict_requester_side_candidate_sum) /
                      static_cast<double>(diagnostics.strict_requester_calls);
        const int best_regret_min =
            diagnostics.best_regret_min == std::numeric_limits<int>::max()
                ? 0
                : diagnostics.best_regret_min;
        const int best_regret_max =
            diagnostics.best_regret_max == std::numeric_limits<int>::min()
                ? 0
                : diagnostics.best_regret_max;
        std::cout << "[LORR_MAZE_A_PIBT_BLOCKER_DIAGNOSTICS]"
                  << " timestep=" << diagnostics.timestep
                  << " calls=" << diagnostics.calls
                  << " inherited_calls=" << diagnostics.inherited_calls
                  << " inherited_corridor_calls="
                  << diagnostics.inherited_corridor_calls
                  << " inherited_corridor_empty_mean="
                  << (diagnostics.inherited_corridor_calls == 0
                          ? 0.0
                          : static_cast<double>(
                                diagnostics
                                    .inherited_corridor_empty_candidate_sum) /
                                static_cast<double>(
                                    diagnostics.inherited_corridor_calls))
                  << " inherited_corridor_no_empty="
                  << diagnostics.inherited_corridor_no_empty_candidate
                  << " inherited_corridor_forward_mean="
                  << (diagnostics.inherited_corridor_calls == 0
                          ? 0.0
                          : static_cast<double>(
                                diagnostics
                                    .inherited_corridor_forward_candidate_sum) /
                                static_cast<double>(
                                    diagnostics.inherited_corridor_calls))
                  << " inherited_corridor_side_mean="
                  << (diagnostics.inherited_corridor_calls == 0
                          ? 0.0
                          : static_cast<double>(
                                diagnostics
                                    .inherited_corridor_side_candidate_sum) /
                                static_cast<double>(
                                    diagnostics.inherited_corridor_calls))
                  << " inherited_corridor_best_regret_sum="
                  << diagnostics.inherited_corridor_best_regret_sum
                  << " strict_requester_calls="
                  << diagnostics.strict_requester_calls
                  << " empty_mean=" << empty_mean
                  << " no_empty="
                  << diagnostics.strict_requester_no_empty_candidate
                  << " forward_candidate_mean=" << forward_mean
                  << " side_candidate_mean=" << side_mean
                  << " chain_failures="
                  << diagnostics.strict_requester_chain_failure
                  << " false_returns="
                  << diagnostics.strict_requester_false_returns
                  << " best_regret_min=" << best_regret_min
                  << " best_regret_max=" << best_regret_max
                  << " best_regret_sum=" << diagnostics.best_regret_sum
                  << " max_recursion_depth="
                  << diagnostics.max_recursion_depth
                  << std::endl;
    }

    diagnostics = MazePibtBlockerDiagnostics();
    diagnostics.timestep = timestep;
}

void pibt_record_inherited_corridor_diagnostics(
    const TrajLNS& lns,
    int curr_id,
    int prev_location,
    int current_heuristic,
    const std::vector<int>& prev_decision,
    const std::vector<int>& decision,
    const std::vector<bool>& occupied)
{
    if (!pibt_blocker_diagnostics_enabled(lns) ||
        curr_id < 0 ||
        prev_location < 0 ||
        prev_location >= static_cast<int>(lns.neighbors.size()) ||
        lns.neighbors[prev_location].size() > 2)
    {
        return;
    }

    pibt_flush_blocker_diagnostics_if_needed(lns);
    MazePibtBlockerDiagnostics& diagnostics =
        maze_pibt_blocker_diagnostics();
    diagnostics.inherited_corridor_calls += 1;
    diagnostics.max_recursion_depth =
        std::max(diagnostics.max_recursion_depth, maze_pibt_recursion_depth);

    int empty_candidates = 0;
    int forward_candidates = 0;
    int side_candidates = 0;
    int best_regret = std::numeric_limits<int>::max();
    for (int candidate_location : lns.neighbors[prev_location])
    {
        if (candidate_location < 0 ||
            candidate_location >= static_cast<int>(prev_decision.size()) ||
            candidate_location >= static_cast<int>(decision.size()) ||
            candidate_location >= static_cast<int>(occupied.size()))
        {
            continue;
        }

        if (prev_decision[candidate_location] != -1 ||
            decision[candidate_location] != -1 ||
            occupied[candidate_location])
        {
            continue;
        }

        empty_candidates += 1;
        const int candidate_heuristic =
            get_gp_h(const_cast<TrajLNS&>(lns), curr_id, candidate_location);
        const int regret = candidate_heuristic - current_heuristic;
        best_regret = std::min(best_regret, regret);
        if (candidate_heuristic < current_heuristic)
            forward_candidates += 1;
        else
            side_candidates += 1;
    }

    diagnostics.inherited_corridor_empty_candidate_sum += empty_candidates;
    diagnostics.inherited_corridor_forward_candidate_sum += forward_candidates;
    diagnostics.inherited_corridor_side_candidate_sum += side_candidates;
    if (empty_candidates == 0)
    {
        diagnostics.inherited_corridor_no_empty_candidate += 1;
        return;
    }
    diagnostics.inherited_corridor_best_regret_sum += best_regret;
}

void pibt_record_strict_requester_diagnostics(
    const TrajLNS& lns,
    int prev_location,
    int current_heuristic,
    const std::vector<int>& prev_decision,
    const std::vector<int>& decision,
    const std::vector<bool>& occupied)
{
    if (!pibt_blocker_diagnostics_enabled(lns) ||
        prev_location < 0 ||
        prev_location >= static_cast<int>(lns.neighbors.size()) ||
        prev_location >= static_cast<int>(prev_decision.size()) ||
        prev_decision[prev_location] < 0)
    {
        return;
    }

    pibt_flush_blocker_diagnostics_if_needed(lns);
    MazePibtBlockerDiagnostics& diagnostics =
        maze_pibt_blocker_diagnostics();
    diagnostics.strict_requester_calls += 1;
    diagnostics.max_recursion_depth =
        std::max(diagnostics.max_recursion_depth, maze_pibt_recursion_depth);

    int empty_candidates = 0;
    int forward_candidates = 0;
    int side_candidates = 0;
    int best_regret = std::numeric_limits<int>::max();
    for (int candidate_location : lns.neighbors[prev_location])
    {
        if (candidate_location < 0 ||
            candidate_location >= static_cast<int>(prev_decision.size()) ||
            candidate_location >= static_cast<int>(decision.size()) ||
            candidate_location >= static_cast<int>(occupied.size()))
        {
            continue;
        }

        if (prev_decision[candidate_location] != -1 ||
            decision[candidate_location] != -1 ||
            occupied[candidate_location])
        {
            continue;
        }

        empty_candidates += 1;
        const int candidate_heuristic =
            get_gp_h(const_cast<TrajLNS&>(lns), prev_decision[prev_location],
                     candidate_location);
        const int regret = candidate_heuristic - current_heuristic;
        best_regret = std::min(best_regret, regret);
        if (candidate_heuristic < current_heuristic)
            forward_candidates += 1;
        else
            side_candidates += 1;
    }

    diagnostics.strict_requester_empty_candidate_sum += empty_candidates;
    diagnostics.strict_requester_forward_candidate_sum += forward_candidates;
    diagnostics.strict_requester_side_candidate_sum += side_candidates;
    if (empty_candidates == 0)
    {
        diagnostics.strict_requester_no_empty_candidate += 1;
        return;
    }

    diagnostics.best_regret_min =
        std::min(diagnostics.best_regret_min, best_regret);
    diagnostics.best_regret_max =
        std::max(diagnostics.best_regret_max, best_regret);
    diagnostics.best_regret_sum += best_regret;
}

int pibt_corridor_wait_penalty(const TrajLNS& lns, int location)
{
    if (!pibt_maze_a_scope(lns.env) ||
        location < 0 ||
        location >= static_cast<int>(lns.neighbors.size()))
    {
        return 0;
    }

    const int degree = static_cast<int>(lns.neighbors[location].size());
    if (degree > 2)
        return 0;

    return pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_CORRIDOR_WAIT_PENALTY", 0);
}

bool pibt_branch_entry_has_opposing_exit_flow(
    TrajLNS& lns,
    int prev_location,
    int candidate_location,
    const std::vector<int>& prev_decision,
    const std::vector<int>& decision,
    int max_depth,
    int min_exiting_agents)
{
    if (min_exiting_agents <= 0)
        return true;

    int exiting_agents = 0;
    int previous = prev_location;
    int current = candidate_location;
    for (int depth = 0; depth < max_depth; ++depth)
    {
        if (current < 0 ||
            current >= static_cast<int>(lns.neighbors.size()) ||
            current >= static_cast<int>(prev_decision.size()) ||
            current >= static_cast<int>(decision.size()) ||
            previous < 0 ||
            previous >= static_cast<int>(lns.neighbors.size()))
        {
            break;
        }

        const int occupant = prev_decision[current];
        if (occupant >= 0 &&
            occupant < static_cast<int>(lns.tasks.size()))
        {
            const int current_h = get_gp_h(lns, occupant, current);
            const int mouthward_h = get_gp_h(lns, occupant, previous);
            if (mouthward_h < current_h ||
                (decision[previous] == occupant && decision[current] != occupant))
            {
                exiting_agents += 1;
                if (exiting_agents >= min_exiting_agents)
                    return true;
            }
        }

        if (lns.neighbors[current].size() >= 3)
            break;

        int next = -1;
        for (int neighbor : lns.neighbors[current])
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

    return false;
}

int pibt_branch_entry_pressure_penalty(
    TrajLNS& lns,
    int prev_location,
    int candidate_location,
    int current_heuristic,
    int candidate_heuristic,
    const std::vector<int>& prev_decision,
    const std::vector<int>& decision)
{
    if (!pibt_maze_a_scope(lns.env) ||
        prev_location < 0 ||
        candidate_location < 0 ||
        prev_location >= static_cast<int>(lns.neighbors.size()) ||
        candidate_location >= static_cast<int>(lns.neighbors.size()) ||
        candidate_location >= static_cast<int>(prev_decision.size()) ||
        candidate_location >= static_cast<int>(decision.size()))
    {
        return 0;
    }

    const int penalty = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_PENALTY", 0);
    if (penalty <= 0)
        return 0;

    if (!pibt_timestep_window_enabled(
            "LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_START_TIMESTEP",
            "LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_END_TIMESTEP",
            lns))
    {
        return 0;
    }

    if (lns.neighbors[prev_location].size() < 3 ||
        lns.neighbors[candidate_location].size() > 2 ||
        candidate_heuristic >= current_heuristic)
    {
        return 0;
    }

    if (pibt_env_int_or_default(
            "LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_REQUIRE_ENTRY_OCCUPIED",
            0) > 0 &&
        prev_decision[candidate_location] == -1 &&
        decision[candidate_location] == -1)
    {
        return 0;
    }

    const int max_depth = std::max(
        1,
        pibt_env_int_or_default(
            "LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MAX_DEPTH", 8));
    const int min_occupied = std::max(
        1,
        pibt_env_int_or_default(
            "LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MIN_OCCUPIED", 2));
    const int max_empty = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MAX_EMPTY", -1);
    if (pibt_env_int_or_default(
            "LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_REQUIRE_OPPOSING_EXIT",
            0) > 0)
    {
        const int min_exiting_agents = std::max(
            1,
            pibt_env_int_or_default(
                "LORR_MAZE_A_PIBT_BRANCH_ENTRY_PRESSURE_MIN_EXITING_AGENTS",
                1));
        if (!pibt_branch_entry_has_opposing_exit_flow(
                lns,
                prev_location,
                candidate_location,
                prev_decision,
                decision,
                max_depth,
                min_exiting_agents))
        {
            return 0;
        }
    }

    int occupied_in_branch = 0;
    int empty_in_branch = 0;
    int previous = prev_location;
    int current = candidate_location;
    for (int depth = 0; depth < max_depth; ++depth)
    {
        if (current < 0 ||
            current >= static_cast<int>(lns.neighbors.size()) ||
            current >= static_cast<int>(prev_decision.size()) ||
            current >= static_cast<int>(decision.size()))
        {
            break;
        }

        if (prev_decision[current] != -1 || decision[current] != -1)
        {
            occupied_in_branch += 1;
            if (occupied_in_branch >= min_occupied && max_empty < 0)
                return penalty;
        }
        else
        {
            empty_in_branch += 1;
        }

        if (lns.neighbors[current].size() >= 3)
            break;

        int next = -1;
        for (int neighbor : lns.neighbors[current])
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

    if (occupied_in_branch >= min_occupied &&
        (max_empty < 0 || empty_in_branch <= max_empty))
    {
        return penalty;
    }

    return 0;
}

int pibt_inherited_blocker_empty_yield_credit(
    const TrajLNS& lns,
    int prev_location,
    int candidate_location,
    int current_heuristic,
    int candidate_heuristic,
    int higher_id,
    const std::vector<int>& prev_decision,
    const std::vector<int>& decision,
    const std::vector<bool>& occupied)
{
    if (higher_id < 0 ||
        !pibt_maze_a_scope(lns.env) ||
        prev_location < 0 ||
        prev_location >= static_cast<int>(lns.neighbors.size()) ||
        candidate_location < 0 ||
        candidate_location >= static_cast<int>(prev_decision.size()) ||
        candidate_location >= static_cast<int>(decision.size()) ||
        candidate_location >= static_cast<int>(occupied.size()) ||
        candidate_location == prev_location)
    {
        return 0;
    }

    const int credit = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_CREDIT", 0);
    if (credit <= 0)
        return 0;

    if (!pibt_timestep_window_enabled(
            "LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_START_TIMESTEP",
            "LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_END_TIMESTEP",
            lns))
    {
        return 0;
    }

    const int max_recursion_depth = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_MAX_RECURSION_DEPTH",
        0);
    if (max_recursion_depth > 0 &&
        maze_pibt_recursion_depth > max_recursion_depth)
    {
        return 0;
    }

    const int degree = static_cast<int>(lns.neighbors[prev_location].size());
    if (degree > 2)
        return 0;

    if (prev_decision[candidate_location] != -1)
        return 0;

    if (pibt_env_int_or_default(
            "LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_REQUIRE_CURRENT_FREE",
            0) > 0 &&
        (decision[candidate_location] != -1 || occupied[candidate_location]))
    {
        return 0;
    }

    const int max_regret = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_INHERITED_BLOCKER_EMPTY_YIELD_MAX_REGRET", 1);
    if (candidate_heuristic > current_heuristic + std::max(0, max_regret))
        return 0;

    return credit;
}

int pibt_inherited_forward_empty_yield_credit(
    const TrajLNS& lns,
    int prev_location,
    int candidate_location,
    int current_heuristic,
    int candidate_heuristic,
    int higher_id,
    const std::vector<int>& prev_decision,
    const std::vector<int>& decision,
    const std::vector<bool>& occupied)
{
    if (higher_id < 0 ||
        !pibt_maze_a_scope(lns.env) ||
        prev_location < 0 ||
        prev_location >= static_cast<int>(lns.neighbors.size()) ||
        candidate_location < 0 ||
        candidate_location >= static_cast<int>(prev_decision.size()) ||
        candidate_location >= static_cast<int>(decision.size()) ||
        candidate_location >= static_cast<int>(occupied.size()) ||
        candidate_location == prev_location)
    {
        return 0;
    }

    const int credit = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_CREDIT", 0);
    if (credit <= 0)
        return 0;

    if (!pibt_timestep_window_enabled(
            "LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_START_TIMESTEP",
            "LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_END_TIMESTEP",
            lns))
    {
        return 0;
    }

    const int max_recursion_depth = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_MAX_RECURSION_DEPTH",
        0);
    if (max_recursion_depth > 0 &&
        maze_pibt_recursion_depth > max_recursion_depth)
    {
        return 0;
    }

    if (lns.neighbors[prev_location].size() > 2)
        return 0;

    if (prev_decision[candidate_location] != -1 ||
        decision[candidate_location] != -1 ||
        occupied[candidate_location])
    {
        return 0;
    }

    if (candidate_heuristic >= current_heuristic)
        return 0;

    const int require_downstream_empty_branch = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_INHERITED_FORWARD_EMPTY_YIELD_REQUIRE_DOWNSTREAM_EMPTY_BRANCH",
        0);
    if (require_downstream_empty_branch > 0)
    {
        bool has_downstream_empty_branch = false;
        for (int next_location : lns.neighbors[candidate_location])
        {
            if (next_location == prev_location ||
                next_location < 0 ||
                next_location >= static_cast<int>(prev_decision.size()) ||
                next_location >= static_cast<int>(decision.size()) ||
                next_location >= static_cast<int>(occupied.size()))
            {
                continue;
            }
            if (prev_decision[next_location] == -1 &&
                decision[next_location] == -1 &&
                !occupied[next_location])
            {
                has_downstream_empty_branch = true;
                break;
            }
        }
        if (!has_downstream_empty_branch)
            return 0;
    }

    return credit;
}

int pibt_requester_blocked_empty_yield_credit(
    const TrajLNS& lns,
    int curr_id,
    int prev_location,
    int candidate_location,
    int current_heuristic,
    int candidate_heuristic,
    int higher_id,
    bool requester_strictly_improves,
    const std::vector<int>& prev_decision,
    const std::vector<int>& decision,
    const std::vector<bool>& occupied)
{
    if (higher_id < 0 ||
        curr_id < 0 ||
        !requester_strictly_improves ||
        !pibt_maze_a_scope(lns.env) ||
        prev_location < 0 ||
        prev_location >= static_cast<int>(lns.neighbors.size()) ||
        candidate_location < 0 ||
        candidate_location >= static_cast<int>(prev_decision.size()) ||
        candidate_location >= static_cast<int>(decision.size()) ||
        candidate_location >= static_cast<int>(occupied.size()) ||
        candidate_location == prev_location)
    {
        return 0;
    }

    const int credit = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_CREDIT", 0);
    if (credit <= 0)
        return 0;

    const int start_timestep = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_START_TIMESTEP", 0);
    const int end_timestep = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_END_TIMESTEP", 0);
    const int timestep = lns.env == nullptr ? 0 : lns.env->curr_timestep;
    if (timestep < start_timestep ||
        (end_timestep > 0 && timestep >= end_timestep))
    {
        return 0;
    }

    if (prev_decision[prev_location] != curr_id)
        return 0;

    const int degree = static_cast<int>(lns.neighbors[prev_location].size());
    if (degree > 2)
        return 0;

    if (prev_decision[candidate_location] != -1 ||
        decision[candidate_location] != -1 ||
        occupied[candidate_location])
    {
        return 0;
    }

    const int max_regret = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_REQUESTER_BLOCKED_EMPTY_YIELD_MAX_REGRET", 1);
    if (candidate_heuristic > current_heuristic + std::max(0, max_regret))
        return 0;

    return credit;
}

int pibt_branch_entry_blocker_release_credit(
    TrajLNS& lns,
    int curr_id,
    int prev_location,
    int candidate_location,
    int current_heuristic,
    int candidate_heuristic,
    int higher_id,
    int requester_prev_location,
    int forward_location,
    const std::vector<int>& prev_decision,
    const std::vector<int>& decision,
    const std::vector<bool>& occupied)
{
    if (higher_id < 0 ||
        curr_id < 0 ||
        !pibt_maze_a_scope(lns.env) ||
        prev_location < 0 ||
        candidate_location < 0 ||
        requester_prev_location < 0 ||
        prev_location >= static_cast<int>(lns.neighbors.size()) ||
        candidate_location >= static_cast<int>(lns.neighbors.size()) ||
        requester_prev_location >= static_cast<int>(lns.neighbors.size()) ||
        candidate_location >= static_cast<int>(prev_decision.size()) ||
        candidate_location >= static_cast<int>(decision.size()) ||
        candidate_location >= static_cast<int>(occupied.size()) ||
        curr_id >= static_cast<int>(lns.tasks.size()) ||
        higher_id >= static_cast<int>(lns.tasks.size()) ||
        candidate_location == prev_location)
    {
        return 0;
    }

    const int credit = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_CREDIT", 0);
    if (credit <= 0)
        return 0;

    if (!pibt_timestep_window_enabled(
            "LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_START_TIMESTEP",
            "LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_END_TIMESTEP",
            lns))
    {
        return 0;
    }

    const int max_recursion_depth = pibt_env_int_or_default(
        "LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_MAX_RECURSION_DEPTH",
        0);
    if (max_recursion_depth > 0 &&
        maze_pibt_recursion_depth > max_recursion_depth)
    {
        return 0;
    }

    if (lns.neighbors[requester_prev_location].size() < 3 ||
        lns.neighbors[prev_location].size() > 2)
    {
        return 0;
    }

    const int requester_current_h =
        get_gp_h(lns, higher_id, requester_prev_location);
    const int requester_target_h = get_gp_h(lns, higher_id, prev_location);
    if (requester_target_h >= requester_current_h)
        return 0;

    const int blocker_to_requester_h =
        get_gp_h(lns, curr_id, requester_prev_location);
    if (blocker_to_requester_h < current_heuristic)
        return 0;

    if (candidate_heuristic >= current_heuristic)
        return 0;

    if (prev_decision[candidate_location] != -1 ||
        decision[candidate_location] != -1 ||
        occupied[candidate_location])
    {
        return 0;
    }

    if (pibt_env_int_or_default(
            "LORR_MAZE_A_PIBT_BRANCH_ENTRY_BLOCKER_RELEASE_REQUIRE_FORWARD_ALIGNED",
            1) > 0 &&
        candidate_location != forward_location)
    {
        return 0;
    }

    return credit;
}

}

int get_gp_h(TrajLNS& lns, int ai, int target){
    int min_heuristic;

	if (is_large_map(lns.env)){
		if (!lns.traj_dists.empty() && !lns.traj_dists[ai].empty())
		{
			min_heuristic = get_dist_2_path(lns.traj_dists[ai], lns.env, target, &(lns.neighbors));
		}
		else
		{
			min_heuristic = manhattanDistance(target,lns.tasks.at(ai),lns.env);
		}
		return min_heuristic;
	}
	else{
		if (!lns.traj_dists.empty() && !lns.traj_dists[ai].empty())
		{
			min_heuristic = get_dist_2_path(lns.traj_dists[ai], lns.env, target, &(lns.neighbors));
		}
		else if (!lns.heuristics[lns.tasks.at(ai)].empty())
		{
			min_heuristic = get_heuristic(lns.heuristics[lns.tasks.at(ai)], lns.env, target, &(lns.neighbors));
		}
		else
		{
			min_heuristic = manhattanDistance(target,lns.tasks.at(ai),lns.env);
		}
		return min_heuristic;
	}
}

bool causalPIBT(int curr_id, int higher_id,std::vector<State>& prev_states,
	  std::vector<State>& next_states,
      std::vector<int>& prev_decision, std::vector<int>& decision,
	  std::vector<bool>& occupied, TrajLNS& lns
	  ){
	MazePibtRecursionScope recursion_scope;
	if (pibt_blocker_diagnostics_enabled(lns))
	{
		pibt_flush_blocker_diagnostics_if_needed(lns);
		MazePibtBlockerDiagnostics& diagnostics =
			maze_pibt_blocker_diagnostics();
		diagnostics.calls += 1;
		if (higher_id >= 0)
			diagnostics.inherited_calls += 1;
		diagnostics.max_recursion_depth =
			std::max(diagnostics.max_recursion_depth,
				maze_pibt_recursion_depth);
	}

	// The PIBT works like a causal PIBT when using MAPF-T model. But a normal PIBT when using MAPF model.

	assert(next_states[curr_id].location == -1);
    int prev_loc = prev_states[curr_id].location;
	int prev_orientation = prev_states[curr_id].orientation;
	int next[4] = { prev_loc + 1,prev_loc + lns.env->cols, prev_loc - 1, prev_loc - lns.env->cols};
	int orien_next_v = next[prev_orientation];

	assert(prev_loc >= 0 && prev_loc < lns.env->map.size());

	int target = lns.tasks.at(curr_id);

	if (higher_id == -1){
		//fist agent in the chain, disallow cyclic movments by preventing other agents moving to first agent's previous location
		occupied[prev_loc] = true;
	}

	// for each neighbor of (prev_loc,prev_direction), and a wait copy of current location, generate a successor
	std::vector<int> neighbors;
	std::vector<PIBT_C> successors;
	getNeighborLocs(&(lns.neighbors),neighbors,prev_loc);
	const int current_heuristic = get_gp_h(lns, curr_id, prev_loc);
	bool requester_strictly_improves = false;
	int requester_prev_location = -1;
	if (higher_id >= 0 &&
		higher_id < static_cast<int>(prev_states.size()) &&
		higher_id < static_cast<int>(next_states.size()) &&
		next_states[higher_id].location == prev_loc)
	{
		requester_prev_location = prev_states[higher_id].location;
		if (requester_prev_location >= 0 &&
			requester_prev_location < static_cast<int>(lns.neighbors.size()) &&
			prev_loc >= 0 &&
			prev_loc < static_cast<int>(lns.neighbors.size()) &&
			lns.neighbors[requester_prev_location].size() <= 2 &&
			lns.neighbors[prev_loc].size() <= 2)
		{
			const int requester_current_h = get_gp_h(lns, higher_id, requester_prev_location);
			const int requester_target_h = get_gp_h(lns, higher_id, prev_loc);
			requester_strictly_improves = requester_target_h < requester_current_h;
		}
	}
	if (higher_id >= 0)
	{
		pibt_record_inherited_corridor_diagnostics(
			lns,
			curr_id,
			prev_loc,
			current_heuristic,
			prev_decision,
			decision,
			occupied);
	}
	if (requester_strictly_improves)
	{
		pibt_record_strict_requester_diagnostics(
			lns,
			prev_loc,
			current_heuristic,
			prev_decision,
			decision,
			occupied);
	}
	for (auto& neighbor: neighbors){

		assert(validateMove(prev_loc, neighbor, lns.env));

		int min_heuristic = get_gp_h(lns, curr_id, neighbor);
		min_heuristic += pibt_branch_entry_pressure_penalty(
			lns,
			prev_loc,
			neighbor,
			current_heuristic,
			min_heuristic,
			prev_decision,
			decision);
			min_heuristic -= pibt_inherited_blocker_empty_yield_credit(
				lns,
				prev_loc,
				neighbor,
				current_heuristic,
				min_heuristic,
				higher_id,
				prev_decision,
				decision,
				occupied);
		min_heuristic -= pibt_inherited_forward_empty_yield_credit(
			lns,
			prev_loc,
			neighbor,
			current_heuristic,
			min_heuristic,
			higher_id,
			prev_decision,
			decision,
			occupied);
		min_heuristic -= pibt_requester_blocked_empty_yield_credit(
			lns,
			curr_id,
			prev_loc,
			neighbor,
			current_heuristic,
			min_heuristic,
			higher_id,
			requester_strictly_improves,
			prev_decision,
			decision,
			occupied);
		min_heuristic -= pibt_branch_entry_blocker_release_credit(
			lns,
			curr_id,
			prev_loc,
			neighbor,
			current_heuristic,
			min_heuristic,
			higher_id,
			requester_prev_location,
			orien_next_v,
			prev_decision,
			decision,
			occupied);

		successors.emplace_back(neighbor,min_heuristic,-1,rand());
	}

	int wait_heuristic = current_heuristic;
	wait_heuristic += pibt_corridor_wait_penalty(lns, prev_loc);

	successors.emplace_back(prev_loc, wait_heuristic,-1,rand());


	std::sort(successors.begin(), successors.end(),
		[&](PIBT_C& a, PIBT_C& b)
		{
			int diff[4] = {1,lns.env->cols,-1,-lns.env->cols};
			if (a.heuristic == b.heuristic){
					//tie break on prefer moving forward
					if (a.location==orien_next_v && b.location!=orien_next_v)
						return true;
					if (a.location!=orien_next_v && b.location==orien_next_v)
						return false;
					// random tie break
					return a.tie_breaker < b.tie_breaker;
			}
			return a.heuristic < b.heuristic;
		});


    for (auto& next: successors){
		if(occupied[next.location] && !(higher_id == -1 && prev_loc == next.location))
			continue;
		assert(validateMove(prev_loc, next.location, lns.env));

		if (next.location == -1)
			continue;
		if (decision[next.location] != -1){
			continue;
		}
		if (higher_id != -1 && prev_decision[next.location] == higher_id){
			continue;
		}
		next_states.at(curr_id) = State(next.location, -1, -1);
		decision.at(next.location) = curr_id;

        if (prev_decision.at(next.location) != -1 &&
			next_states.at(prev_decision.at(next.location)).location == -1){
            int lower_id = prev_decision.at(next.location);
            if (!causalPIBT(lower_id,curr_id,prev_states,next_states, prev_decision,decision, occupied,lns)){
				if (requester_strictly_improves &&
					pibt_blocker_diagnostics_enabled(lns))
				{
					maze_pibt_blocker_diagnostics()
						.strict_requester_chain_failure += 1;
				}
				continue;
            }
        }

        return true;
    }

    next_states.at(curr_id) = State(prev_loc,-1 ,-1);;
    decision.at(prev_loc) = curr_id;
	if (requester_strictly_improves && pibt_blocker_diagnostics_enabled(lns))
	{
		maze_pibt_blocker_diagnostics().strict_requester_false_returns += 1;
	}
    return false;
}

Action getAction(State& prev, State& next){
	if (prev.location == next.location && prev.orientation == next.orientation){
		return Action::W;
	}
	if (prev.location != next.location && prev.orientation == next.orientation){
		return Action::FW;
	}
	if (next.orientation  == (prev.orientation+1)%4){
		return Action::CR;
	}
	if (next.orientation  == (prev.orientation+3)%4){
		return Action::CCR;
	}
	assert(false);
	return Action::W;
}

Action getAction(State& prev, int next_loc, SharedEnvironment* env){
	if (prev.location == next_loc){
		return Action::W;
	}
	int diff = next_loc -prev.location;
	int orientation;
	if (diff == 1){
		orientation = 0;
	}
	if (diff == -1){
		orientation = 2;
	}
	if (diff == env->cols){
		orientation = 1;
	}
	if (diff == -env->cols){
		orientation = 3;
	}
	if (orientation == prev.orientation){
		return Action::FW;
	}
	if (orientation  == (prev.orientation+1)%4){
		return Action::CR;
	}
	if (orientation  == (prev.orientation+3)%4){
		return Action::CCR;
	}
	if (orientation  == (prev.orientation+2)%4){
		return Action::CR;
	}
	assert(false);

}

bool moveCheck(int id, std::vector<bool>& checked,
		std::vector<DCR>& decided, std::vector<Action>& actions, std::vector<int>& prev_decision){
	if (checked.at(id) && actions.at(id) == Action::FW)
		return true;
	checked.at(id) = true;

	if (actions.at(id) != Action::FW)
		return false;

	//move forward
	int target = decided.at(id).loc;
	assert(target != -1);

	int na = prev_decision[target];
	if (na == -1)
		return true;

	if (moveCheck(na,checked,decided,actions,prev_decision))
		return true;
	actions.at(id) = Action::W;
	return false;






}

}
