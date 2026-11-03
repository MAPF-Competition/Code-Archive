#pragma once
// Hotspot Neighborhood Solver: unified B+C local solver.
// Top-K hotspot corridor neighborhoods, 6-12 agents,
// 1 action completion horizon, interval occupancy reservation.
// Objective: maximize corridor crossing throughput.

#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include <functional>
#include <cmath>
#include <iostream>
#include <chrono>

enum class NSAct { FW, CR, CCR, W };

struct NSExecState {
    int agent_id;
    int location;
    int orientation;  // 0=E, 1=S, 2=W, 3=N
    int counter;      // 0=stationary, >0=mid-action ticks done
    int goal;
};

struct NSPredicted {
    int location;
    int orientation;
};

inline NSPredicted ns_predict(const NSExecState& s, NSAct action, int cols) {
    NSPredicted r{s.location, s.orientation};
    if (action == NSAct::FW) {
        int moves[4] = {1, cols, -1, -cols};
        r.location = s.location + moves[s.orientation];
    } else if (action == NSAct::CR) {
        r.orientation = (s.orientation + 1) % 4;
    } else if (action == NSAct::CCR) {
        r.orientation = (s.orientation + 3) % 4;
    }
    return r;
}

struct NSIntervalReservation {
    std::unordered_map<int, int> cell_hold;
    std::unordered_set<int> end_cells;

    void add_fixed(int current_cell, int ticks_remaining, int end_cell) {
        if (cell_hold.count(current_cell))
            cell_hold[current_cell] = std::max(cell_hold[current_cell], ticks_remaining);
        else
            cell_hold[current_cell] = ticks_remaining;
        end_cells.insert(end_cell);
    }

    void add_flexible(int current_cell, int end_cell) {
        cell_hold[current_cell] = std::max(
            cell_hold.count(current_cell) ? cell_hold[current_cell] : 0, 10);
        end_cells.insert(end_cell);
    }

    bool conflicts(int current_cell, int end_cell) const {
        // 1. end_cell is held by mid-action agent
        if (cell_hold.count(end_cell) && cell_hold.at(end_cell) > 0) return true;
        // 2. end_cell is someone's completion cell
        if (end_cells.count(end_cell)) return true;
        // 3. moving away from cell where someone is arriving
        if (current_cell != end_cell && end_cells.count(current_cell)) return true;
        return false;
    }
};

struct NSSolverResult {
    int agents_considered = 0;
    int actions_overridden = 0;
    int crossing_progress = 0;
    int unresolved_conflicts = 0;  // agents where ALL actions conflicted
    float ms_used = 0.0f;
};

// Solve for a single hotspot corridor neighborhood.
inline NSSolverResult ns_solve(
    const std::vector<NSExecState>& agents,
    const std::vector<NSAct>& pibt_actions,
    const std::vector<double>& priorities,
    int cols,
    const std::function<bool(int)>& is_valid_cell,
    std::vector<NSAct>& output_actions
) {
    auto t0 = std::chrono::steady_clock::now();
    NSSolverResult result;
    int na = static_cast<int>(agents.size());
    result.agents_considered = na;
    output_actions = pibt_actions;

    NSIntervalReservation reservation;

    struct Entry { int idx; bool fixed; int ticks_remaining; };
    std::vector<Entry> entries;
    for (int i = 0; i < na; i++) {
        bool fixed = agents[i].counter > 0;
        int remaining = fixed ? (10 - agents[i].counter) : 10;
        entries.push_back({i, fixed, remaining});
    }

    // Reserve FIXED
    for (auto& e : entries) {
        if (!e.fixed) continue;
        auto pred = ns_predict(agents[e.idx], pibt_actions[e.idx], cols);
        reservation.add_fixed(agents[e.idx].location, e.ticks_remaining, pred.location);
    }

    // Sort FLEXIBLE by priority desc
    std::vector<int> flex;
    for (auto& e : entries) { if (!e.fixed) flex.push_back(e.idx); }
    std::sort(flex.begin(), flex.end(),
        [&](int a, int b) { return priorities[a] > priorities[b]; });

    for (int idx : flex) {
        const auto& ag = agents[idx];
        auto manhattan = [&](int loc) {
            return std::abs(ag.goal / cols - loc / cols) + std::abs(ag.goal % cols - loc % cols);
        };
        int cur_dist = manhattan(ag.location);

        NSAct best = pibt_actions[idx];
        float best_score = -9999.0f;

        // Infer goal direction
        int goal_dir = -1;
        {
            int dr = ag.goal / cols - ag.location / cols;
            int dc = ag.goal % cols - ag.location % cols;
            if (std::abs(dc) >= std::abs(dr)) goal_dir = (dc > 0) ? 0 : 2;
            else goal_dir = (dr > 0) ? 1 : 3;
        }

        bool any_non_conflict = false;
        for (NSAct act : {NSAct::FW, NSAct::CR, NSAct::CCR, NSAct::W}) {
            auto pred = ns_predict(ag, act, cols);
            if (act == NSAct::FW && !is_valid_cell(pred.location)) continue;

            bool conflict = reservation.conflicts(ag.location, pred.location);
            if (!conflict) any_non_conflict = true;

            float progress = static_cast<float>(cur_dist - manhattan(pred.location));
            float facing = 0.0f;
            if (act == NSAct::FW && progress > 0) facing = 2.0f;
            if ((act == NSAct::CR || act == NSAct::CCR) && pred.orientation == goal_dir)
                facing = 1.0f;

            float score = progress + facing + (conflict ? -1000.0f : 0.0f);
            if (score > best_score) { best_score = score; best = act; }
        }

        // All-conflict fallback: if every action conflicts, fall back to
        // PIBT's original action (or W). Record as unresolved.
        if (!any_non_conflict) {
            best = pibt_actions[idx];  // trust PIBT's choice in deadlock
            result.unresolved_conflicts++;
        }

        auto pred = ns_predict(ag, best, cols);
        reservation.add_flexible(ag.location, pred.location);
        if (best != pibt_actions[idx]) result.actions_overridden++;
        output_actions[idx] = best;
        result.crossing_progress += cur_dist - manhattan(pred.location);
    }

    auto t1 = std::chrono::steady_clock::now();
    result.ms_used = std::chrono::duration<float, std::milli>(t1 - t0).count();
    return result;
}
