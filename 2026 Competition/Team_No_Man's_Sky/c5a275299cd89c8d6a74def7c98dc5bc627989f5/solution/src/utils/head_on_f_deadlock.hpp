#pragma once

#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "States.h"
#include "utils/assert.hpp"

namespace straple {

// Head-on F deadlock — два агента стоят в IN-FORWARD primitive (counter > 0,
// current_action == FW) с противоположными ориентациями и одинаковой целевой
// клеткой. Геометрия такая:
//
//     [agent_a, ori=S] --(F)--> [target] <--(F)-- [agent_b, ori=N]
//
// Оба физически не могут одновременно войти в target. ActionModel замечает
// directed physical-dependency cycle, отвергает F обоим (или одному из них,
// но второй потом упрётся в занятую цель), counter навсегда застревает в
// (0, maxCount), current_action остаётся FW. Это **permanent stuck** —
// они уже никогда не смогут ничего сделать.
//
// Подробнее: solution/readme/planners/step_planner.md §3 "Head-On F Deadlock".
//
// Функция вызывается:
// - из src/Simulator.cpp::move после model->step (после каждого тика
//   симулятора, независимо от executor'а — DEFAULT или кастомного);
// - из solution/src/executor/executor_dispatch.cpp::Executor::next_command
//   до диспатча в backend (executor видит env->system_states и срабатывает
//   ровно так же).
inline void check_head_on_F_deadlock(
    const std::vector<State>& states,
    int rows,
    int cols,
    int timestep,
    const char* origin)
{
#ifdef LORR_ENABLE_ASSERT
    if (rows <= 0 || cols <= 0) {
        return;
    }
    const int totalCells = rows * cols;
    const int n = static_cast<int>(states.size());

    auto forwardTarget = [rows, cols, totalCells](const State& s) -> int {
        if (s.location < 0 || s.location >= totalCells) {
            return -1;
        }
        const int row = s.location / cols;
        const int col = s.location % cols;
        switch (s.orientation) {
            case 0: return (col + 1 < cols) ? (row * cols + (col + 1)) : -1;
            case 1: return (row + 1 < rows) ? ((row + 1) * cols + col) : -1;
            case 2: return (col - 1 >= 0) ? (row * cols + (col - 1)) : -1;
            case 3: return (row - 1 >= 0) ? ((row - 1) * cols + col) : -1;
            default: return -1;
        }
    };

    std::unordered_map<int, std::vector<int>> targetToAgents;
    targetToAgents.reserve(static_cast<size_t>(n) * 2 + 1);

    for (int i = 0; i < n; i++) {
        const State& si = states[i];
        if (si.counter.count <= 0) {
            continue;
        }
        if (si.current_action != Action::FW) {
            continue;
        }
        const int target = forwardTarget(si);
        if (target < 0) {
            continue;
        }

        std::vector<int>& bucket = targetToAgents[target];
        for (int j : bucket) {
            const State& sj = states[j];
            if (((si.orientation + 2) & 3) != sj.orientation) {
                continue;
            }

            std::ostringstream oss;
            oss << "head-on F deadlock detected by " << (origin == nullptr ? "?" : origin)
                << " at t=" << timestep
                << ": agents " << i << " and " << j
                << " both mid-F targeting cell " << target
                << " from opposite directions; "
                << "a" << i << "(loc=" << si.location
                << ",ori=" << si.orientation
                << ",counter=" << si.counter.count << "/" << si.counter.maxCount << ") "
                << "a" << j << "(loc=" << sj.location
                << ",ori=" << sj.orientation
                << ",counter=" << sj.counter.count << "/" << sj.counter.maxCount << ")";
            ASSERT(false, 68, oss.str());
        }
        bucket.push_back(i);
    }
#else
    (void)states;
    (void)rows;
    (void)cols;
    (void)timestep;
    (void)origin;
#endif
}

} // namespace straple
