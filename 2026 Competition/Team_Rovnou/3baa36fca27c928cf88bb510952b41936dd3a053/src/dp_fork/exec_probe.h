#pragma once
// [EXEC] DEV-only diagnostic: per-EXECUTION-TICK GO/STOP + delay snapshot, for
// rule-faithful executor visualization (the competition's dual-timescale model:
// the executor issues a GO/STOP command to every robot EVERY tick, and robots
// may be in a probabilistic delay that forces a STOP). Unlike [FLEET] (emitted
// at the slower plan() cadence), this fires every execution tick from
// Executor::next_command, so it captures the true tick-level GO/STOP and the
// per-tick delay events.
//
//   [EXEC] t=<tick> a=<id> x=<x> y=<y> cmd=<0=GO|1=STOP> indelay=<0|1>
//          counter=<mid-action progress> maxc=<ticks per action>
//
// Gated by LORR_EXEC_DUMP="lo:hi" (default OFF => prod/eval inert). Pure stderr;
// changes no executor decision.
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "SharedEnv.h"
#include "common.h"  // enum ExecutionCommand {GO, STOP}
#include "planner_cap.h"
#include "trace.h"

namespace DPFork {
namespace ExecProbe {

inline bool window(int& lo, int& hi) {
    static int s_lo = -1, s_hi = -1, s_parsed = 0;
    if (!s_parsed) {
        s_parsed = 1;
        if (const char* e = std::getenv("LORR_EXEC_DUMP")) {
            int a = 0, b = 0;
            if (std::sscanf(e, "%d:%d", &a, &b) == 2 && b >= a) { s_lo = a; s_hi = b; }
        }
    }
    lo = s_lo;
    hi = s_hi;
    return s_lo >= 0;
}

// Called at the end of Executor::next_command (after the GO/STOP decision), so
// agent_command holds this tick's command. env->system_states carries the true
// live pose, the delay flag, and the mid-action counter.
inline void tick(SharedEnvironment* env,
                 const std::vector<ExecutionCommand>& agent_command) {
    int lo, hi;
    if (!window(lo, hi)) return;
    const int t = env->system_timestep;
    if (t < lo || t > hi) return;
    const int n = env->num_of_agents;
    const int ns = static_cast<int>(env->system_states.size());
    const int nc = static_cast<int>(agent_command.size());
    for (int i = 0; i < n && i < ns; i++) {
        const auto& s = env->system_states[i];
        if (s.location < 0) continue;
        const int cmd = (i < nc) ? static_cast<int>(agent_command[i]) : -1;
        std::fprintf(stderr,
                     "[EXEC] t=%d a=%d x=%d y=%d cmd=%d indelay=%d counter=%d maxc=%d\n",
                     t, i, s.location % env->cols, s.location / env->cols,
                     cmd, s.delay.inDelay ? 1 : 0, s.counter.count, s.counter.maxCount);
    }
}

// [TRACE] exec + ctx/blocker layers (MICROSCOPE_PLAN §2.2). Per traced agent per
// EXECUTION tick: pose/orientation/GO-STOP/staged-front/delay/counter, plus a
// fleet blocker chain. A STOP that is not a self-delay and faces another agent
// records that agent as the blocker; resolve_blocker_root then walks to the root
// (a mutual face-off is a HEADON cycle). Guarded on Trace::active -> a
// trace-disabled run allocates nothing and is byte-identical.
inline void trace_tick(SharedEnvironment* env,
                       const std::vector<ExecutionCommand>& agent_command) {
    const DPFork::Trace::Config& c = DPFork::Trace::detail::global_config();
    const bool ledger = DPFork::Trace::ledger_enabled();
    if (!c.active && !ledger) return;

    const int t = env->system_timestep;
    const int n = env->num_of_agents;
    const int ns = static_cast<int>(env->system_states.size());
    const int nc = static_cast<int>(agent_command.size());
    const int cols = env->cols;
    const int rows = env->rows;
    const int ncells = cols * rows;

    // Live occupancy (only built while tracing is active).
    std::vector<int> occ(ncells, -1);
    for (int i = 0; i < n && i < ns; ++i) {
        const int loc = env->system_states[i].location;
        if (loc >= 0 && loc < ncells) occ[loc] = i;
    }
    // Cell directly ahead of (loc, ori) with column/row boundary guards, or -1.
    auto cell_ahead = [&](int loc, int ori) -> int {
        const int col = loc % cols, row = loc / cols;
        switch (ori) {
            case 0: return col < cols - 1 ? loc + 1 : -1;     // east
            case 1: return row < rows - 1 ? loc + cols : -1;  // south
            case 2: return col > 0 ? loc - 1 : -1;            // west
            case 3: return row > 0 ? loc - cols : -1;         // north
            default: return -1;
        }
    };
    // Fleet blocker edges: who is directly in front of each STOP-not-delayed agent.
    std::vector<int> blocker_of(n, -1);
    for (int i = 0; i < n && i < ns; ++i) {
        const auto& s = env->system_states[i];
        if (s.location < 0) continue;
        const int cmd = (i < nc) ? static_cast<int>(agent_command[i]) : -1;
        const bool stopped = (cmd == static_cast<int>(STOP)) && !s.delay.inDelay;
        if (!stopped) continue;
        const int a = cell_ahead(s.location, s.orientation);
        if (a >= 0 && a < ncells && occ[a] >= 0 && occ[a] != i) blocker_of[i] = occ[a];
    }

    // Fleet wait-attribution ledger (§4): classify EVERY agent this tick into one
    // exclusive WaitCode. DEADHEAD needs an oracle distance not held here, so it
    // is left to the planner-side attribution; the reconciliation % surfaces the
    // residual. last_loc detects motion (progress) across ticks.
    if (ledger) {
        static std::vector<int> last_loc;
        if (static_cast<int>(last_loc.size()) != n) last_loc.assign(n, -1);
        for (int i = 0; i < n && i < ns; ++i) {
            const auto& s = env->system_states[i];
            if (s.location < 0) continue;
            const int cmd = (i < nc) ? static_cast<int>(agent_command[i]) : -1;
            const bool indelay = s.delay.inDelay;
            const bool stopped = (cmd == static_cast<int>(STOP)) && !indelay;
            const int blk = blocker_of[i];
            // Attribute delay-amplification to the ROOT of the block chain (the
            // ultimate cause), not just the direct neighbour — that is why the
            // chain is resolved. A cycle is a HEADON, not a delay.
            const DPFork::Trace::BlockerRoot br =
                DPFork::Trace::resolve_blocker_root(blocker_of, i);
            const bool cyc = br.is_cycle;
            const bool root_dly = !cyc && br.root >= 0 && br.root < ns &&
                                  env->system_states[br.root].delay.inDelay;
            const bool rot = (s.current_action == Action::CR ||
                              s.current_action == Action::CCR);
            const bool moved = last_loc[i] >= 0 && s.location != last_loc[i];
            // A planner-scheduled hold is a loss, not FORWARD (R1): the system's
            // dominant loss channel. The executor does not keep W in current_action
            // (default_executor.cpp:91 special-cases W/NA), so a hold is detected
            // structurally: free to go (not STOP), no move, and not mid-locomotion
            // (FW/CR/CCR) -> the agent is idling in place by plan.
            const bool locomoting = (s.current_action == Action::FW ||
                                     s.current_action == Action::CR ||
                                     s.current_action == Action::CCR);
            const bool planned_wait = !stopped && !moved && !locomoting;
            // DEADHEAD proxy: a move that increases Manhattan distance to the goal
            // is motion away from the target. Manhattan ignores walls (a forced
            // detour around an obstacle is not truly wrong-way), so this under- or
            // over-counts near walls; the planner-side gp_h attribution refines it.
            const int goal = env->goal_locations[i].empty()
                ? -1 : env->goal_locations[i].front().first;
            bool detour = false;
            if (moved && goal >= 0) {
                auto man = [&](int a, int b) {
                    return std::abs(a % cols - b % cols) +
                           std::abs(a / cols - b / cols);
                };
                detour = man(s.location, goal) > man(last_loc[i], goal);
            }
            DPFork::Trace::WaitFeatures wf;
            wf.parked = DPFork::PlannerCap::is_static_parked(env, i);
            wf.self_delayed = indelay;
            wf.no_task = env->goal_locations[i].empty();
            wf.exec_stopped = stopped && blk < 0;
            wf.head_on_loser = stopped && cyc;
            wf.blocked_by_delayed = stopped && root_dly;
            wf.in_queue = stopped && blk >= 0 && !cyc && !root_dly;
            wf.rotating = rot && !stopped;
            wf.detour = detour;
            wf.planned_wait = planned_wait;
            wf.progressed = moved && !detour;
            DPFork::Trace::ledger_add(DPFork::Trace::classify_wait(wf));
            last_loc[i] = s.location;
        }
        // Periodic cumulative dump to the run log (reliable, unlike the exit-time
        // destructor). The last line printed is the final tally.
        if (t % 50 == 0) DPFork::Trace::ledger_dump(std::cerr);
    }

    if (!c.active) return;
    for (int i = 0; i < n && i < ns; ++i) {
        if (!DPFork::Trace::should_trace(c, i, t)) continue;
        const auto& s = env->system_states[i];
        const int cmd = (i < nc) ? static_cast<int>(agent_command[i]) : -1;
        const int action =
            i >= static_cast<int>(env->staged_actions.size()) ||
                    env->staged_actions[i].empty()
                ? -1 : static_cast<int>(env->staged_actions[i].front());
        const int goal = env->goal_locations[i].empty()
            ? -1 : env->goal_locations[i].front().first;
        DPFork::Trace::emit(
            t, i, "exec", "tick",
            DPFork::Trace::exec_layer_data(
                s.location % cols, s.location / cols, s.orientation, cmd,
                s.delay.inDelay ? 1 : 0, s.counter.count, goal, action));
        const DPFork::Trace::BlockerRoot br =
            DPFork::Trace::resolve_blocker_root(blocker_of, i);
        DPFork::Trace::emit(
            t, i, "ctx", "blocker",
            "\"blocker\":" + std::to_string(blocker_of[i]) +
            ",\"root\":" + std::to_string(br.root) +
            ",\"cycle\":" + std::to_string(br.is_cycle ? 1 : 0) +
            ",\"depth\":" + std::to_string(br.depth));
    }
}

}  // namespace ExecProbe
}  // namespace DPFork
