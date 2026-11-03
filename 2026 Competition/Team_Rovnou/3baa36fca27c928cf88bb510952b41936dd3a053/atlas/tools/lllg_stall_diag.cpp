// LLLG STALL DIAGNOSTIC (N0e, S3b recovery plan section 4) -- the E3 local
// reproduction of the remote LLLG maze stall, PROMOTED from atlas/build/diag/
// (gitignored) so every local gate of the recovery campaign is re-derivable from the
// repository. Body unchanged from the E3 instrument that produced the plan's numbers.
//
// WHAT IT IS: a SCREENING PROXY, never effect evidence. It runs the ControllerRuntime
// planner window-by-window on a refresh workload with NO executor and NO staged queue,
// so its throughput proxy (goals_cum) is not a task score and its deltas are not
// effect sizes. Only same-binary paired remote ABBA (atlas/tools/remote_abba.sh)
// numbers claim effect. Use this to screen whether the wait-ratchet mechanism is
// present, absent, or changed shape -- nothing more.
//
// WHAT IT REPRODUCES (remote ABBA maze-32-32-2, 8 seeds, 3000t: OFF mean 270.6 tasks
// vs ON mean 73.5, HARM -72.8%; ON plans ~84-87% waits). Local baseline at promotion,
// 60 windows / 40 robots / d=3 / horizon 4, R-mode (task refresh):
//
//   OFF-R motion_share=0.9350 goals=185 last-20-window tput=61
//   ON -R motion_share=0.4867 goals=101 last-20-window tput=13   (the ratchet)
//
// last-20 tput = goals_cum(w59) - goals_cum(w39), read off the per-window lines.
//
// BUILD (from atlas/, isolated scratch output -- never the shared build dir):
//
//   mkdir -p build/scratch_lllg_diag && g++ -std=c++17 -O2 -Wall -Wextra -UNDEBUG \
//     -pthread -I. tools/lllg_stall_diag.cpp exec/*.cpp \
//     integration/controller_runtime.cpp integration/initialization.cpp \
//     integration/snapshot_adapter.cpp joint/*.cpp joint/lllg/*.cpp map/*.cpp \
//     route/*.cpp runtime/config.cpp schedule/*.cpp telemetry/counters.cpp \
//     telemetry/schema.cpp -o build/scratch_lllg_diag/lllg_stall_diag
//
// RUN (from atlas/, so the map resolves via the "../" root):
//
//   ./build/scratch_lllg_diag/lllg_stall_diag
//
// DETERMINISM: the fixture is a function of the tracked map file and integer
// arithmetic alone (starts r*97, goals t*211, refresh stride 337 -- coprime with the
// maze's 666 free cells); the deadline is Deadline::unlimited() ON PURPOSE so the
// bytes are not a function of host speed (the remote stall showed plan_ms_mean 6.2
// against a 1000 ms window -- the mechanism is not deadline-bound). Two runs must be
// byte-identical.
//
// TWO WORKLOAD MODES, four arms total:
//   P (persistent): the 40 goals never change. This is the literal E3 spec -- but it
//     SATURATES: once a robot stands on its errand, a wait is the CORRECT plan, so both
//     arms decay to near-zero motion and terminal_hold_paths merely tracks at_goal.
//   R (refresh): the remote workload shape. The moment a robot arrives, its task is
//     replaced (new task id, next deterministic far goal: base + k*337 mod n_free), so
//     the fleet always has somewhere to go and goals_cum is a task-throughput proxy.
//     A vanished accepted id leaves its robot free by construction
//     (OwnershipLedger::reconstruct never marks a claimant of a missing task).
//
// Per window per arm it prints ONE line: the order_schedules() action mix (FW/CR/CCR/W
// over all robots x slots), the moving share (robots whose certified head is a motion),
// and cumulative goal arrivals. The ON arms add the per-window LLLG outcome and the
// engagement/guidance/warm-start counters. The trend over 60 windows separates
//   H-A "wait-born"    : window 1 is already wait-heavy, and
//   H-B "wait-ratchet" : window 1 is fine and the wait share grows window over window.
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/episode_snapshot.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "joint/lllg/planner.h"
#include "runtime/deadline.h"
namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::AssignmentGeneration;
using atlas::ControllerRuntime;
using atlas::Deadline;
using atlas::EpisodeSnapshot;
using atlas::GridView;
using atlas::LllgOutcome;
using atlas::LllgTelemetry;
using atlas::PlanGeneration;
using atlas::RobotState;
using atlas::RuntimeParams;
using atlas::SnapshotInputs;
using atlas::TaskObservation;
using atlas::TubeState;

constexpr int kRobots = 40;
constexpr int kWindows = 60;
constexpr int kHorizon = 4;
constexpr int kDuration = 3;
constexpr int kGoalStride = 337;  // coprime with 666 (maze free-cell count): cycles all

// ---------------------------------------------------------------- the fixture ----
// Byte-for-byte the loader and construction discipline of lllg_planner_test.cpp: the
// fixture is a function of the tracked map file and integer arithmetic alone.

struct LoadedMap {
    bool ok = false;
    int rows = 0;
    int cols = 0;
    std::vector<int> cells;
};

LoadedMap load_map(const std::string& relative) {
    const std::string roots[] = {"../", "", "../../"};
    for (const std::string& root : roots) {
        std::ifstream f(root + relative);
        if (!f.is_open()) continue;
        LoadedMap m;
        std::string line;
        std::getline(f, line);
        std::getline(f, line);
        m.rows = std::atoi(line.c_str() + line.find(' ') + 1);
        std::getline(f, line);
        m.cols = std::atoi(line.c_str() + line.find(' ') + 1);
        std::getline(f, line);
        m.cells.assign(static_cast<std::size_t>(m.rows) * static_cast<std::size_t>(m.cols), 0);
        for (int r = 0; r < m.rows; ++r) {
            if (!std::getline(f, line)) return LoadedMap{};
            if (static_cast<int>(line.size()) < m.cols) return LoadedMap{};
            for (int c = 0; c < m.cols; ++c) {
                const char ch = line[static_cast<std::size_t>(c)];
                m.cells[static_cast<std::size_t>(r) * static_cast<std::size_t>(m.cols) +
                        static_cast<std::size_t>(c)] = (ch == '@' || ch == 'T') ? 1 : 0;
            }
        }
        m.ok = true;
        return m;
    }
    return LoadedMap{};
}

struct Fixture {
    LoadedMap map;
    std::vector<int> free_cells;
    std::vector<RobotState> robots;
    std::vector<TaskObservation> tasks;
    std::vector<int> goal_index;  // per task: index into free_cells of its CURRENT goal

    bool build(const std::string& relative) {
        map = load_map(relative);
        if (!map.ok) return false;
        for (int i = 0; i < map.rows * map.cols; ++i) {
            if (map.cells[static_cast<std::size_t>(i)] == 0) free_cells.push_back(i);
        }
        const std::size_t n_free = free_cells.size();
        for (int r = 0; r < kRobots; ++r) {
            const int cell = free_cells[static_cast<std::size_t>(r) * 97 % n_free];
            robots.push_back(
                RobotState(r, cell, atlas::kEast, Act::NA, 0, kDuration, 0, 0, false, 0));
        }
        // 40 far goals: one errand per task, the fixture pattern t*211 % n_free.
        for (int t = 0; t < kRobots; ++t) {
            const int gi = static_cast<int>(static_cast<std::size_t>(t) * 211 % n_free);
            TaskObservation ob;
            ob.task_id = 100 + t;
            ob.ordered_locations = {free_cells[static_cast<std::size_t>(gi)]};
            tasks.push_back(ob);
            goal_index.push_back(gi);
        }
        return true;
    }

    GridView grid() const { return GridView{map.rows, map.cols, &map.cells}; }
};

// -------------------------------------------------------------- the episode ------

struct ArmSummary {
    long long motion_heads = 0;   // certified heads that are motions, over all windows
    long long head_slots = 0;     // robots x windows
    long long goals_cum = 0;      // cumulative arrival events (cell==assigned goal)
    double w1_moving_share = 0.0; // window-1 moving share, for H-A vs H-B
    bool active = false;
};

ArmSummary run_arm(const Fixture& fx, bool knob_on, bool refresh) {
    ArmSummary sum;
    const GridView grid = fx.grid();
    RuntimeParams params;
    params.small_lllg = knob_on;
    ControllerRuntime planner(grid, AgentSize{1.0f}, kRobots, params);
    sum.active = planner.small_lllg_active();
    char arm[8];
    std::snprintf(arm, sizeof arm, "%s-%c", knob_on ? "ON " : "OFF", refresh ? 'R' : 'P');
    std::printf("[E3] arm=%s small_lllg_active=%d\n", arm, sum.active ? 1 : 0);

    const std::size_t n_free = fx.free_cells.size();
    std::vector<RobotState> actual = fx.robots;
    std::vector<TaskObservation> tasks = fx.tasks;   // mutable in refresh mode
    std::vector<int> goal_index = fx.goal_index;     // parallel to `tasks`
    std::vector<int> accepted(static_cast<std::size_t>(kRobots), -1);
    std::vector<char> was_at_goal(static_cast<std::size_t>(kRobots), 0);
    int next_task_id = 10000;

    for (int w = 0; w < kWindows; ++w) {
        SnapshotInputs in;
        in.rows = fx.map.rows;
        in.cols = fx.map.cols;
        in.map = fx.map.cells;
        in.simulation_tick = w * kDuration;
        in.action_duration = kDuration;
        for (int r = 0; r < kRobots; ++r) {
            in.actual.push_back(atlas::observe(actual[static_cast<std::size_t>(r)]));
        }
        in.planning_start = in.actual;
        in.tasks = tasks;
        in.accepted_assignments = accepted;
        in.staged_head_actions.assign(static_cast<std::size_t>(kRobots), -1);
        const EpisodeSnapshot snap = atlas::build_snapshot(in);

        const AssignmentGeneration asg = planner.schedule(snap);
        accepted = asg.assignment();

        // Deadline::unlimited() ON PURPOSE (same reason as the pinned test): a wall-clock
        // budget makes the bytes a function of host speed. The remote stall showed
        // busy_after_deadline=0 and plan_ms_mean=6.2 -- the search is NOT deadline-bound,
        // so an unlimited deadline reproduces the mechanism, not an artifact.
        const PlanGeneration pg = planner.plan(snap, asg, Deadline::unlimited(), kHorizon);

        // Action mix of the FULL order schedules (all robots, all slots, waits at their
        // true slots), and the moving share of the certified heads.
        long long mix[4] = {0, 0, 0, 0};  // FW CR CCR W
        const std::vector<std::vector<Act>>& scheds = planner.order_schedules();
        for (const std::vector<Act>& row : scheds) {
            for (const Act a : row) {
                const int k = atlas::to_int(a);
                if (k >= 0 && k < 4) ++mix[k];
            }
        }
        const std::vector<Act>& head = pg.certified_actions();
        int moving = 0;
        for (int r = 0; r < kRobots; ++r) {
            if (atlas::is_motion(head[static_cast<std::size_t>(r)])) ++moving;
        }
        sum.motion_heads += moving;
        sum.head_slots += kRobots;
        const double mshare = static_cast<double>(moving) / static_cast<double>(kRobots);
        if (w == 0) sum.w1_moving_share = mshare;

        // Advance every robot by its certified head action x d ticks, exactly as
        // run_episode does in the pinned test.
        for (int r = 0; r < kRobots; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            TubeState ts = actual[ri].to_tube_state();
            for (int t = 0; t < kDuration; ++t) {
                ts = atlas::next_state(ts, head[ri], fx.map.cols);
            }
            actual[ri] = RobotState::from_tube_state(ts, r, 0, 0, false);
        }

        // Goal arrivals: an event is a robot standing on its ASSIGNED task's errand cell
        // at a window boundary where it was not standing on it at the previous one. In
        // refresh mode an arrival immediately mints a REPLACEMENT task (new id, next
        // deterministic far goal), so goals_cum is a task-throughput proxy.
        int at_goal_now = 0;
        for (int r = 0; r < kRobots; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            const int tid = accepted[ri];
            int task_slot = -1;
            for (int t = 0; t < static_cast<int>(tasks.size()); ++t) {
                if (tasks[static_cast<std::size_t>(t)].task_id == tid) task_slot = t;
            }
            const int g = task_slot >= 0
                              ? tasks[static_cast<std::size_t>(task_slot)].ordered_locations[0]
                              : -1;
            const bool at = g >= 0 && actual[ri].cell() == g;
            if (at) ++at_goal_now;
            if (at && !was_at_goal[ri]) ++sum.goals_cum;
            if (at && refresh) {
                const std::size_t ts = static_cast<std::size_t>(task_slot);
                const int gi = (goal_index[ts] + kGoalStride) % static_cast<int>(n_free);
                TaskObservation nb;
                nb.task_id = next_task_id++;
                nb.ordered_locations = {fx.free_cells[static_cast<std::size_t>(gi)]};
                tasks[ts] = nb;
                goal_index[ts] = gi;
                accepted[ri] = -1;      // task done; the scheduler reassigns next window
                was_at_goal[ri] = 0;    // the new goal is elsewhere by construction
            } else {
                was_at_goal[ri] = at ? 1 : 0;
            }
        }

        if (knob_on) {
            const LllgTelemetry tel = planner.last_lllg_telemetry();
            std::printf(
                "[E3] arm=%s w=%02d FW=%lld CR=%lld CCR=%lld W=%lld moving=%d/%d "
                "share=%.3f at_goal=%d goals_cum=%lld outcome=%s gp=%lld reused=%lld "
                "replan=%lld thold=%lld gfc_req=%lld gfc_cert=%lld seed_reuse=%lld "
                "hln=%lld succ_cert=%lld llc_exp=%lld\n",
                arm, w, mix[0], mix[1], mix[2], mix[3], moving, kRobots, mshare,
                at_goal_now, sum.goals_cum, atlas::to_string(planner.last_lllg_outcome()),
                tel.guidance_paths, tel.reused_paths, tel.replanned_paths,
                tel.terminal_hold_paths, tel.guided_first_choices_requested,
                tel.guided_first_choices_certified, tel.seed_slots_reused,
                tel.high_level_nodes_created, tel.successors_certified,
                tel.low_level_constraints_expanded);
        } else {
            std::printf(
                "[E3] arm=%s w=%02d FW=%lld CR=%lld CCR=%lld W=%lld moving=%d/%d "
                "share=%.3f at_goal=%d goals_cum=%lld\n",
                arm, w, mix[0], mix[1], mix[2], mix[3], moving, kRobots, mshare,
                at_goal_now, sum.goals_cum);
        }
    }
    return sum;
}

void print_summary(const char* label, const ArmSummary& s) {
    std::printf(
        "[E3] SUMMARY %s motion_share=%.4f (%lld/%lld) goals_cum=%lld active=%d "
        "w1_moving_share=%.3f\n",
        label, static_cast<double>(s.motion_heads) / static_cast<double>(s.head_slots),
        s.motion_heads, s.head_slots, s.goals_cum, s.active ? 1 : 0, s.w1_moving_share);
}

}  // namespace

int main() {
    Fixture fx;
    if (!fx.build("example_problems/maze.domain/maps/maze-32-32-2.map")) {
        std::fprintf(stderr, "e3_lllg_stall_repro: FAIL: maze-32-32-2.map not readable\n");
        return 1;
    }

    const ArmSummary off_p = run_arm(fx, /*knob_on=*/false, /*refresh=*/false);
    const ArmSummary on_p = run_arm(fx, /*knob_on=*/true, /*refresh=*/false);
    const ArmSummary off_r = run_arm(fx, /*knob_on=*/false, /*refresh=*/true);
    const ArmSummary on_r = run_arm(fx, /*knob_on=*/true, /*refresh=*/true);

    std::printf("[E3] SUMMARY windows=%d robots=%d d=%d horizon=%d\n", kWindows, kRobots,
                kDuration, kHorizon);
    print_summary("OFF-P", off_p);
    print_summary("ON -P", on_p);
    print_summary("OFF-R", off_r);
    print_summary("ON -R", on_r);
    return 0;
}
