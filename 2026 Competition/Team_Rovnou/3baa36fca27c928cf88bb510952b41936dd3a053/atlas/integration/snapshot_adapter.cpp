// atlas::snapshot_adapter -- deep-copy the plain framework-seam values into the
// immutable EpisodeSnapshot, and the reverse field copies (see snapshot_adapter.h
// for the contract). Framework-FREE: standard library + atlas core headers only.
#include "integration/snapshot_adapter.h"

#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

#include "core/action.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "core/task.h"

namespace atlas {

namespace {

// Turn one plain observation (robot_id assigned from the fleet position) into an
// immutable RobotState. from_int rejects an out-of-range action code, and the
// orientation is range-checked, so a malformed scalar cannot enter the controller.
RobotState state_from_observation(int robot_id, const RobotObservation& o,
                                  int simulation_tick) {
    if (!is_orientation(o.orientation)) {
        throw std::invalid_argument(
            "snapshot_adapter: robot orientation out of range 0..3");
    }
    const Act action = from_int(o.current_action);  // throws on a bad code
    return RobotState(robot_id, o.cell, o.orientation, action, o.counter_count,
                      o.counter_max, o.delay_min, o.delay_max, o.in_delay,
                      simulation_tick);
}

std::vector<RobotState> states_from_observations(
    const std::vector<RobotObservation>& obs, int simulation_tick) {
    std::vector<RobotState> out;
    out.reserve(obs.size());
    for (std::size_t i = 0; i < obs.size(); ++i) {
        out.push_back(
            state_from_observation(static_cast<int>(i), obs[i], simulation_tick));
    }
    return out;
}

// The residual staged-queue front for one robot: -1 -> empty; a motion code ->
// StagedEntry::motion; W -> StagedEntry::wait; NA (4) is not a valid queue entry.
std::optional<StagedEntry> staged_head_from_code(int code) {
    if (code < 0) return std::nullopt;
    const Act a = from_int(code);  // throws on a bad code
    if (is_motion(a)) return StagedEntry::motion(a);
    if (a == Act::W) return StagedEntry::wait();
    throw std::invalid_argument(
        "snapshot_adapter: a staged-queue head cannot be NA (use -1 for empty)");
}

}  // namespace

EpisodeSnapshot build_snapshot(const SnapshotInputs& in) {
    const std::size_t n = in.actual.size();
    if (in.planning_start.size() != n) {
        throw std::invalid_argument(
            "snapshot_adapter: actual/planning_start robot count mismatch");
    }
    if (in.accepted_assignments.size() != n) {
        throw std::invalid_argument(
            "snapshot_adapter: accepted_assignments length != robot count");
    }
    if (in.staged_head_actions.size() != n) {
        throw std::invalid_argument(
            "snapshot_adapter: staged_head_actions length != robot count");
    }

    std::vector<RobotState> actual =
        states_from_observations(in.actual, in.simulation_tick);
    std::vector<RobotState> planning_start =
        states_from_observations(in.planning_start, in.simulation_tick);

    // Delay observations are the physical delay channel, read off `actual`.
    std::vector<DelayObservation> delays;
    delays.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        delays.push_back(DelayObservation{static_cast<int>(i), in.actual[i].in_delay,
                                          in.actual[i].delay_min,
                                          in.actual[i].delay_max});
    }

    std::vector<TaskSnapshot> tasks;
    tasks.reserve(in.tasks.size());
    for (const TaskObservation& t : in.tasks) {
        tasks.emplace_back(t.task_id, t.reveal_tick, t.assigned_robot,
                           t.next_errand_index, t.ordered_locations);
    }

    std::vector<std::optional<StagedEntry>> heads;
    heads.reserve(n);
    for (int code : in.staged_head_actions) {
        heads.push_back(staged_head_from_code(code));
    }

    std::vector<int> map_copy = in.map;                    // deep copy
    std::vector<int> accepted = in.accepted_assignments;   // deep copy
    return EpisodeSnapshot(in.rows, in.cols, std::move(map_copy), in.simulation_tick,
                           in.action_duration, std::move(actual),
                           std::move(planning_start), std::move(delays),
                           std::move(tasks), std::move(accepted), std::move(heads));
}

RobotObservation observe(const RobotState& state) {
    RobotObservation o;
    o.cell = state.cell();
    o.orientation = state.orientation();
    o.current_action = to_int(state.current_action());
    o.counter_count = state.counter_count();
    o.counter_max = state.counter_max();
    o.delay_min = state.delay_min();
    o.delay_max = state.delay_max();
    o.in_delay = state.in_delay();
    return o;
}

std::vector<int> assignment_to_plain(const std::vector<int>& assignment) {
    return assignment;  // a copy: the entry owns the returned buffer
}

std::vector<int> plan_actions_to_plain(const PlanGeneration& plan) {
    std::vector<int> out;
    out.reserve(plan.certified_actions().size());
    for (Act a : plan.certified_actions()) out.push_back(to_int(a));
    return out;
}

std::vector<int> commands_to_plain(const std::vector<TickCommand>& commands) {
    std::vector<int> out;
    out.reserve(commands.size());
    for (TickCommand c : commands) {
        out.push_back(c == TickCommand::GO ? 0 : 1);
    }
    return out;
}

}  // namespace atlas
