// atlas::build_priority_seed and the priority key -- the A3 one-action certified
// joint seed (PLANNER_JOINT_SEARCH 5.2/5.3; A0_VERTICAL_SLICE node J1). See
// priority_seed.h for the contract; this file owns the nontrivial procedure
// (IMPLEMENTATION_PLAN 3.2). Framework-FREE: stdlib + atlas core/geom/exec headers.
#include "joint/priority_seed.h"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "core/orientation.h"          // forward_legal, forward_delta (R5 goal derivation)
#include "exec/certificate.h"          // certify (verified fixed point)
#include "exec/resolution_kernel.h"    // resolve, AgentState
#include "geom/action_tube.h"          // next_state
#include "joint/liveness_repair.h"     // repair_seed (R5 joint liveness layer)

namespace atlas {

namespace {

// Clamp a signed value to non-negative for the fairness modular arithmetic. A tick
// or id is never legitimately negative, but a defensive clamp keeps `%` well-defined
// rather than relying on the sign of C++ integer remainder.
long long nonneg(long long v) { return v < 0 ? 0 : v; }

}  // namespace

// The lexicographic priority key (5.2). Every field is encoded so SMALLER means
// HIGHER priority. The fairness epoch is a pure function of the robot's simulation
// tick and the FIXED config -- never a global RNG -- so it rotates the tie-front
// across ticks (no permanent low-id starvation) while replays stay byte-identical.
PriorityKey priority_key(const RobotState& state, const PriorityInputs& in,
                         const FairnessConfig& fairness, int robot_count) {
    PriorityKey k;
    k.committed_rank = state.is_committed() ? 0 : 1;
    k.opened_rank = in.opened_task ? 0 : 1;
    k.starvation_rank = -in.starvation_urgency;  // more urgent sorts first
    k.errand_soon_rank = in.next_errand_completes_within_prefix ? 0 : 1;
    k.blocked_age_rank = -in.blocked_age;  // older waiter sorts first

    const long long mod =
        fairness.modulus > 0 ? fairness.modulus
                             : (robot_count > 0 ? robot_count : 1);
    const long long period = fairness.period > 0 ? fairness.period : 1;
    const long long tick = nonneg(state.simulation_tick());
    const long long offset = tick / period;      // increases as ticks pass
    const long long id = nonneg(state.robot_id());
    k.fairness_rank = (id + offset) % mod;        // rotates which tied robot leads
    k.robot_id = state.robot_id();                // final absolute tiebreak
    return k;
}

// Rank robots highest-priority-first. Sorting fleet POSITIONS (not robot ids) with
// the position as the final absolute tiebreak keeps the order total even if two
// RobotStates were to carry the same id, so no ordering can flip run-to-run.
std::vector<int> compute_priority_order(const std::vector<RobotState>& states,
                                        const std::vector<SeedRobotInput>& inputs,
                                        const FairnessConfig& fairness) {
    if (states.size() != inputs.size()) {
        throw std::invalid_argument(
            "compute_priority_order: states/inputs length mismatch");
    }
    const int n = static_cast<int>(states.size());
    std::vector<PriorityKey> keys;
    keys.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        keys.push_back(priority_key(states[i], inputs[i].priority, fairness, n));
    }
    std::vector<int> order(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&keys](int a, int b) {
        if (keys[a] < keys[b]) return true;
        if (keys[b] < keys[a]) return false;
        return a < b;  // absolute tiebreak on fleet position -> strict total order
    });
    return order;
}

SeedResult build_priority_seed(long long generation_id,
                               const std::vector<RobotState>& states,
                               const std::vector<SeedRobotInput>& inputs,
                               const GridView& grid, AgentSize agent_size,
                               const FairnessConfig& fairness,
                               int certify_max_rounds, const SeedConfig& cfg,
                               const Deadline* deadline) {
    if (states.size() != inputs.size()) {
        throw std::invalid_argument(
            "build_priority_seed: states/inputs length mismatch");
    }
    const int n = static_cast<int>(states.size());

    // (1) Publish the stable priority ranking (5.2). For the one-action slice the
    // exact resolver is id-ordered, so the ranking is recorded for the ledger and
    // for later nodes; it does not reorder the frozen resolver here.
    std::vector<int> order = compute_priority_order(states, inputs, fairness);

    // Snapshot the physics-mirror states once; resolve/certify and next_state all
    // read them.
    std::vector<AgentState> prev;
    prev.reserve(static_cast<std::size_t>(n));
    for (const RobotState& s : states) prev.push_back(s.to_tube_state());

    // (2) Assemble one request per robot (5.3 steps 1-4), in precedence order:
    //   known delay -> W ; committed -> progress the committed action ; assigned at
    //   a boundary -> route head ; otherwise (unassigned/missing/at-goal) -> W.
    std::vector<Act> proposed(static_cast<std::size_t>(n), Act::W);
    for (int i = 0; i < n; ++i) {
        const RobotState& s = states[i];
        if (s.in_delay()) {
            proposed[i] = Act::W;                 // known delay forces a wait
        } else if (s.is_committed()) {
            proposed[i] = s.current_action();     // never rerouted: progress commit
        } else if (inputs[i].route_head.has_value()) {
            proposed[i] = *inputs[i].route_head;  // first action of the R1 route
        } else {
            proposed[i] = Act::W;                 // unassigned / missing / at goal
        }
    }

    // (3) Turn the independent per-robot requests into ONE jointly executable proposal.
    RepairTelemetry repair_tel;
    if (cfg.enable_liveness_repair) {
        // R5 JOINT LIVENESS REPAIR (recovery §4.8, defect D5). Replace the naive
        // priority-blind demotion with priority-correct greedy admission + bounded exact
        // repair. Derive each robot's ONE-STEP goal (the forward cell of an FW request) so
        // the exact search has a priority potential; a rotation/committed/idle request gets
        // no goal (-1). repair_seed returns a certified fixed point (its own final certify),
        // which step (4) re-certifies idempotently -- the safety authority is unchanged.
        std::vector<int> goals(static_cast<std::size_t>(n), -1);
        for (int i = 0; i < n; ++i) {
            if (proposed[i] == Act::FW &&
                forward_legal(states[i].cell(), states[i].orientation(), grid.rows,
                              grid.cols)) {
                const int fwd =
                    states[i].cell() + forward_delta(states[i].orientation(), grid.cols);
                if (fwd >= 0 && fwd < grid.rows * grid.cols &&
                    (*grid.map)[static_cast<std::size_t>(fwd)] != 1) {
                    goals[i] = fwd;
                }
            }
        }
        RepairResult rr = repair_seed(states, proposed, goals, order, grid, agent_size,
                                      cfg.repair, deadline);
        proposed = std::move(rr.proposed);
        repair_tel = std::move(rr.telemetry);
    } else {
        // A3 baseline: resolve the whole vector once and demote every vetoed NON-committed
        // request to a planned wait. Committed requests keep their spatial intent regardless
        // of the veto (a committed action can only pause, never be replaced); the certify
        // pass below is what actually pauses a committed mover when it is unsafe.
        const KernelResult r = resolve(grid, prev, proposed, agent_size);
        for (int i = 0; i < n; ++i) {
            if (!states[i].is_committed() && r.decided[i] != proposed[i]) {
                proposed[i] = Act::W;
            }
        }
    }

    // (4) Certify so the surviving command vector is accepted verbatim (zero forced
    // waits). certify returns a verified resolver fixed point on every exit, so the
    // certified vector is safe to execute and no uncertified action escapes.
    const Certificate cert =
        certify(grid, prev, proposed, agent_size, certify_max_rounds);
    assert(cert.fixed_point_verified &&
           "certify must return a verified resolver fixed point");

    // (5) Predicted one-tick states from the certified actions, plus the digest.
    std::vector<RobotState> predicted;
    predicted.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        // No-reroute invariant: certify only ever demotes a non-W request to W, so a
        // certified action is either a wait or exactly the proposed (commit/head)
        // action -- never a spatial action absent from the robot's route/commit.
        assert((cert.certified[i] == Act::W || cert.certified[i] == proposed[i]) &&
               "seed must never emit an action absent from commit/route head");
        const AgentState next = next_state(prev[i], cert.certified[i], grid.cols);
        predicted.push_back(RobotState::from_tube_state(
            next, states[i].robot_id(), states[i].delay_min(), states[i].delay_max(),
            states[i].in_delay()));
    }
    const std::uint64_t digest = plan_digest(generation_id, cert.certified);

    PlanGeneration generation(generation_id, std::move(proposed), cert.certified,
                              std::move(predicted), digest);
    return SeedResult{std::move(generation), std::move(order), std::move(repair_tel)};
}

}  // namespace atlas
