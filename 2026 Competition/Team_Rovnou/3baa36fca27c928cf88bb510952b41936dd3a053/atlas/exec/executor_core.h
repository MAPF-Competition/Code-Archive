#pragma once
// atlas::ExecutorCore -- per-tick GO/STOP command production over staged queues
// with exact certification (EXECUTOR.md 6.1-6.3, A0 slice node E1).
// Framework-FREE: standard library plus atlas core/exec/geom headers only.
//
// next_command builds one candidate action request per robot, certifies the whole
// vector against the exact resolver, and emits GO only where the certified action
// equals the queue-front/committed action -- STOP everywhere else. Because
// atlas::certify returns a verified resolver fixed point on every exit, a GO is
// never uncertified: the protected simulator accepts every emitted GO verbatim
// with zero forced waits (proven differentially in the contract test).
//
// The candidate rules (6.1), in precedence order:
//   * empty queue          -> W / STOP;
//   * known delay          -> W / STOP;
//   * mid-action (committed)-> only the matching committed front may request GO;
//   * otherwise (boundary) -> the queue-front action requests GO.
//
// Every path returns exactly N commands. emergency_all_stop is the preallocated
// deadline tier that returns all-STOP without certifying. There is no per-tick
// heap allocation, getenv, or logging on the hot path: scratch is sized once at
// construction, and the executor is the single writer of that scratch.
//
// agent_size is the geometry box side (core/agent_size.h AgentSize). The
// integration layer resolves the config's agent_size to a concrete value and
// constructs AgentSize{value} here; tests pass AgentSize{1.0f}.
//
// Why the definitions are header-inline rather than in executor_core.cpp: the
// atlas framework-free unit suite compiles each test as a SINGLE translation unit
// and links no library object (atlas/Makefile `unit` rule is
// `$(CXX) $(UNIT_FLAGS) $< -o $@`; the `contract` rule adds only ../src/Grid.cpp).
// An out-of-line next_command in a separate .cpp would leave staged_queue_test and
// executor_core_contract_test with undefined symbols and break the atlas suite.
// Defining them `inline` keeps them visible to those single-TU tests while
// remaining ODR-safe (this mirrors map/oriented_topology.h and staged_queue.h).
// See executor_core.cpp and the E1 open-risk note for the durable Makefile fix.
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "../core/action.h"
#include "../core/agent_size.h"
#include "../core/robot_state.h"
#include "../geom/box_motion.h"
#include "certificate.h"
#include "exec_decision.h"
#include "staged_queue.h"

namespace atlas {

class ExecutorCore {
public:
    // grid: the map view (its map pointer must outlive the executor). agent_size:
    // geometry box side. robot_count: fleet size -- preallocates all hot-path
    // scratch. certify_max_rounds: the certificate fixed-point cap (0 == unbounded);
    // a small cap exercises the conservative capped branch and still never leaks an
    // uncertified survivor.
    ExecutorCore(GridView grid, AgentSize agent_size, int robot_count,
                 int certify_max_rounds = 0);

    // The normal certified command path. Fills `out` (assigned to robot_count
    // entries) with exactly one command per robot. `states` are the ACTUAL physical
    // states (carrying in_delay and mid-action commitment); `queues` are the
    // residual staged queues. Requires states.size() == queues.size() == robot_count.
    void next_command(const std::vector<RobotState>& states,
                      const std::vector<StagedQueue>& queues,
                      std::vector<TickCommand>& out);

    // Emergency deadline tier (6.3 tier 4): a preallocated all-STOP vector, emitted
    // without certification. Fills `out` with robot_count STOP commands.
    void emergency_all_stop(std::vector<TickCommand>& out) const;

    // The decision each robot's command came from, this tick. Read by the default-OFF
    // shadow cross-tab; the executor is still the single writer.
    const std::vector<std::uint8_t>& decision_shapes() const { return scratch_shape_; }

    int robot_count() const { return robot_count_; }
    int certify_max_rounds() const { return certify_max_rounds_; }

private:
    GridView grid_;
    AgentSize agent_size_;
    int robot_count_;
    int certify_max_rounds_;
    // Preallocated hot-path scratch. Reused every tick; never grown after
    // construction. The executor is the single writer, so this is not shared state.
    std::vector<AgentState> scratch_prev_;
    std::vector<Act> scratch_requested_;
    std::vector<char> scratch_go_candidate_;
    // Which of the six exclusive decisions was taken, per robot, this tick. Written
    // unconditionally (one byte per robot) and READ ONLY by the default-OFF shadow
    // cross-tab: an observability field that a gate cannot forget to fill.
    std::vector<std::uint8_t> scratch_shape_;
};

// ---- definitions (inline; see the file header for why they live here) --------

inline ExecutorCore::ExecutorCore(GridView grid, AgentSize agent_size,
                                  int robot_count, int certify_max_rounds)
    : grid_(grid),
      agent_size_(agent_size),
      robot_count_(robot_count),
      certify_max_rounds_(certify_max_rounds),
      scratch_prev_(static_cast<std::size_t>(robot_count)),
      scratch_requested_(static_cast<std::size_t>(robot_count), Act::W),
      scratch_go_candidate_(static_cast<std::size_t>(robot_count), 0),
      scratch_shape_(static_cast<std::size_t>(robot_count), 0) {}

inline void ExecutorCore::emergency_all_stop(
    std::vector<TickCommand>& out) const {
    out.assign(static_cast<std::size_t>(robot_count_), TickCommand::STOP);
}

inline void ExecutorCore::next_command(const std::vector<RobotState>& states,
                                       const std::vector<StagedQueue>& queues,
                                       std::vector<TickCommand>& out) {
    assert(static_cast<int>(states.size()) == robot_count_ &&
           "states size must equal robot_count");
    assert(static_cast<int>(queues.size()) == robot_count_ &&
           "queues size must equal robot_count");

    // Default to STOP so any path returns exactly N initialized commands.
    out.assign(static_cast<std::size_t>(robot_count_), TickCommand::STOP);

    // Build one candidate action request per robot (6.1). A robot is a GO
    // candidate only if it could legally attempt its front action this tick; the
    // certification below is the authority on whether it actually may.
    for (int i = 0; i < robot_count_; ++i) {
        const RobotState& s = states[i];
        scratch_prev_[i] = s.to_tube_state();

        // The six exclusive decisions live in exec/exec_decision.h, so the shadow cross-tab can
        // record WHICH one was taken instead of re-deriving it and drifting. Same code, same
        // order, one owner.
        const ExecRequest req = decide_request(queues[i], s);

        scratch_shape_[i] = static_cast<std::uint8_t>(req.shape);
        scratch_requested_[i] = req.requested;
        scratch_go_candidate_[i] = req.go_candidate ? 1 : 0;
    }

    // Certify the whole candidate vector against the exact resolver. certify
    // returns a verified fixed point on every exit (uncapped or the conservative
    // capped branch), so a survivor is guaranteed acceptable to the simulator.
    const Certificate cert = certify(grid_, scratch_prev_, scratch_requested_,
                                     agent_size_, certify_max_rounds_);
    assert(cert.fixed_point_verified &&
           "certify must return a verified resolver fixed point");

    // Emit GO only where the certified action still equals the requested
    // front/committed action. certify only ever demotes a non-W command to W, so
    // an unchanged entry is a certified GO and a demoted one becomes STOP. A robot
    // that was not a GO candidate stays STOP.
    for (int i = 0; i < robot_count_; ++i) {
        const bool certified_go =
            scratch_go_candidate_[i] != 0 &&
            cert.certified[static_cast<std::size_t>(i)] == scratch_requested_[i];
        out[static_cast<std::size_t>(i)] =
            certified_go ? TickCommand::GO : TickCommand::STOP;
    }
}

}  // namespace atlas
