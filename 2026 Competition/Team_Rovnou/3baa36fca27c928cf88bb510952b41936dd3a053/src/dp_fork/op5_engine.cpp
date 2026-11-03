// F5 --- the FRAMEWORK-FREE engine core: joint-assign the fleet (F3) then commit
// the leading commit_slots actions of each robot's chosen 5-slot op.
// COMPLETE-OR-REFUSE. See op5_engine.h for the two-variable contract. The
// framework facade plan() lives in op5_engine_facade.cpp; this TU includes NO
// SharedEnvironment and NO boost so tests/op5_engine_test.cpp links it directly.

#include "op5_engine.h"

#include <algorithm>

namespace DPFork {
namespace Op5 {

namespace {

EngineResult empty_result(int robots, const EngineConfig& config) {
    EngineResult result;
    result.lookahead_slots = std::max(kOpLen, config.num_steps);
    result.commit_slots = config.num_steps;
    result.actions.assign(static_cast<std::size_t>(std::max(robots, 0)), {});
    result.funnel.reset();
    return result;
}

void emit_all_wait(EngineResult& result, int robots, int commit_steps) {
    for (int robot = 0; robot < robots; ++robot) {
        result.actions[static_cast<std::size_t>(robot)].assign(
            static_cast<std::size_t>(commit_steps), W);
    }
    const long long committed = static_cast<long long>(robots) * commit_steps;
    result.funnel.actions_committed = committed;
    result.funnel.committed_from_5slot = committed;
    result.funnel.outcome = Outcome::AllWRefuse;
    result.source_op_eval_slots.assign(
        static_cast<std::size_t>(committed), result.lookahead_slots);
}

}  // namespace

EngineResult run(const GridView& grid, const Heuristic& h,
                 const std::vector<RobotState>& robots, const EngineConfig& cfg) {
    const int n = static_cast<int>(robots.size());
    const int commit_n = std::min(cfg.num_steps, kOpLen);
    EngineResult result = empty_result(n, cfg);
    if (n <= 0 || commit_n <= 0) {
        return result;
    }
    if (cfg.deadline_expired) {
        emit_all_wait(result, n, commit_n);
        return result;
    }
    AssignConfig acfg;
    acfg.seed = cfg.seed;
    JointAssigner assigner(grid, h, acfg);
    const AssignResult ar = assigner.assign(robots);
    return commit_assignment(ar, robots, cfg);
}

EngineResult commit_assignment(const AssignResult& assignment,
                               const std::vector<RobotState>& robots,
                               const EngineConfig& cfg) {
    const int n = static_cast<int>(robots.size());
    const int commit_n = std::min(cfg.num_steps, kOpLen);
    EngineResult res = empty_result(n, cfg);
    if (n <= 0 || commit_n <= 0 ||
        assignment.ops.size() != robots.size()) {
        return res;
    }
    const std::array<Op, kNumOps>& P = pool();
    long long committed = 0;
    long long from_5slot = 0;
    long long motions = 0;
    res.source_op_eval_slots.clear();
    res.source_op_eval_slots.reserve(static_cast<std::size_t>(n) * commit_n);
    for (int r = 0; r < n; ++r) {
        const OpId id = assignment.ops[static_cast<std::size_t>(r)];
        const Op& op = P[static_cast<std::size_t>(id)];
        std::vector<Action>& out = res.actions[static_cast<std::size_t>(r)];
        out.reserve(static_cast<std::size_t>(commit_n));
        for (int d = 0; d < commit_n; ++d) {
            const Action a = op[static_cast<std::size_t>(d)];
            out.push_back(a);
            ++committed;
            ++from_5slot;  // every op in the pool is evaluated over kOpLen slots
            if (a != W) ++motions;
            // this committed action's source op was evaluated over lookahead
            // slots (>= 5) -- the mandate ledger.
            res.source_op_eval_slots.push_back(res.lookahead_slots);
        }
    }

    res.funnel = assignment.funnel;
    res.funnel.actions_committed = committed;
    res.funnel.committed_from_5slot = from_5slot;
    res.funnel.motions_staged = motions;
    // Complete-or-refuse tag: a window with zero staged motion is a complete
    // all-W refuse; otherwise the greedy assignment moved the fleet.
    res.funnel.outcome =
        motions > 0 ? Outcome::GreedyComplete : Outcome::AllWRefuse;

    return res;
}

}  // namespace Op5
}  // namespace DPFork
