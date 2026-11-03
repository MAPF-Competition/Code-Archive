#include <cassert>
#include <string>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/macro_ops.h"

namespace Macro = DPFork::MacroOps;

SharedEnvironment make_env() {
    SharedEnvironment env;
    env.rows = 7;
    env.cols = 7;
    env.map.assign(49, 0);
    return env;
}

int cell(int row, int col) {
    return row * 7 + col;
}

int main() {
    const auto& ops = Macro::pool();
    assert(Macro::kOpLen == 5);
    assert(Macro::kNumOps == 129);
    assert(ops.size() == Macro::kNumOps);
    // Canonical NMS order (op5_pool.h, byte-matching operations.cpp:71): the
    // reserved WWWWW is index 0, the most-forward FFFFF is index 128. This
    // replaces the retired divergent local order (FFFFF first, WWWWW last).
    assert(Macro::to_string(ops.front()) == "WWWWW");
    assert(Macro::to_string(ops.back()) == "FFFFF");

    for (const Macro::Op& op : ops) {
        assert(op.actions.size() == Macro::kOpLen);
        for (std::size_t i = 1; i < op.actions.size(); ++i) {
            assert(!Macro::is_inverse_rotation(op.actions[i - 1], op.actions[i]));
        }
    }

    SharedEnvironment env = make_env();
    // FFFFF is now the LAST canonical op (index 128); it drives the straight run.
    const Macro::Op& fffff = ops.back();
    const Macro::ApplyResult straight =
        Macro::apply(env, cell(3, 1), /*orientation=*/0, fffff);
    assert(straight.ok);
    assert(straight.poses.size() == Macro::kOpLen + 1);
    assert(straight.poses.back().cell == cell(3, 6));
    assert(straight.poses.back().orientation == 0);

    Macro::Op turn_then_forward;
    turn_then_forward.actions = {
        Action::CR, Action::FW, Action::FW, Action::W, Action::W};
    const Macro::ApplyResult turned =
        Macro::apply(env, cell(1, 3), /*orientation=*/0, turn_then_forward);
    assert(turned.ok);
    assert(turned.poses[1].cell == cell(1, 3));
    assert(turned.poses[1].orientation == 1);
    assert(turned.poses[3].cell == cell(3, 3));
    assert(turned.poses.back().cell == cell(3, 3));

    env.map[cell(3, 4)] = 1;
    const Macro::ApplyResult blocked =
        Macro::apply(env, cell(3, 1), /*orientation=*/0, fffff);
    assert(!blocked.ok);

    env.map[cell(3, 4)] = 0;
    const Macro::OperationTable table = Macro::build_table(env, ops);
    const Macro::ApplyResult from_table = table.lookup(
        cell(3, 1), /*orientation=*/0, /*op_index=*/Macro::kNumOps - 1);
    assert(from_table.ok);
    assert(from_table.poses == straight.poses);

    const Macro::RamEstimate estimate =
        Macro::estimate_table_ram(/*cells=*/250000);
    assert(estimate.min_bytes == 250000ULL * 4ULL * 129ULL * 5ULL * 4ULL);
    assert(estimate.max_bytes == 250000ULL * 4ULL * 129ULL * 5ULL * 8ULL);
    return 0;
}
