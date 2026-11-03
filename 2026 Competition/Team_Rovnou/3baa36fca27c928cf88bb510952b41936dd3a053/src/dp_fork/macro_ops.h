#pragma once

// DEPRECATED POOL SOURCE. The canonical 129-op depth-5 vocabulary now lives in
// src/dp_fork/op5_pool.h (WWWWW at index 0, byte-matching the winning
// submission's operations.cpp:71). This header's pool() RE-EXPORTS that
// canonical pool (plan docs/FIVE_STEP_GENERATION_PLAN.md §4.1): the old
// divergent generator here (FFFFF first, WWWWW at 128, 64/129 overlap) is
// retired so no divergent second pool remains live. This file survives only for
// its apply()/OperationTable RAM helpers exercised by tests/macro_ops_test.cpp;
// new code must code against DPFork::Op5 (op5_types.h / op5_pool.h) instead.

#include "SharedEnv.h"
#include "op5_pool.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace DPFork::MacroOps {

constexpr int kOpLen = 5;
constexpr int kNumOps = 129;

struct Op {
    std::array<Action, kOpLen> actions = {
        Action::W, Action::W, Action::W, Action::W, Action::W};
};

struct Pose {
    int cell = -1;
    int orientation = 0;

    bool operator==(const Pose& other) const {
        return cell == other.cell && orientation == other.orientation;
    }
};

struct ApplyResult {
    bool ok = false;
    std::vector<Pose> poses;
};

struct RamEstimate {
    std::uint64_t min_bytes = 0;
    std::uint64_t max_bytes = 0;
};

inline bool is_inverse_rotation(Action lhs, Action rhs) {
    return (lhs == Action::CR && rhs == Action::CCR) ||
           (lhs == Action::CCR && rhs == Action::CR);
}

inline char action_char(Action action) {
    if (action == Action::FW) return 'F';
    if (action == Action::CR) return 'R';
    if (action == Action::CCR) return 'C';
    return 'W';
}

inline std::string to_string(const Op& op) {
    std::string s;
    s.reserve(kOpLen);
    for (Action action : op.actions) s.push_back(action_char(action));
    return s;
}

// RE-EXPORT the canonical op5 pool as MacroOps::Op values. The op5 Action enum
// has the same integer values as ::Action (FW=0, CR=1, CCR=2, W=3), so the
// conversion is a value-preserving static_cast; the order is the canonical NMS
// order (WWWWW at 0, FFFFF at 128). Single source of truth: op5_pool.h.
inline std::vector<Op> build_pool() {
    std::vector<Op> selected;
    selected.reserve(kNumOps);
    for (const ::DPFork::Op5::Op& src : ::DPFork::Op5::pool()) {
        Op op;
        for (std::size_t i = 0; i < static_cast<std::size_t>(kOpLen); ++i) {
            op.actions[i] = static_cast<Action>(static_cast<int>(src[i]));
        }
        selected.push_back(op);
    }
    return selected;
}

inline const std::vector<Op>& pool() {
    static const std::vector<Op> ops = build_pool();
    return ops;
}

inline int forward_cell(const SharedEnvironment& env, int cell, int orientation) {
    const int col = cell % env.cols;
    int next = -1;
    switch (orientation & 3) {
        case 0:
            if (col == env.cols - 1) return -1;
            next = cell + 1;
            break;
        case 1:
            next = cell + env.cols;
            break;
        case 2:
            if (col == 0) return -1;
            next = cell - 1;
            break;
        default:
            next = cell - env.cols;
            break;
    }
    if (next < 0 || next >= static_cast<int>(env.map.size())) return -1;
    return env.map[static_cast<std::size_t>(next)] == 0 ? next : -1;
}

inline ApplyResult apply(const SharedEnvironment& env,
                         int start_cell,
                         int start_orientation,
                         const Op& op) {
    ApplyResult result;
    if (start_cell < 0 || start_cell >= static_cast<int>(env.map.size()) ||
        env.map[static_cast<std::size_t>(start_cell)] != 0) {
        return result;
    }
    int cell = start_cell;
    int orientation = start_orientation & 3;
    result.poses.reserve(kOpLen + 1);
    result.poses.push_back({cell, orientation});
    for (Action action : op.actions) {
        if (action == Action::FW) {
            cell = forward_cell(env, cell, orientation);
            if (cell < 0) {
                result.ok = false;
                return result;
            }
        } else if (action == Action::CR) {
            orientation = (orientation + 1) & 3;
        } else if (action == Action::CCR) {
            orientation = (orientation + 3) & 3;
        }
        result.poses.push_back({cell, orientation});
    }
    result.ok = true;
    return result;
}

class OperationTable {
public:
    OperationTable() = default;

    OperationTable(const SharedEnvironment& env, const std::vector<Op>& ops)
        : rows_(env.rows),
          cols_(env.cols),
          cells_(static_cast<int>(env.map.size())),
          ops_(static_cast<int>(ops.size())) {
        entries_.reserve(static_cast<std::size_t>(cells_) * 4u *
                         static_cast<std::size_t>(ops_));
        for (int cell = 0; cell < cells_; ++cell)
            for (int orientation = 0; orientation < 4; ++orientation)
                for (const Op& op : ops)
                    entries_.push_back(apply(env, cell, orientation, op));
    }

    ApplyResult lookup(int cell, int orientation, int op_index) const {
        if (cell < 0 || cell >= cells_ || op_index < 0 || op_index >= ops_) {
            return {};
        }
        const std::size_t idx =
            ((static_cast<std::size_t>(cell) * 4u +
              static_cast<std::size_t>(orientation & 3)) *
             static_cast<std::size_t>(ops_)) +
            static_cast<std::size_t>(op_index);
        return entries_[idx];
    }

private:
    int rows_ = 0;
    int cols_ = 0;
    int cells_ = 0;
    int ops_ = 0;
    std::vector<ApplyResult> entries_;
};

inline OperationTable build_table(const SharedEnvironment& env,
                                  const std::vector<Op>& ops) {
    return OperationTable(env, ops);
}

inline RamEstimate estimate_table_ram(std::uint64_t cells) {
    const std::uint64_t slots =
        cells * 4ULL * static_cast<std::uint64_t>(kNumOps) *
        static_cast<std::uint64_t>(kOpLen);
    return {slots * 4ULL, slots * 8ULL};
}

}  // namespace DPFork::MacroOps
