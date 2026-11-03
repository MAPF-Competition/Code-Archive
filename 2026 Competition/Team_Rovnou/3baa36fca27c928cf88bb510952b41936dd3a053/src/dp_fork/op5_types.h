#pragma once
// F1 --- shared value types for the OP5 five-slot operation engine.
//
// THE ORDER (owner): abolish 1-step generation. Every committed action must
// head a 5-slot operation whose whole 5-slot outcome was scored and survived
// joint selection. The evaluation horizon is ALWAYS kOpLen == 5 slots. These
// are the value types every later F-node (F2 reservation, F3 joint assignment,
// F4 SA, F5 commit) codes against.
//
// FRAMEWORK-LIGHT BY DESIGN. This header pulls in NO SharedEnvironment and NO
// boost: the engine and its unit tests use an injected GridView {rows, cols,
// walls} and an injected heuristic `int h(robot, cell)` (dependency injection,
// like epibt_core.h's h_of). That keeps every fixture tiny and fast -- the F3
// corridor probe is a 4-agent one-cell-corridor unit test, not a full env.
//
// ACTION VALUES MATCH THE FRAMEWORK. DPFork::Op5::Action has the SAME integer
// values as the framework enum ::Action (inc/common.h:48 -- FW=0, CR=1, CCR=2,
// W=3), so the Commit node (F5) turns an Op into a committable
// std::vector<::Action> with a value-preserving static_cast. That conversion is
// the swap contract's job (planner.cpp), never the engine core's -- the core
// stays framework-free. A local enum (not ::Action) is used deliberately so
// this header needs no framework include; F5 owns the one-line bridge and the
// static_assert that pins the value mapping.
//
// Determinism (L11 / plan §6): integer-only ordering keys, no rand, no float.

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace DPFork::Op5 {

// Oriented action vocabulary. Reference chars (operations.cpp): F=FW (forward),
// R=CR (rotate clockwise), C=CCR (rotate counter-clockwise), W=W (wait).
// Integer values MUST equal ::Action (inc/common.h) for the F5 static_cast.
enum Action : int { FW = 0, CR = 1, CCR = 2, W = 3 };

// The evaluation horizon is ALWAYS 5 slots (the mandate lives here).
constexpr int kOpLen = 5;

// A five-slot operation: the atom the mandate binds. The reserved default is
// WWWWW (op index 0 in the canonical pool).
using Op = std::array<Action, kOpLen>;

// A stable index into the canonical 129-op pool (op5_pool.h). Order is
// load-bearing -- the ranking key is dist*50 - opid -- so OpId is a pool index,
// never a hash.
using OpId = int;

// F/R/C/W chars, matching the reference operator<< (operations.cpp:196-211).
inline char to_char(Action a) {
    switch (a) {
        case FW: return 'F';
        case CR: return 'R';
        case CCR: return 'C';
        case W: return 'W';
    }
    return '?';
}

// Inverse of to_char. Any non-F/R/C char holds (W), matching operator>>.
inline Action from_char(char c) {
    switch (c) {
        case 'F': return FW;
        case 'R': return CR;
        case 'C': return CCR;
        default: return W;
    }
}

inline std::string to_string(const Op& op) {
    std::string s;
    s.reserve(kOpLen);
    for (Action a : op) s.push_back(to_char(a));
    return s;
}

// Parse a <= kOpLen char op string; missing/short slots hold (W).
inline Op op_from_string(const std::string& s) {
    Op op{W, W, W, W, W};
    const int n = static_cast<int>(s.size());
    for (int i = 0; i < kOpLen && i < n; ++i) op[i] = from_char(s[static_cast<std::size_t>(i)]);
    return op;
}

// The reserved all-wait op (pool index 0).
inline Op wait_op() { return Op{W, W, W, W, W}; }

// Minimal injected grid view -- NOT SharedEnvironment. walls[c] != 0 == blocked
// (repo convention: env.map[c] != 0 is an obstacle). A null `walls` means "no
// obstacles, bounds only" (handy for open-grid fixtures).
struct GridView {
    int rows = 0;
    int cols = 0;
    const std::vector<int>* walls = nullptr;

    int cells() const { return rows * cols; }
    bool in_bounds(int cell) const { return cell >= 0 && cell < cells(); }
    bool blocked(int cell) const {
        if (!in_bounds(cell)) return true;
        return walls && (*walls)[static_cast<std::size_t>(cell)] != 0;
    }
    bool is_free(int cell) const { return in_bounds(cell) && !blocked(cell); }
};

// Heading convention (LoRR, identical in ours and the reference):
// 0:E 1:S 2:W 3:N. Returns the forward cell from `cell` facing `ori`, or -1 if
// the step leaves the grid or lands on a wall (matches macro_ops.h forward_cell
// and the reference sim_op).
inline int forward_cell(const GridView& g, int cell, int ori) {
    const int col = cell % g.cols;
    int next;
    switch (ori & 3) {
        case 0:  // East
            if (col == g.cols - 1) return -1;
            next = cell + 1;
            break;
        case 1:  // South
            next = cell + g.cols;
            break;
        case 2:  // West
            if (col == 0) return -1;
            next = cell - 1;
            break;
        default:  // North
            next = cell - g.cols;
            break;
    }
    if (next < 0 || next >= g.cells()) return -1;
    return (g.walls && (*g.walls)[static_cast<std::size_t>(next)] != 0) ? -1 : next;
}

// Injected distance-to-goal heuristic: the estimated remaining distance for
// `robot` if it were at `cell` (dependency injection). The production currency
// is get_gp_h (guide-path distance); tests pass a tiny fixture distance. Integer
// only: no float ever enters an ordering key.
using Heuristic = std::function<int(int robot, int cell)>;

}  // namespace DPFork::Op5
