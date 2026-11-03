#pragma once

// [FLOWSUM] per-edge direction-flow ledger (docs/ROOT_IMPROVEMENT_PLAN.md §3 M2).
// Gated by LORR_FLOWSUM=on, default OFF. Records executed cell-to-cell moves
// and reports counterflow_total = sum_e min(f_ab, f_ba).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <ostream>
#include <sstream>
#include <unordered_map>
#include <vector>

namespace DPFork::FlowSum {

struct EdgeFlow {
    int a = -1;
    int b = -1;
    int ab = 0;
    int ba = 0;

    int total() const { return ab + ba; }
    int counterflow() const { return std::min(ab, ba); }
};

struct Summary {
    int edges_hot = 0;
    long long counterflow_total = 0;
    std::vector<EdgeFlow> top;
};

struct State {
    int rows = 0;
    int cols = 0;
    std::unordered_map<std::uint64_t, EdgeFlow> edges;
};

inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_FLOWSUM");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline State& state() {
    static State s;
    return s;
}

inline void reset_for_test() { state() = State(); }

inline void configure(int rows, int cols) {
    if (!enabled()) return;
    state().rows = rows;
    state().cols = cols;
}

inline bool adjacent(int from, int to) {
    if (from < 0 || to < 0 || from == to) return false;
    const int cols = state().cols;
    if (cols <= 0) return true;
    const int fr = from / cols;
    const int fc = from % cols;
    const int tr = to / cols;
    const int tc = to % cols;
    return std::abs(fr - tr) + std::abs(fc - tc) == 1;
}

inline std::uint64_t edge_key(int a, int b) {
    const std::uint32_t lo = static_cast<std::uint32_t>(std::min(a, b));
    const std::uint32_t hi = static_cast<std::uint32_t>(std::max(a, b));
    return (static_cast<std::uint64_t>(lo) << 32) | hi;
}

inline void add_move(int from, int to) {
    if (!enabled() || !adjacent(from, to)) return;
    const int a = std::min(from, to);
    const int b = std::max(from, to);
    EdgeFlow& flow = state().edges[edge_key(a, b)];
    if (flow.a < 0) {
        flow.a = a;
        flow.b = b;
    }
    if (from == a && to == b) {
        ++flow.ab;
    } else {
        ++flow.ba;
    }
}

inline Summary summarize(std::size_t top_k = 5) {
    Summary s;
    for (const auto& item : state().edges) {
        const EdgeFlow& edge = item.second;
        if (edge.total() <= 0) continue;
        ++s.edges_hot;
        s.counterflow_total += edge.counterflow();
        s.top.push_back(edge);
    }
    std::sort(s.top.begin(), s.top.end(), [](const EdgeFlow& lhs,
                                             const EdgeFlow& rhs) {
        if (lhs.counterflow() != rhs.counterflow())
            return lhs.counterflow() > rhs.counterflow();
        if (lhs.total() != rhs.total()) return lhs.total() > rhs.total();
        if (lhs.a != rhs.a) return lhs.a < rhs.a;
        return lhs.b < rhs.b;
    });
    if (s.top.size() > top_k) s.top.resize(top_k);
    return s;
}

inline void emit(std::ostream& out, std::size_t top_k = 5) {
    const Summary s = summarize(top_k);
    out << "[FLOWSUM] edges_hot=" << s.edges_hot
        << " counterflow_total=" << s.counterflow_total
        << " top:[";
    for (std::size_t i = 0; i < s.top.size(); ++i) {
        if (i > 0) out << ",";
        const EdgeFlow& e = s.top[i];
        out << "(" << e.a << "," << e.b << "," << e.ab << "," << e.ba << ")";
    }
    out << "]\n";
}

// LORR_FLOWSUM_TOPK: widen the emitted top list (OF-1 field synthesis needs
// the full edge set -- maze measured edges_hot=800 vs the diagnostic top-5).
// Unset/garbage/nonpositive falls back to the shipped default so existing
// logs are byte-identical without the env. Uncached: emission is once per
// run (Simulator end + at-exit), never hot.
inline std::size_t top_k_from(const char* p) {
    if (p == nullptr) return 5;
    const long v = std::atol(p);
    return v > 0 ? static_cast<std::size_t>(v) : 5;
}

inline std::size_t env_top_k() {
    return top_k_from(std::getenv("LORR_FLOWSUM_TOPK"));
}

// No-top_k overload keeps the framework call site (Simulator.cpp) untouched
// while routing it through the env; passing an explicit top_k still wins.
inline void emit_if_nonempty(std::ostream& out) {
    if (state().edges.empty()) return;
    emit(out, env_top_k());
}

inline void emit_if_nonempty(std::ostream& out, std::size_t top_k) {
    if (state().edges.empty()) return;
    emit(out, top_k);
}

struct DumpAtExit {
    ~DumpAtExit() {
        if (!enabled()) return;
        emit_if_nonempty(std::cerr);
    }
};

inline DumpAtExit& dump_at_exit() {
    static DumpAtExit d;
    return d;
}

inline void touch() {
    if (enabled()) (void)dump_at_exit();
}

}  // namespace DPFork::FlowSum
