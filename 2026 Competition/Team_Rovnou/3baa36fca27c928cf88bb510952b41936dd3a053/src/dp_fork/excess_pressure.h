#pragma once
// ============================================================================
// EXCESS-PRESSURE FIELD (LORR_TRAFFIC redesign — review C0/C1 root-cause fix).
//
// The first traffic signal used RAW PLANNED OCCUPANCY (Congestion::counter():
// begin_episode seeds every agent's CURRENT cell + add() over a K-step rollout).
// That is "how many agents plan to pass through cell v" — which on a warehouse
// lane / corridor is NORMAL high-throughput FLOW, not congestion. Feeding it to
// the scheduler cost (unbounded WS*level) and the executor STOP threshold froze
// the fleet to 0 tasks (measured 2026-06-29: fulfill baseline 1011 -> 0; the
// movement viz showed a self-reinforcing livelock). See
// memory project_unified_traffic_signal_refuted.
//
// This field measures ACTUAL congestion instead: the executor calls observe()
// when an agent is genuinely blocked (a wait / failed GO at a cell), and decay()
// once per tick (EMA). A busy lane that actually FLOWS accrues ~no pressure;
// only cells where agents really pile up do. There is no current-cell seed and
// no planned count, so the two failure modes that froze the fleet cannot occur.
//
// Consumers (all gated by TrafficSignal::enabled(), the LORR_TRAFFIC master):
//   * scheduler (C1): a BOUNDED soft penalty sched_penalty(excess) =
//     min(SMAX, lambda * log1p(excess)) added to the assignment cost — clamped
//     so it can NEVER dominate the get_h distance (the freeze cause).
//   * executor (C2): excess feeds the conflict-winner PRIORITY only; it is
//     never a hard STOP condition (a safe move always GOes).
//
// Params (value knobs, read once per process; not banner-verified, like
// LORR_CONG_W): LORR_TRAFFIC_WS = lambda in hundredths (15 -> 0.15);
// LORR_TRAFFIC_SMAX = penalty clamp (default 8); LORR_TRAFFIC_BASE = free-flow
// baseline subtracted before the penalty (default 0); LORR_TRAFFIC_DECAY = EMA
// keep factor per tick (default 0.9).
//
// Determinism (R5): pure double arithmetic over a fixed op sequence — no RNG, no
// clock. Header-only, std-only, unit-tested standalone (excess_pressure_test).
// ============================================================================

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>

namespace DPFork {
namespace ExcessPressure {

// Per-cell EMA of observed congestion. Dense doubles; O(n) decay per tick.
class Field {
 public:
    void begin(int num_cells) {
        if (num_cells < 0) num_cells = 0;
        p_.assign(static_cast<std::size_t>(num_cells), 0.0);
    }

    // EMA decay: every cell *= keep (clamped to [0,1] so pressure never grows
    // here and a bad param can only forget faster, never blow up).
    void decay(double keep) {
        if (keep < 0.0) keep = 0.0;
        if (keep > 1.0) keep = 1.0;
        for (double& x : p_) x *= keep;
    }

    // Record one congestion event (a wait / failed GO) of magnitude `amount`
    // at `cell`. Non-positive amounts and out-of-range cells are ignored.
    void observe(int cell, double amount) {
        if (cell < 0 || static_cast<std::size_t>(cell) >= p_.size()) return;
        if (amount <= 0.0) return;
        p_[static_cast<std::size_t>(cell)] += amount;
    }

    double pressure(int cell) const {
        if (cell < 0 || static_cast<std::size_t>(cell) >= p_.size()) return 0.0;
        return p_[static_cast<std::size_t>(cell)];
    }

    // Excess over the free-flow baseline, clamped non-negative.
    double excess(int cell, double baseline) const {
        const double e = pressure(cell) - baseline;
        return e > 0.0 ? e : 0.0;
    }

    int size() const { return static_cast<int>(p_.size()); }

 private:
    std::vector<double> p_;
};

// One process-wide field, the EPIBT::core() pattern — the executor populates it
// and the scheduler reads it (one shared snapshot).
inline Field& field() {
    static Field f;
    return f;
}

// lambda: LORR_TRAFFIC_WS interpreted as hundredths (WS=15 -> 0.15). 0 = off.
inline double sched_lambda() {
    static const double v = [] {
        const char* p = std::getenv("LORR_TRAFFIC_WS");
        if (p == nullptr) return 0.0;
        const long w = std::strtol(p, nullptr, 10);
        return w > 0 ? w / 100.0 : 0.0;
    }();
    return v;
}

// SMAX: the penalty clamp (default 8 — the review's bounded range 5..15).
inline double sched_max() {
    static const double v = [] {
        const char* p = std::getenv("LORR_TRAFFIC_SMAX");
        return p != nullptr ? std::strtod(p, nullptr) : 8.0;
    }();
    return v;
}

// Free-flow baseline subtracted before the penalty (default 0).
inline double baseline() {
    static const double v = [] {
        const char* p = std::getenv("LORR_TRAFFIC_BASE");
        return p != nullptr ? std::strtod(p, nullptr) : 0.0;
    }();
    return v;
}

// EMA keep factor per tick (default 0.9 -> ~10-tick memory).
inline double decay_keep() {
    static const double v = [] {
        const char* p = std::getenv("LORR_TRAFFIC_DECAY");
        return p != nullptr ? std::strtod(p, nullptr) : 0.9;
    }();
    return v;
}

// BOUNDED scheduler penalty: min(SMAX, lambda * log1p(excess)). The clamp is the
// whole point — the penalty is a gentle nudge that can never dominate get_h.
inline double sched_penalty(double excess) {
    if (excess <= 0.0) return 0.0;
    const double pen = sched_lambda() * std::log1p(excess);
    const double mx = sched_max();
    return pen > mx ? mx : pen;
}

}  // namespace ExcessPressure
}  // namespace DPFork
