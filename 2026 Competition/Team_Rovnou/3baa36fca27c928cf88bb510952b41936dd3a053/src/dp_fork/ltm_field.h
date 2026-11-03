#pragma once
// ============================================================================
// src/dp_fork/ltm_field.h -- Lightweight Traffic Map (LTM).
//
// A DYNAMIC directed edge-weight map learned ONLINE from executed agent moves,
// used to bias the guide-path A* (search.cpp) away from congested directed
// edges. This is the FW-free dynamic successor to the STATIC lane_field:
//   * Frank-Wolfe / SUO precompute a STATIC guide map (dozens of seconds of
//     offline optimisation) that only helps the FIRST solution and then
//     plateaus (arXiv 2603.07891, Shen/Zhang/Chen/Harabor, Monash 2026).
//   * LTM instead accumulates traffic from the planner's OWN committed moves,
//     decays it each episode, and normalises raw counts into [0, pmax]. No
//     Frank-Wolfe, no offline phase.
//
// Engineering note (the LORR-scale adaptation): the paper recomputes a
// shortest-path heuristic on the reweighted graph after each update. At
// warehouse scale (70k cells x 15k goals) that is the SealedCellHeuristic
// 4.3GB / per-goal-Dijkstra trap. Instead, penalty() is an O(1) lookup ADDED to
// the guide-path A* g-cost (search.cpp:150, the same plug point as the static
// lane weight) -- no per-update Dijkstra. The directed bias still reroutes the
// guide path; it is just applied at the A* edge instead of a full reweight.
//
// Header-only, std-only, dependency-free, unit-testable. Singleton accessed via
// instance(); gated by LORR_LTM (three-state, default OFF -- the eval box sets
// no env). Directions use the same get_d() encoding as lane_field (0..3).
// ============================================================================

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace DPFork {

class LtmField {
   public:
    static LtmField& instance() {
        static LtmField f;
        return f;
    }

    // Three-state gate (mirrors LaneField): LORR_LTM=on|1 enables, default OFF.
    static bool enabled() {
        static const bool v = [] {
            const char* p = std::getenv("LORR_LTM");
            return p != nullptr &&
                   (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
        }();
        return v;
    }
    // Upper penalty bound (paper [0,10]); LORR_LTM_PMAX overrides.
    static int pmax() {
        static const int v = [] {
            const char* p = std::getenv("LORR_LTM_PMAX");
            const int x = p ? std::atoi(p) : 10;
            return x > 0 ? x : 10;
        }();
        return v;
    }
    // Per-episode multiplicative decay so stale congestion fades; in (0,1].
    // LORR_LTM_DECAY overrides (default 0.9).
    static double decay_factor() {
        static const double v = [] {
            const char* p = std::getenv("LORR_LTM_DECAY");
            const double x = p ? std::atof(p) : 0.9;
            return (x > 0.0 && x <= 1.0) ? x : 0.9;
        }();
        return v;
    }

    void init(int cells) {
        cells_ = cells;
        const std::size_t n = static_cast<std::size_t>(cells) * 4;
        raw_.assign(n, 0.0);
        w_.assign(n, 0);
        built_ = true;
    }
    bool built() const { return built_; }

    // Record one committed directed move (cell -> neighbour in direction dir).
    void record_move(int cell, int dir) {
        if (cell < 0 || cell >= cells_ || dir < 0 || dir >= 4) return;
        raw_[idx(cell, dir)] += 1.0;
        ++recorded_;
    }

    // A wait off-goal propagates vertex congestion to all outgoing edges; a
    // wait AT GOAL is ignored so goal cells are never penalised (paper: prevent
    // goal locations being penalised by agents waiting for others to finish --
    // critical in large-makespan instances).
    void record_wait(int cell, bool at_goal) {
        if (at_goal || cell < 0 || cell >= cells_) return;
        for (int d = 0; d < 4; ++d) raw_[idx(cell, d)] += 1.0;
        ++recorded_;
    }

    // ---- Observability (#1 rule: prove the knob ENGAGED, not just task delta).
    long long recorded() const { return recorded_; }
    int max_penalty() const {
        int m = 0;
        for (int x : w_) m = std::max(m, x);
        return m;
    }
    int nonzero_penalties() const {
        int c = 0;
        for (int x : w_)
            if (x > 0) ++c;
        return c;
    }

    // Decay (fade stale traffic) then renormalise raw -> [0, pmax]. Called once
    // per planning episode after the committed moves are recorded.
    void step() {
        const double df = decay_factor();
        double mx = 0.0;
        for (double& r : raw_) {
            r *= df;
            if (r > mx) mx = r;
        }
        const int pm = pmax();
        if (mx <= 1e-9) {
            std::fill(w_.begin(), w_.end(), 0);
            return;
        }
        for (std::size_t i = 0; i < raw_.size(); ++i)
            w_[i] = static_cast<int>(pm * raw_[i] / mx + 0.5);
    }

    // O(1) directed penalty for the guide-path A* (same unit as a grid move).
    int penalty(int cell, int dir) const {
        if (cell < 0 || cell >= cells_ || dir < 0 || dir >= 4) return 0;
        return w_[idx(cell, dir)];
    }

   private:
    std::size_t idx(int cell, int dir) const {
        return static_cast<std::size_t>(cell) * 4 + static_cast<std::size_t>(dir);
    }

    int cells_ = 0;
    bool built_ = false;
    long long recorded_ = 0;   // total committed move/wait records (engagement)
    std::vector<double> raw_;  // accumulated, decayed traffic counts
    std::vector<int> w_;       // normalised directed penalties in [0, pmax]
};

}  // namespace DPFork
