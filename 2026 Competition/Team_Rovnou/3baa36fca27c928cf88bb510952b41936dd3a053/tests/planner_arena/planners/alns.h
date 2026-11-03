#pragma once
// ============================================================================
// planners/alns.h -- "alns": the ANYTIME windowed-LNS contender. The one thing
// every one-shot arena planner (pibt1, epibt, basic lacam) lacks: it spends the
// budget DESTROYING + REPAIRING a congested neighbourhood, keeping the best
// windowed plan -- so at higher budgets it keeps improving where a one-shot
// planner (epibt: ~3-32us/ep regardless of a 5000us budget) gains nothing.
//
// Wraps the framework-independent src/dp_fork/lacam_lns.h. See lacam.h for the
// arena house-rule note on including the pure-std-C++17 core headers.
// ============================================================================

#include <chrono>
#include <cstdint>
#include <vector>

#include "../arena_types.h"
#include "../../../src/dp_fork/lacam_grid.h"
#include "../../../src/dp_fork/lacam_lns.h"
#include "../../../src/dp_fork/lacam_state.h"
#include "pibt1.h"  // pibt1_detail::settle_start

namespace arena {

namespace L = ::DPFork::Lacam;

class AlnsPlanner final : public Planner {
   public:
    const char* name() const override { return "alns"; }

    void init(const Grid& grid, int num_agents, const SimConfig& cfg) override {
        (void)cfg;
        build_grid(grid);
        n_ = num_agents;
    }

    PlannerOutput plan(const PlannerInput& in) override {
        const auto t0 = std::chrono::steady_clock::now();
        const Grid& ag = *in.grid;
        const std::vector<AgentState>& st = *in.states;
        const std::vector<int>& goals = *in.goals;
        const int n = static_cast<int>(st.size());
        if (lg_.cells() != ag.size()) build_grid(ag);

        PlannerOutput out;
        out.ops.assign(static_cast<std::size_t>(n), {});
        if (n == 0) return out;

        L::Config starts(n);
        std::vector<int> lgoals(n);
        std::vector<std::uint8_t> frozen(n, 0);
        for (int i = 0; i < n; ++i) {
            int loc, ori;
            pibt1_detail::settle_start(ag, st[i], loc, ori);
            starts[static_cast<std::size_t>(i)] = L::State{loc, ori};
            const int gl = (i < static_cast<int>(goals.size())) ? goals[i] : -1;
            lgoals[static_cast<std::size_t>(i)] = (gl >= 0) ? gl : loc;
            frozen[static_cast<std::size_t>(i)] =
                static_cast<std::uint8_t>(st[i].delay_remaining > 0);
        }

        const int commit = in.episode_commit_len < 1 ? 1 : in.episode_commit_len;
        // Plan a window >= commit so the LNS has room to improve; commit the
        // first `commit` actions.
        const int window = commit < 8 ? 8 : commit;
        const std::uint32_t seed =
            static_cast<std::uint32_t>(in.rng_seed ^ (in.rng_seed >> 32));

        L::LnsConfig cfg;
        cfg.neighbor_size = 8;
        L::WindowedLns lns(lg_, lgoals, lg_.make_self_heuristic(), frozen, seed,
                           cfg);
        L::Plan init = lns.init_plan(starts, window);
        const long long used = elapsed_us(t0);
        const long long remain = static_cast<long long>(in.budget_us) - used;
        L::Plan plan;
        if (remain > 0) {
            L::LnsResult r = lns.improve(std::move(init), window, remain);
            plan = std::move(r.plan);
        } else {
            plan = std::move(init);
        }

        for (int i = 0; i < n; ++i) {
            std::vector<Action>& row = out.ops[static_cast<std::size_t>(i)];
            for (int t = 1; t < static_cast<int>(plan.size()) &&
                            static_cast<int>(row.size()) < commit;
                 ++t) {
                const L::Action a = L::action_of(plan[t - 1][i], plan[t][i]);
                row.push_back(static_cast<Action>(static_cast<int>(a)));
            }
            if (row.empty()) row.push_back(W);
        }
        return out;
    }

   private:
    static long long elapsed_us(const std::chrono::steady_clock::time_point& t0) {
        return std::chrono::duration_cast<std::chrono::microseconds>(
                   std::chrono::steady_clock::now() - t0)
            .count();
    }
    void build_grid(const Grid& ag) {
        lg_ = L::Grid(ag.rows, ag.cols);
        for (int i = 0; i < ag.size(); ++i)
            lg_.walk[static_cast<std::size_t>(i)] =
                ag.walk[static_cast<std::size_t>(i)];
    }

    L::Grid lg_;
    int n_ = 0;
};

}  // namespace arena
