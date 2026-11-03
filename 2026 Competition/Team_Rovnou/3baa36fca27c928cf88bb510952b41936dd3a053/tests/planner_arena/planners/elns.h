#pragma once
// ============================================================================
// planners/elns.h -- "elns": EPIBT-init + anytime LNS = the WINNERS' exact
// architecture (a strong one-shot init refined by a budget-spending
// destroy-repair loop, cf. NMS-Solution2/RAPID = LaCAM2-init + parallel-LNS).
//
// alns showed the LNS improves with budget but its PIBT-rollout init is too
// weak to catch epibt. elns instead seeds the LNS with EPIBT's strong MAO plan
// (rolled forward into a windowed configuration sequence), then spends the rest
// of the budget improving it -- so it should MATCH epibt at tight budgets and
// OVERTAKE it as the budget grows (where one-shot epibt gains nothing).
// ============================================================================

#include <chrono>
#include <cstdint>
#include <vector>

#include "../arena_types.h"
#include "../../../src/dp_fork/lacam_grid.h"
#include "../../../src/dp_fork/lacam_lns.h"
#include "../../../src/dp_fork/lacam_state.h"
#include "epibt.h"
#include "pibt1.h"  // pibt1_detail::settle_start

namespace arena {

namespace L = ::DPFork::Lacam;

class ElnsPlanner final : public Planner {
   public:
    const char* name() const override { return "elns"; }

    void init(const Grid& grid, int num_agents, const SimConfig& cfg) override {
        epibt_.init(grid, num_agents, cfg);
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

        const int commit = in.episode_commit_len < 1 ? 1 : in.episode_commit_len;
        const int window = commit < 8 ? 8 : commit;

        // 1. STRONG INIT: ask EPIBT for a window-long plan (one-shot, ~us).
        PlannerInput in2 = in;
        in2.episode_commit_len = window;
        const PlannerOutput eo = epibt_.plan(in2);

        // 2. roll EPIBT's ops forward into a windowed (loc,ori) configuration
        //    sequence from the settled starts.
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
        L::Plan init = roll_ops(starts, eo.ops, window);

        // 3. LNS-improve the EPIBT init with the remaining budget.
        const std::uint32_t seed =
            static_cast<std::uint32_t>(in.rng_seed ^ (in.rng_seed >> 32));
        L::LnsConfig cfg;
        cfg.neighbor_size = 8;
        L::WindowedLns lns(lg_, lgoals, lg_.make_self_heuristic(), frozen, seed,
                           cfg);
        const long long remain = static_cast<long long>(in.budget_us) - elapsed_us(t0);
        L::Plan plan = (remain > 0)
                           ? lns.improve(std::move(init), window, remain).plan
                           : std::move(init);

        // 4. emit commit_len actions.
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
    L::State apply(const L::State& s, Action a) const {
        switch (a) {
            case FW: {
                const int nl = lg_.forward_cell(s.loc, s.ori);
                return nl >= 0 ? L::State{nl, s.ori} : s;
            }
            case CR:
                return L::State{s.loc, L::rotate_cw(s.ori)};
            case CCR:
                return L::State{s.loc, L::rotate_ccw(s.ori)};
            default:
                return s;  // W / NA
        }
    }
    L::Plan roll_ops(const L::Config& starts,
                     const std::vector<std::vector<Action>>& ops,
                     int window) const {
        L::Plan plan;
        plan.reserve(window + 1);
        plan.push_back(starts);
        L::Config cur = starts;
        for (int t = 0; t < window; ++t) {
            L::Config nxt = cur;
            for (int i = 0; i < n_; ++i) {
                const auto& row = ops[static_cast<std::size_t>(i)];
                const Action a = (t < static_cast<int>(row.size()))
                                     ? row[static_cast<std::size_t>(t)]
                                     : W;
                nxt[static_cast<std::size_t>(i)] =
                    apply(cur[static_cast<std::size_t>(i)], a);
            }
            plan.push_back(nxt);
            cur = nxt;
        }
        return plan;
    }

    EPIBT3 epibt_;
    L::Grid lg_;
    int n_ = 0;
};

}  // namespace arena
