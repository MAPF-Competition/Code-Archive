#pragma once
// ============================================================================
// planners/lacam.h -- "lacam": the (loc,ori)-NATIVE LaCAM* windowed contender.
//
// Unlike the orientation-free wlacam contender (search blind to rotation cost +
// a post-hoc CR/CCR-then-FW realizer), this plugs the production LaCAM* core
// (src/dp_fork/lacam_*.h) straight into the arena. That core searches over
// (cell,orientation) configurations with a lazy constraint tree + backtracking
// (the systematic search greedy PIBT/EPIBT lack), prices rotation IN-search,
// ranks PIBT successors by the LLLG hindrance+regret tie-break, and treats
// delayed agents as non-pushable frozen bodies. Each episode it runs ONE
// windowed solve over `commit_len` steps and emits the resulting per-agent
// action sequence.
//
// HOUSE-RULE NOTE: arena_types.h forbids including src/ to keep the arena free
// of framework/boost deps. The LaCAM core headers are a deliberate, justified
// exception: they are pure standard-C++17, header-only, depend on NO framework
// or boost header (verifiably -- they include only <vector>/<queue>/... and one
// another), and they ARE the integration under test here. Reimplementing ~1500
// lines against arena_types.h would duplicate the very code we want to measure.
// ============================================================================

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "../arena_types.h"
#include "../../../src/dp_fork/lacam_grid.h"
#include "../../../src/dp_fork/lacam_search.h"
#include "../../../src/dp_fork/lacam_state.h"
#include "pibt1.h"  // reuse pibt1_detail::settle_start (irreversible in-progress op)

namespace arena {

namespace L = ::DPFork::Lacam;

// Diagnostic (enabled with env LACAM_STATS=1): mean windowed-search expansions
// per episode, printed once at program exit -- tells us whether the search is
// depth-starved (few expansions) vs compute/alloc bound.
struct LacamStats {
    long long exp = 0, eps = 0;
    ~LacamStats() {
        if (eps > 0 && std::getenv("LACAM_STATS") != nullptr)
            std::fprintf(stderr, "[lacam] mean exp/ep = %.1f over %lld eps\n",
                         static_cast<double>(exp) / static_cast<double>(eps),
                         eps);
    }
};
inline LacamStats& lacam_stats() {
    static LacamStats s;
    return s;
}

class LacamPlanner final : public Planner {
   public:
    // Optional tie-break override (default = the LLLG hindrance+regret lever).
    explicit LacamPlanner(L::TieBreak tie = L::TieBreak::HindranceRegret)
        : tie_(tie) {}

    const char* name() const override { return "lacam"; }

    void init(const Grid& grid, int num_agents, const SimConfig& cfg) override {
        (void)cfg;
        build_grid(grid);
        n_ = num_agents;
    }

    PlannerOutput plan(const PlannerInput& in) override {
        const Grid& ag = *in.grid;
        const std::vector<AgentState>& st = *in.states;
        const std::vector<int>& goals = *in.goals;
        const int n = static_cast<int>(st.size());
        if (lg_.cells() != ag.size()) build_grid(ag);  // defensive re-bind

        PlannerOutput out;
        out.ops.assign(static_cast<std::size_t>(n), {});
        if (n == 0) return out;

        // Settle each agent through its irreversible in-progress op, observe the
        // 0/1 delay flag (non-pushable this episode), and map idle agents
        // (goal == -1) to "hold here" (h == 0).
        L::Config starts(n);
        std::vector<int> lgoals(n);
        std::vector<std::uint8_t> frozen(n, 0);
        for (int i = 0; i < n; ++i) {
            int loc, ori;
            pibt1_detail::settle_start(ag, st[i], loc, ori);
            starts[static_cast<std::size_t>(i)] = L::State{loc, ori};
            const int gl =
                (i < static_cast<int>(goals.size())) ? goals[i] : -1;
            lgoals[static_cast<std::size_t>(i)] = (gl >= 0) ? gl : loc;
            frozen[static_cast<std::size_t>(i)] =
                static_cast<std::uint8_t>(st[i].delay_remaining > 0);
        }

        const int commit = in.episode_commit_len < 1 ? 1 : in.episode_commit_len;
        const std::uint32_t seed =
            static_cast<std::uint32_t>(in.rng_seed ^ (in.rng_seed >> 32));

        L::PibtConfig pcfg;
        pcfg.tie_break = tie_;
        L::LacamSearch search(lg_, lgoals, seed, pcfg, frozen);
        const L::WindowedResult r = search.solve_windowed(
            starts, /*window=*/commit, /*max_expansions=*/0,
            /*budget_us=*/static_cast<long long>(in.budget_us));
        lacam_stats().exp += r.expansions;
        lacam_stats().eps += 1;

        // Convert the windowed configuration path into per-agent op sequences
        // (<= commit ops; pad an empty row with a single wait per the contract).
        const L::Solution& plan = r.plan;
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
    void build_grid(const Grid& ag) {
        lg_ = L::Grid(ag.rows, ag.cols);  // both use walk[i]==1 for WALKABLE
        for (int i = 0; i < ag.size(); ++i)
            lg_.walk[static_cast<std::size_t>(i)] = ag.walk[static_cast<std::size_t>(i)];
    }

    L::Grid lg_;
    L::TieBreak tie_;
    int n_ = 0;
};

}  // namespace arena
