#pragma once
// Iterative PIBT one-step solver (fast layer kernel).
//
// Classic PIBT (priority inheritance with backtracking) with two rovnou
// constitution rules baked in:
//   * NO RECURSION — the push chain is an explicit frame stack, so the
//     causalPIBT stack-overflow class (worker threads died at ~2400-frame
//     chains on orz-3600) cannot exist here.
//   * WORK BOUND — total candidate evaluations per root call are capped by
//     Config::pibt_work_limit (NMS-2024 measured mechanism); on exhaustion the
//     chain fails gracefully and agents wait.
//
// Safety invariants (asserted by microsim + tests): no vertex conflict (two
// agents on one cell), no edge swap (a<->b exchange). Chains/trains (a takes
// b's cell while b advances elsewhere) are legal.
#include <algorithm>
#include <cstdint>
#include <vector>

#include "types.h"

namespace rovnou {

class Pibt {
  public:
    struct Result {
        std::vector<Cell> next;      // next[agent] = cell after this step
        long long work = 0;          // candidate evaluations consumed
        int failed_roots = 0;        // roots that fell back to stay via bound
    };

    // grid_neighbors: functor (Cell, Cell out[4]) -> int  (walkable neighbors)
    // pos:            current positions (distinct, walkable)
    // order:          agent ids, highest priority first
    // h:              functor (agent, cell) -> int
    template <typename NbFn, typename HFn>
    static Result step(int cells, NbFn&& grid_neighbors,
                       const std::vector<Cell>& pos,
                       const std::vector<AgentId>& order, HFn&& h,
                       long long work_limit) {
        const int n = static_cast<int>(pos.size());
        Result res;
        res.next.assign(static_cast<size_t>(n), kNoCell);
        std::vector<AgentId> occ_now(static_cast<size_t>(cells), kNoAgent);
        std::vector<AgentId> occ_next(static_cast<size_t>(cells), kNoAgent);
        for (int i = 0; i < n; ++i) occ_now[static_cast<size_t>(pos[i])] = i;

        struct Frame {
            AgentId agent;
            int cand_idx;        // next candidate to try
            Cell claimed;        // cell tentatively claimed (kNoCell = none)
            int cand_begin;      // offset into cand pool
            int cand_count;
        };
        std::vector<Frame> stack;
        std::vector<Cell> cand_pool;  // per-frame candidate lists, appended

        auto build_cands = [&](AgentId a, Frame& f) {
            f.cand_begin = static_cast<int>(cand_pool.size());
            Cell nb[4];
            const int cnt = grid_neighbors(pos[a], nb);
            struct Sc { Cell c; int hv; };
            Sc sc[5];
            int m = 0;
            for (int k = 0; k < cnt; ++k)
                sc[m++] = {nb[k], h(a, nb[k])};
            sc[m++] = {pos[a], h(a, pos[a])};  // stay = always a candidate
            std::stable_sort(sc, sc + m, [](const Sc& x, const Sc& y) {
                return x.hv != y.hv ? x.hv < y.hv : x.c < y.c;
            });
            for (int k = 0; k < m; ++k) cand_pool.push_back(sc[k].c);
            f.cand_count = m;
            f.cand_idx = 0;
        };

        auto undo_claim = [&](Frame& f) {
            if (f.claimed != kNoCell) {
                occ_next[static_cast<size_t>(f.claimed)] = kNoAgent;
                res.next[static_cast<size_t>(f.agent)] = kNoCell;
                f.claimed = kNoCell;
            }
        };

        for (AgentId root : order) {
            if (res.next[static_cast<size_t>(root)] != kNoCell) continue;
            stack.clear();
            cand_pool.clear();
            Frame f0{root, 0, kNoCell, 0, 0};
            build_cands(root, f0);
            stack.push_back(f0);

            while (!stack.empty()) {
                Frame& f = stack.back();
                // Returning from a successful child push: whole chain stands.
                // (A frame only sits below the top while it has a live claim.)
                bool advanced = false;
                while (f.cand_idx < f.cand_count) {
                    if (work_limit > 0 && res.work >= work_limit) break;
                    ++res.work;
                    const Cell c =
                        cand_pool[static_cast<size_t>(f.cand_begin +
                                                      f.cand_idx++)];
                    if (occ_next[static_cast<size_t>(c)] != kNoAgent) continue;
                    const AgentId b = occ_now[static_cast<size_t>(c)];
                    // edge-swap ban: occupant of c already decided to move
                    // into OUR current cell.
                    if (b != kNoAgent && b != f.agent &&
                        res.next[static_cast<size_t>(b)] == pos[f.agent])
                        continue;
                    if (b == kNoAgent || b == f.agent ||
                        res.next[static_cast<size_t>(b)] != kNoCell) {
                        // free (or occupant already leaving): claim & succeed.
                        res.next[static_cast<size_t>(f.agent)] = c;
                        occ_next[static_cast<size_t>(c)] = f.agent;
                        stack.clear();  // success cascades through the chain
                        advanced = true;
                        break;
                    }
                    // occupied by undecided b: claim + push b (descend).
                    res.next[static_cast<size_t>(f.agent)] = c;
                    occ_next[static_cast<size_t>(c)] = f.agent;
                    f.claimed = c;
                    Frame child{b, 0, kNoCell, 0, 0};
                    build_cands(b, child);
                    stack.push_back(child);
                    advanced = true;
                    break;
                }
                if (advanced) continue;
                // Exhausted (or work-bounded): this frame FAILS.
                stack.pop_back();
                if (!stack.empty()) {
                    undo_claim(stack.back());  // parent retries next candidate
                } else if (res.next[static_cast<size_t>(f.agent)] == kNoCell) {
                    // root could not even stay (bound hit mid-scan): force stay.
                    res.next[static_cast<size_t>(f.agent)] = pos[f.agent];
                    occ_next[static_cast<size_t>(pos[f.agent])] = f.agent;
                    ++res.failed_roots;
                }
            }
        }
        // Undecided agents (never reached as root nor pushed): stay.
        for (int i = 0; i < n; ++i)
            if (res.next[static_cast<size_t>(i)] == kNoCell) {
                res.next[static_cast<size_t>(i)] = pos[static_cast<size_t>(i)];
                occ_next[static_cast<size_t>(pos[static_cast<size_t>(i)])] = i;
            }
        return res;
    }
};

}  // namespace rovnou
