#pragma once
// ============================================================================
// src/dp_fork/lacam_node.h -- the LaCAM search nodes over (loc,ori) configs.
//
// LaCAM (Okumura, AAAI-23) is a two-level search:
//   * HIGH level: a search over joint configurations (one State per agent).
//     Each HNode owns a lazily-expanded tree of low-level constraint nodes.
//   * LOW level: an LNode pins a prefix of agents (in priority `order`) to
//     specific next States; a constrained PIBT then completes the rest into a
//     full successor configuration. Popping LNodes one at a time and, when an
//     HNode's constraint tree is exhausted, dropping the HNode, IS the
//     systematic backtracking that greedy PIBT/EPIBT lack.
//
// This is the (loc,ori)-native port: a low-level constraint pins agent i to a
// full next State (cell + heading), and the candidate set of agent i is its
// rotation-aware successor set (grid.successors), so rotation cost is visible to
// the search. The dynamic priority aging mirrors the canonical scheme
// (hnode.cpp): an agent not yet at its goal ages UP by +1 every step
// (continuous full-fleet growth -- the priority shape our tier-budget EPIBT
// aging got wrong), an agent at its goal resets to its fractional part.
// Header-only, framework-independent.
// ============================================================================

#include <algorithm>
#include <cstdint>
#include <numeric>
#include <queue>
#include <random>
#include <set>
#include <vector>

#include "lacam_grid.h"
#include "lacam_state.h"

namespace DPFork {
namespace Lacam {

// Low-level constraint node: agents who[0..depth-1] are pinned to States
// where[0..depth-1]; deeper agents are still free for PIBT to assign.
struct LNode {
    std::vector<int> who;
    std::vector<State> where;
    int depth = 0;

    LNode() = default;
    LNode(const LNode* parent, int agent, State s)
        : who(parent->who), where(parent->where), depth(parent->depth + 1) {
        who.push_back(agent);
        where.push_back(s);
    }
};

// High-level search node: a joint configuration plus its low-level search state.
struct HNode {
    const Config C;
    HNode* parent;
    std::set<HNode*> neighbor;  // explored-graph edges, for LaCAM* rewrite

    int g;      // cost from root (sum-of-loss along the path)
    int h;      // cost-to-go (sum of per-agent rotation-aware goal_dist)
    int f;      // g + h
    int depth;  // #timesteps from the root config (path length), for windowing

    std::vector<float> priorities;
    std::vector<int> order;
    std::queue<LNode*> search_tree;

    HNode(Config c, const std::vector<int>& goals, const CostToGo& h_fn,
          HNode* _parent, int _g)
        : C(std::move(c)),
          parent(_parent),
          g(_g),
          depth(_parent == nullptr ? 0 : _parent->depth + 1) {
        const int N = static_cast<int>(C.size());
        search_tree.push(new LNode());  // root constraint: nothing pinned

        // explored-graph edges (undirected) for the LaCAM* rewrite Dijkstra.
        if (parent != nullptr) {
            neighbor.insert(parent);
            parent->neighbor.insert(this);
        }

        // h = sum of per-agent rotation-aware cost-to-go.
        h = 0;
        for (int i = 0; i < N; ++i) {
            const int d = h_fn(goals[i], C[i].loc, C[i].ori);
            h += (d < 0) ? 0 : d;
        }
        f = g + h;

        // priorities (dynamic aging, akin to PIBT / canonical LaCAM)
        priorities.resize(N);
        if (parent == nullptr) {
            for (int i = 0; i < N; ++i) {
                const int d = h_fn(goals[i], C[i].loc, C[i].ori);
                priorities[i] = static_cast<float>(d < 0 ? 0 : d) / 10000.0f;
            }
        } else {
            for (int i = 0; i < N; ++i) {
                const bool at_goal = (C[i].loc == goals[i]);
                if (!at_goal) {
                    priorities[i] = parent->priorities[i] + 1;
                } else {
                    // reset to the fractional part on arrival
                    priorities[i] =
                        parent->priorities[i] -
                        static_cast<float>(static_cast<int>(parent->priorities[i]));
                }
            }
        }

        // order: highest priority first (ties broken by agent id for determinism)
        order.resize(N);
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            if (priorities[a] != priorities[b]) return priorities[a] > priorities[b];
            return a < b;
        });
    }

    ~HNode() {
        while (!search_tree.empty()) {
            delete search_tree.front();
            search_tree.pop();
        }
    }

    // Pop the next low-level constraint to expand. If the popped node has not
    // yet pinned every agent, push one child per rotation-aware successor of the
    // next agent in priority order (so PIBT will try each in turn). A FROZEN
    // agent (delayed / non-pushable) gets only the wait child: it cannot move
    // this step, so the search never branches it onto a move it cannot execute.
    // Returns the popped LNode (caller owns it), or nullptr when exhausted.
    LNode* get_next_lowlevel_node(
        const Grid& grid, std::mt19937& rng,
        const std::vector<uint8_t>* frozen = nullptr,
        const std::vector<Config>* hint_plan = nullptr) {
        if (search_tree.empty()) return nullptr;
        LNode* L = search_tree.front();
        search_tree.pop();
        const int N = static_cast<int>(C.size());
        if (L->depth < N) {
            const int i = order[L->depth];
            if (frozen != nullptr && (*frozen)[i]) {
                search_tree.push(new LNode(L, i, C[i]));  // forced wait
            } else {
                std::vector<Succ> cands;
                grid.successors(C[i], cands);
                std::shuffle(cands.begin(), cands.end(), rng);  // diversify ties
                if (hint_plan != nullptr &&
                    static_cast<std::size_t>(depth + 1) < hint_plan->size() &&
                    static_cast<std::size_t>(i) <
                        (*hint_plan)[static_cast<std::size_t>(depth + 1)].size()) {
                    const State hinted =
                        (*hint_plan)[static_cast<std::size_t>(depth + 1)][i];
                    if (hinted.loc >= 0)
                        std::stable_sort(cands.begin(), cands.end(),
                                         [&](const Succ& a, const Succ& b) {
                                             return (a.to == hinted) &&
                                                    !(b.to == hinted);
                                         });
                }
                for (const auto& sc : cands)
                    search_tree.push(new LNode(L, i, sc.to));
            }
        }
        return L;
    }
};

}  // namespace Lacam
}  // namespace DPFork
