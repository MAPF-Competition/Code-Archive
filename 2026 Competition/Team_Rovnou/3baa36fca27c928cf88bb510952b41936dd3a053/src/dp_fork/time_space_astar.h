#pragma once

#include <chrono>
#include <functional>
#include <vector>

#include "constraint_table.h"
#include "lacam_grid.h"
#include "path_table.h"

namespace DPFork {
namespace WLns {

namespace L = ::DPFork::Lacam;

struct TimeSpaceAStarResult {
    Path path;
    bool found = false;
};

class TimeSpaceAStar {
   public:
    explicit TimeSpaceAStar(const L::Grid& grid) : grid_(grid), cells_(grid.cells()) {}

    void reset(int window) {
        window_ = window;
        const std::size_t slots =
            static_cast<std::size_t>(window_ + 1) * cells_ * 4;
        if (best_.size() < slots) {
            best_.resize(slots, 0);
            parent_.resize(slots, -1);
            gen_.resize(slots, 0);
        }
    }

    std::size_t buffer_slots() const {
        return best_.size() + parent_.size() + gen_.size();
    }

    TimeSpaceAStarResult search(
        const L::State& start, int goal, const PathTable& table,
        bool hard_constraints, const std::function<int(int, int)>& hcost,
        const std::function<long long(int, int, int)>& move_penalty) {
        constexpr int kInf = 1 << 29;
        constexpr long long kConf = 1LL << 31;
        const int c4 = cells_ * 4;
        ++cur_gen_;
        auto idx = [c4](int t, int sk) {
            return static_cast<std::size_t>(t) * c4 + sk;
        };

        const int s0 = start.loc * 4 + (start.ori & 3);
        best_[idx(0, s0)] = 0;
        parent_[idx(0, s0)] = -1;
        gen_[idx(0, s0)] = cur_gen_;
        std::vector<int> cur = {s0};
        std::vector<int> next;
        std::vector<L::Succ> succ;
        ConstraintTable constraints(table);
        int last_t = 0;

        for (int t = 0; t < window_; ++t) {
            next.clear();
            for (int sk : cur) {
                const int cl = sk >> 2;
                const int co = sk & 3;
                const long long ck = best_[idx(t, sk)];
                const long long cconf = ck / kConf;
                const long long csl = ck % kConf;
                grid_.successors(L::State{cl, co}, succ);
                for (const auto& sc : succ) {
                    const int nl = sc.to.loc;
                    const int no = sc.to.ori;
                    if (hard_constraints &&
                        (constraints.constrained_vertex(t + 1, nl) ||
                         constraints.constrained_move(t, cl, nl)))
                        continue;
                    const int nsk = nl * 4 + no;
                    const long long conflicts =
                        hard_constraints
                            ? 0
                            : table.vertex_count(t + 1, nl) +
                                  table.opposing_edge_count(t, cl, nl);
                    const int hh = (nl == goal) ? 0 : hcost(nl, no);
                    long long step = (hh >= kInf) ? (1 << 20) : hh;
                    if (nl != cl && nl != goal) step += move_penalty(cl, co, nl);
                    const long long nkey = (cconf + conflicts) * kConf + csl + step;
                    const std::size_t ni = idx(t + 1, nsk);
                    if (gen_[ni] != cur_gen_) {
                        gen_[ni] = cur_gen_;
                        best_[ni] = nkey;
                        parent_[ni] = sk;
                        next.push_back(nsk);
                    } else if (nkey < best_[ni]) {
                        best_[ni] = nkey;
                        parent_[ni] = sk;
                    }
                }
            }
            if (next.empty()) break;
            cur.swap(next);
            last_t = t + 1;
        }

        int best_sk = -1;
        long long best_key = -1;
        for (int sk : cur) {
            const long long key = best_[idx(last_t, sk)];
            if (best_sk < 0 || key < best_key) {
                best_sk = sk;
                best_key = key;
            }
        }

        TimeSpaceAStarResult result;
        result.path.assign(static_cast<std::size_t>(window_ + 1), start);
        if (best_sk < 0 || (hard_constraints && last_t < window_)) return result;

        int sk = best_sk;
        for (int t = last_t; t >= 0; --t) {
            result.path[t] = L::State{sk >> 2, sk & 3};
            sk = parent_[idx(t, sk)];
            if (sk < 0 && t > 0) break;
        }
        for (int t = last_t + 1; t <= window_; ++t)
            result.path[t] = result.path[last_t];
        result.found = true;
        return result;
    }

   private:
    const L::Grid& grid_;
    int cells_ = 0;
    int window_ = 0;
    std::vector<long long> best_;
    std::vector<int> parent_;
    std::vector<int> gen_;
    int cur_gen_ = 0;
};

}  // namespace WLns
}  // namespace DPFork
