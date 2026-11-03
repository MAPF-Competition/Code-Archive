#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <unordered_map>
#include <utility>
#include <vector>

namespace DPFork::AltSubset {

constexpr uint16_t kUnreach = 0xFFFF;
constexpr int kMaxSubset = 8;

struct Subset {
    std::array<uint8_t, kMaxSubset> idx{};
    uint8_t count = 0;
};

inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_ALT_SUBSET");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline int clamp_count(int requested, std::size_t available) {
    if (requested <= 0 || available == 0) return 0;
    const int capped = std::min(requested, kMaxSubset);
    return std::min(capped, static_cast<int>(available));
}

inline int diff_or_negative(uint16_t a, uint16_t b) {
    if (a == kUnreach || b == kUnreach) return -1;
    return a > b ? static_cast<int>(a - b) : static_cast<int>(b - a);
}

inline Subset select_top(const std::vector<uint16_t>& from,
                         const std::vector<uint16_t>& goal,
                         int requested = kMaxSubset) {
    const std::size_t n = std::min(from.size(), goal.size());
    std::vector<std::pair<int, int>> ranked;
    ranked.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        const int d = diff_or_negative(from[i], goal[i]);
        if (d < 0) continue;
        ranked.emplace_back(d, static_cast<int>(i));
    }
    std::sort(ranked.begin(), ranked.end(),
              [](const auto& a, const auto& b) {
                  if (a.first != b.first) return a.first > b.first;
                  return a.second < b.second;
              });

    Subset out;
    const int take = clamp_count(requested, ranked.size());
    out.count = static_cast<uint8_t>(take);
    for (int i = 0; i < take; ++i) {
        out.idx[static_cast<std::size_t>(i)] =
            static_cast<uint8_t>(ranked[static_cast<std::size_t>(i)].second);
    }
    return out;
}

inline int bound(const std::vector<uint16_t>& from,
                 const std::vector<uint16_t>& goal,
                 const Subset& subset) {
    int best = 0;
    for (int i = 0; i < subset.count; ++i) {
        const std::size_t k = subset.idx[static_cast<std::size_t>(i)];
        if (k >= from.size() || k >= goal.size()) continue;
        best = std::max(best, diff_or_negative(from[k], goal[k]));
    }
    return best;
}

inline int full_bound(const std::vector<uint16_t>& from,
                      const std::vector<uint16_t>& goal) {
    int best = 0;
    const std::size_t n = std::min(from.size(), goal.size());
    for (std::size_t i = 0; i < n; ++i) {
        best = std::max(best, diff_or_negative(from[i], goal[i]));
    }
    return best;
}

inline Subset select_top_from_tables(
        const std::vector<std::vector<uint16_t>>& tables,
        int from_idx,
        int goal_idx,
        int requested = kMaxSubset) {
    std::vector<uint16_t> from;
    std::vector<uint16_t> goal;
    from.reserve(tables.size());
    goal.reserve(tables.size());
    for (const auto& table : tables) {
        if (from_idx < 0 || goal_idx < 0 ||
            from_idx >= static_cast<int>(table.size()) ||
            goal_idx >= static_cast<int>(table.size())) {
            from.push_back(kUnreach);
            goal.push_back(kUnreach);
            continue;
        }
        from.push_back(table[static_cast<std::size_t>(from_idx)]);
        goal.push_back(table[static_cast<std::size_t>(goal_idx)]);
    }
    return select_top(from, goal, requested);
}

inline int bound_from_tables(const std::vector<std::vector<uint16_t>>& tables,
                             int from_idx,
                             int goal_idx,
                             const Subset& subset) {
    int best = 0;
    for (int i = 0; i < subset.count; ++i) {
        const std::size_t k = subset.idx[static_cast<std::size_t>(i)];
        if (k >= tables.size()) continue;
        const auto& table = tables[k];
        if (from_idx < 0 || goal_idx < 0 ||
            from_idx >= static_cast<int>(table.size()) ||
            goal_idx >= static_cast<int>(table.size())) {
            continue;
        }
        best = std::max(best, diff_or_negative(
            table[static_cast<std::size_t>(from_idx)],
            table[static_cast<std::size_t>(goal_idx)]));
    }
    return best;
}

class AgentGoalCache {
public:
    explicit AgentGoalCache(int agents = 0) { resize(agents); }

    void resize(int agents) {
        if (agents <= 0) return;
        entries_.resize(static_cast<std::size_t>(agents));
    }

    void clear() { entries_.clear(); }

    const Subset& ensure(int agent,
                         int origin,
                         int goal,
                         const std::vector<uint16_t>& from,
                         const std::vector<uint16_t>& goal_values,
                         int requested = kMaxSubset) {
        if (agent < 0) agent = 0;
        if (agent >= static_cast<int>(entries_.size())) resize(agent + 1);
        Entry& e = entries_[static_cast<std::size_t>(agent)];
        if (e.goal != goal) {
            e.goal = goal;
            e.origin = origin;
            e.subset = select_top(from, goal_values, requested);
            ++e.selections;
        }
        return e.subset;
    }

    const Subset& ensure_from_tables(
            int agent,
            int origin,
            int goal,
            const std::vector<std::vector<uint16_t>>& tables,
            int from_idx,
            int goal_idx,
            int requested = kMaxSubset) {
        if (agent < 0) agent = 0;
        if (agent >= static_cast<int>(entries_.size())) resize(agent + 1);
        Entry& e = entries_[static_cast<std::size_t>(agent)];
        if (e.goal != goal) {
            e.goal = goal;
            e.origin = origin;
            e.subset = select_top_from_tables(
                tables, from_idx, goal_idx, requested);
            ++e.selections;
        }
        return e.subset;
    }

    int selection_count(int agent) const {
        if (agent < 0 || agent >= static_cast<int>(entries_.size())) return 0;
        return entries_[static_cast<std::size_t>(agent)].selections;
    }

private:
    struct Entry {
        int goal = -1;
        int origin = -1;
        int selections = 0;
        Subset subset;
    };

    std::vector<Entry> entries_;
};

}  // namespace DPFork::AltSubset
