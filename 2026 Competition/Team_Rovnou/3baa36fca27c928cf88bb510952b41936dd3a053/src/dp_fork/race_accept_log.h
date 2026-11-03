#pragma once

#include "common.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <ostream>
#include <utility>
#include <vector>

namespace DPFork {
namespace RaceAcceptLog {

inline bool enabled() {
    const char* p = std::getenv("LORR_ACCEPT_LOG");
    return p != nullptr && (std::strcmp(p, "on") == 0 ||
                            std::strcmp(p, "1") == 0);
}

struct Summary {
    bool accepted = false;
    long long episode = 0;
    int followup_n = 0;
    int divergence = 0;
    int divergence_slots = 0;
    long long score_delta = 0;
    int changed_agents = 0;
    int improved_agents = 0;
    int h_delta_sum = 0;
    std::uint64_t prefix_hash = 0;
    std::uint64_t current_hash = 0;
};

struct Divergence {
    int changed = 0;
    int slots = 0;
    std::uint64_t current_hash = 0;
};

inline constexpr std::array<int, 4> kFollowupEpisodes = {1, 2, 4, 8};

inline std::uint64_t mix(std::uint64_t h, std::uint64_t v) {
    h ^= v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
    return h;
}

inline std::uint64_t prefix_hash(
    const std::vector<std::vector<Action>>& actions) {
    std::uint64_t h = 1469598103934665603ull;
    h = mix(h, actions.size());
    for (const std::vector<Action>& row : actions) {
        h = mix(h, row.size());
        for (Action action : row) {
            h = mix(h, static_cast<unsigned>(action) + 1u);
        }
    }
    return h;
}

inline int action_slots(const std::vector<std::vector<Action>>& actions) {
    int slots = 0;
    for (const std::vector<Action>& row : actions) {
        slots += static_cast<int>(row.size());
    }
    return slots;
}

inline Divergence divergence_from(
    const std::vector<std::vector<Action>>& accepted,
    const std::vector<std::vector<Action>>& current) {
    Divergence d;
    d.current_hash = prefix_hash(current);
    const std::size_t rows = std::max(accepted.size(), current.size());
    for (std::size_t i = 0; i < rows; ++i) {
        const std::size_t accepted_cols =
            i < accepted.size() ? accepted[i].size() : 0;
        const std::size_t current_cols =
            i < current.size() ? current[i].size() : 0;
        const std::size_t cols = std::max(accepted_cols, current_cols);
        d.slots += static_cast<int>(cols);
        for (std::size_t j = 0; j < cols; ++j) {
            const bool has_accepted = i < accepted.size() && j < accepted[i].size();
            const bool has_current = i < current.size() && j < current[i].size();
            if (!has_accepted || !has_current) {
                ++d.changed;
                continue;
            }
            if (accepted[i][j] != current[i][j]) ++d.changed;
        }
    }
    return d;
}

inline Summary summarize(const std::vector<std::vector<Action>>& before,
                         const std::vector<std::vector<Action>>& after,
                         const std::vector<int>& before_h,
                         const std::vector<int>& after_h,
                         long long before_score,
                         long long after_score) {
    Summary s;
    s.accepted = after_score > before_score || before != after;
    s.score_delta = after_score - before_score;
    s.prefix_hash = prefix_hash(after);
    s.current_hash = s.prefix_hash;
    s.divergence_slots = action_slots(after);
    const std::size_t n = std::min(
        std::min(before.size(), after.size()),
        std::min(before_h.size(), after_h.size()));
    for (std::size_t i = 0; i < n; ++i) {
        if (before[i] != after[i]) ++s.changed_agents;
        const int delta = before_h[i] - after_h[i];
        if (delta > 0) ++s.improved_agents;
        s.h_delta_sum += delta;
    }
    return s;
}

inline void emit(std::ostream& out, const Summary& s) {
    if (!s.accepted) return;
    out << "[ACCEPT] ep=" << s.episode
        << " followup_n=" << s.followup_n
        << " divergence=" << s.divergence
        << " divergence_slots=" << s.divergence_slots
        << " score_delta=" << s.score_delta
        << " changed=" << s.changed_agents
        << " improved=" << s.improved_agents
        << " h_delta=" << s.h_delta_sum
        << " prefix_hash=0x" << std::hex << s.prefix_hash << std::dec
        << " current_hash=0x" << std::hex << s.current_hash << std::dec
        << '\n';
}

struct LedgerEntry {
    long long episode = 0;
    std::uint64_t prefix_hash = 0;
    std::vector<std::vector<Action>> accepted_actions;
    std::size_t next_followup = 0;
};

inline void emit_followup(std::ostream& out, const LedgerEntry& entry,
                          int followup_n,
                          const std::vector<std::vector<Action>>& current) {
    const Divergence d = divergence_from(entry.accepted_actions, current);
    out << "[ACCEPT] ep=" << entry.episode
        << " followup_n=" << followup_n
        << " divergence=" << d.changed
        << " divergence_slots=" << d.slots
        << " prefix_hash=0x" << std::hex << entry.prefix_hash << std::dec
        << " current_hash=0x" << std::hex << d.current_hash << std::dec
        << '\n';
}

class Ledger {
public:
    void record(const Summary& summary,
                const std::vector<std::vector<Action>>& accepted_actions) {
        if (!summary.accepted) return;
        LedgerEntry entry;
        entry.episode = summary.episode;
        entry.prefix_hash = summary.prefix_hash;
        entry.accepted_actions = accepted_actions;
        entries_.push_back(std::move(entry));
    }

    void emit_due(std::ostream& out, long long current_episode,
                  const std::vector<std::vector<Action>>& current_actions) {
        std::vector<LedgerEntry> remaining;
        remaining.reserve(entries_.size());
        for (LedgerEntry entry : entries_) {
            const long long age = current_episode - entry.episode;
            while (entry.next_followup < kFollowupEpisodes.size() &&
                   age >= kFollowupEpisodes[entry.next_followup]) {
                emit_followup(out, entry,
                              kFollowupEpisodes[entry.next_followup],
                              current_actions);
                ++entry.next_followup;
            }
            if (entry.next_followup < kFollowupEpisodes.size()) {
                remaining.push_back(std::move(entry));
            }
        }
        entries_.swap(remaining);
    }

    std::size_t size() const { return entries_.size(); }

private:
    std::vector<LedgerEntry> entries_;
};

}  // namespace RaceAcceptLog
}  // namespace DPFork
