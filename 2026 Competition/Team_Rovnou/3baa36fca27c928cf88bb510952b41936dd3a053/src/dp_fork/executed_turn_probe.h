#pragma once

// Executor-receipt rotation probe.
//
// This header contains only pure classification and parsing. It never changes
// planner ranking or executor commands. A TURN is counted only from an actual
// GO/counter=0 executor row. The selected cell is the cell reached by the
// immediately following TURN* -> FW chain, so abandoned turns remain a
// separate loss instead of being attributed to speculative planner intent.

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

#include "guide_turn_probe.h"

namespace DPFork::ExecutedTurnProbe {

inline constexpr int kForward = 0;
inline constexpr int kClockwise = 1;
inline constexpr int kCounterClockwise = 2;
inline constexpr int kWait = 3;

struct RankedCandidate {
    int location = -1;
    int heuristic = 0;
};

struct RankSnapshot {
    int current_location = -1;
    std::vector<RankedCandidate> candidates;
};

struct RankEvent {
    int tick = -1;
    int agent = -1;
    std::size_t sequence = 0;
    RankSnapshot snapshot;
};

enum class TurnKind {
    kUnclassified,
    kUnavoidableSameClaim,
    kAvoidableEqualRank,
    kNoForwardConversion,
};

struct TurnReceipt {
    bool received = false;
    TurnKind kind = TurnKind::kUnclassified;
    int selected_location = -1;
    int selected_heuristic = 0;
    int selected_turns = 0;
    int best_equal_turns = 0;
};

namespace detail {

inline bool is_action_start(const GuideTurnProbe::ExecEvent& event) {
    return event.command == 0 && event.counter == 0 &&
           event.staged_action >= kForward &&
           event.staged_action <= kWait;
}

inline int turned_orientation(int orientation, int action) {
    if (orientation < 0 || orientation > 3) return -1;
    if (action == kClockwise) return (orientation + 1) & 3;
    if (action == kCounterClockwise) return (orientation + 3) & 3;
    return orientation;
}

inline int forward_location(const GuideTurnProbe::Grid& grid, int location,
                            int orientation) {
    if (!GuideTurnProbe::valid_cell(grid, location)) return -1;
    const int row = location / grid.cols;
    const int col = location % grid.cols;
    if (orientation == 0 && col + 1 < grid.cols) return location + 1;
    if (orientation == 1 && row + 1 < grid.rows) return location + grid.cols;
    if (orientation == 2 && col > 0) return location - 1;
    if (orientation == 3 && row > 0) return location - grid.cols;
    return -1;
}

struct Conversion {
    bool converted = false;
    bool valid = false;
    int selected_location = -1;
    int executed_turns = 0;
};

inline Conversion find_conversion(
        const std::vector<GuideTurnProbe::ExecEvent>& starts,
        std::size_t index, const GuideTurnProbe::Grid& grid) {
    if (index >= starts.size()) return {};
    const auto& first = starts[index];
    if (!is_action_start(first) ||
        (first.staged_action != kClockwise &&
         first.staged_action != kCounterClockwise)) return {};
    int orientation = first.orientation;
    int turns = 0;
    for (std::size_t i = index; i < starts.size() && i <= index + 2; ++i) {
        const auto& event = starts[i];
        if (!is_action_start(event) || event.location != first.location ||
            event.orientation != orientation) return {};
        if (event.goal != first.goal)
            return {false, true, -1, turns};
        if (event.staged_action == kForward) {
            const int selected = forward_location(grid, event.location,
                                                  event.orientation);
            return {selected >= 0, selected >= 0, selected, turns};
        }
        if (event.staged_action != kClockwise &&
            event.staged_action != kCounterClockwise)
            return {false, true, -1, turns};
        orientation = turned_orientation(orientation, event.staged_action);
        ++turns;
    }
    return {};
}

struct RankEvidence {
    bool valid = false;
    bool avoidable = false;
    int selected_heuristic = 0;
    int selected_turns = 0;
    int best_equal_turns = 0;
};

inline RankEvidence evaluate_rank(const RankSnapshot& rank, int selected,
                                  int orientation,
                                  const GuideTurnProbe::Grid& grid) {
    if (rank.current_location < 0 || selected < 0) return {};
    int selected_h = 0;
    int selected_matches = 0;
    for (const auto& candidate : rank.candidates) {
        if (candidate.location != selected) continue;
        selected_h = candidate.heuristic;
        ++selected_matches;
    }
    const int direction = GuideTurnProbe::direction_between(
        rank.current_location, selected, grid);
    const int selected_turns = GuideTurnProbe::quarter_turns(
        orientation, direction);
    if (selected_matches != 1 || selected_turns <= 0) return {};
    int best_turns = selected_turns;
    for (const auto& candidate : rank.candidates) {
        if (candidate.location == rank.current_location ||
            candidate.heuristic != selected_h) continue;
        const int candidate_direction = GuideTurnProbe::direction_between(
            rank.current_location, candidate.location, grid);
        const int turns = GuideTurnProbe::quarter_turns(
            orientation, candidate_direction);
        if (turns >= 0) best_turns = std::min(best_turns, turns);
    }
    return {true, best_turns < selected_turns, selected_h, selected_turns,
            best_turns};
}

}  // namespace detail

inline TurnReceipt classify_turn(
        const std::vector<GuideTurnProbe::ExecEvent>& starts,
        std::size_t index, const RankSnapshot* rank,
        const GuideTurnProbe::Grid& grid) {
    const detail::Conversion conversion =
        detail::find_conversion(starts, index, grid);
    if (!conversion.valid) return {};
    if (!conversion.converted) {
        return {true, TurnKind::kNoForwardConversion, -1, 0,
                conversion.executed_turns, 0};
    }
    if (rank == nullptr || index >= starts.size() ||
        rank->current_location != starts[index].location) return {};
    const detail::RankEvidence evidence = detail::evaluate_rank(
        *rank, conversion.selected_location, starts[index].orientation, grid);
    if (!evidence.valid || conversion.executed_turns != evidence.selected_turns)
        return {};
    const TurnKind kind = evidence.avoidable
        ? TurnKind::kAvoidableEqualRank
        : TurnKind::kUnavoidableSameClaim;
    return {true, kind, conversion.selected_location,
            evidence.selected_heuristic, evidence.selected_turns,
            evidence.best_equal_turns};
}

inline bool parse_rank_event(const std::string& line, RankEvent& event) {
    if (line.find("\"layer\":\"pibt\"") == std::string::npos ||
        line.find("\"event\":\"cands\"") == std::string::npos) return false;
    RankEvent parsed;
    if (!GuideTurnProbe::integer_field(line, "tick", parsed.tick) ||
        !GuideTurnProbe::integer_field(line, "agent", parsed.agent) ||
        !GuideTurnProbe::integer_field(
            line, "current_loc", parsed.snapshot.current_location))
        return false;
    const std::string marker = "\"cands\":[";
    std::size_t position = line.find(marker);
    if (position == std::string::npos) return false;
    position += marker.size();
    while (position < line.size() && line[position] != ']') {
        const std::size_t begin = line.find('{', position);
        const std::size_t end = line.find('}', begin);
        if (begin == std::string::npos || end == std::string::npos) return false;
        const std::string object = line.substr(begin, end - begin + 1);
        RankedCandidate candidate;
        if (!GuideTurnProbe::integer_field(object, "loc", candidate.location) ||
            !GuideTurnProbe::integer_field(object, "h", candidate.heuristic))
            return false;
        parsed.snapshot.candidates.push_back(candidate);
        position = end + 1;
        if (position < line.size() && line[position] == ',') ++position;
    }
    if (parsed.snapshot.candidates.empty() || position >= line.size() ||
        line[position] != ']') return false;
    event = std::move(parsed);
    return true;
}

inline const char* turn_kind_name(TurnKind kind) {
    switch (kind) {
        case TurnKind::kUnavoidableSameClaim: return "unavoidable_claim";
        case TurnKind::kAvoidableEqualRank: return "avoidable_equal_h";
        case TurnKind::kNoForwardConversion: return "no_forward";
        case TurnKind::kUnclassified: return "unclassified";
    }
    return "unclassified";
}

}  // namespace DPFork::ExecutedTurnProbe
