// Offline reducer for the default-OFF LORR_TRACE guide-turn probe.
//
// Usage:
//   guide_turn_probe <trace.jsonl> <map.map> <detail.csv> [max_receipts]
//
// The production planner records completed guide paths and the executor's
// staged front action. Exact (cell,orientation) search runs after the episode.
// A row is emitted only when the newest applicable guide derives the staged
// action that the executor starts with GO at the observed agent/tick.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../../src/dp_fork/executed_turn_probe.h"
#include "../../src/dp_fork/guide_turn_probe.h"

namespace Probe = DPFork::GuideTurnProbe;
namespace TurnProbe = DPFork::ExecutedTurnProbe;

namespace {

constexpr int kDefaultMaxReceipts = 16;
constexpr int kMaxReceiptLimit = 1000;

struct TraceData {
    std::map<int, std::vector<Probe::GuideEvent>> guides;
    std::map<int, std::vector<TurnProbe::RankEvent>> ranks;
    std::map<std::pair<int, int>, Probe::ExecEvent> executed;
};

struct ReducerStats {
    long long eligible_exec = 0;
    long long action_matched = 0;
    long long unique_guides = 0;
    long long excess_rotations = 0;
    long long action_delta = 0;
    long long exact_us = 0;
    long long exact_us_max = 0;
    std::uint64_t expanded = 0;
    std::uint64_t generated = 0;
    std::size_t peak_open = 0;
    std::size_t state_capacity = 0;
};

struct ReducerResult {
    int receipts = 0;
    ReducerStats stats;
};

struct TurnStats {
    long long executed = 0;
    long long unavoidable = 0;
    long long avoidable = 0;
    long long no_forward = 0;
    long long unclassified = 0;
    long long rank_ambiguous = 0;
};

struct RankChoice {
    const TurnProbe::RankSnapshot* snapshot = nullptr;
    int tick = -1;
    int agreeing_events = 0;
    bool ambiguous = false;
};

bool load_map(const std::string& path, Probe::Grid& grid) {
    std::ifstream in(path);
    if (!in) return false;
    std::string word;
    int rows = 0;
    int cols = 0;
    while (in >> word) {
        if (word == "height") in >> rows;
        else if (word == "width") in >> cols;
        else if (word == "map") break;
        else {
            std::string ignored;
            std::getline(in, ignored);
        }
    }
    if (rows <= 0 || cols <= 0) return false;
    std::vector<std::uint8_t> walkable;
    walkable.reserve(static_cast<std::size_t>(rows * cols));
    std::string row;
    while (static_cast<int>(walkable.size()) < rows * cols && in >> row) {
        if (static_cast<int>(row.size()) != cols) return false;
        for (char cell : row)
            walkable.push_back(cell == '.' || cell == 'G' || cell == 'S');
    }
    const Probe::Grid parsed{rows, cols, std::move(walkable)};
    if (!Probe::valid_grid(parsed)) return false;
    grid = parsed;
    return true;
}

bool load_trace(const std::string& path, int cols, TraceData& data) {
    std::ifstream in(path);
    if (!in) return false;
    TraceData parsed;
    std::string line;
    std::size_t sequence = 0;
    while (std::getline(in, line)) {
        Probe::GuideEvent guide;
        TurnProbe::RankEvent rank;
        Probe::ExecEvent executed;
        if (Probe::parse_guide_event(line, guide)) {
            guide.sequence = sequence;
            parsed.guides[guide.agent].push_back(std::move(guide));
        } else if (TurnProbe::parse_rank_event(line, rank)) {
            rank.sequence = sequence;
            parsed.ranks[rank.agent].push_back(std::move(rank));
        } else if (Probe::parse_exec_event(line, cols, executed)) {
            executed.sequence = sequence;
            parsed.executed[{executed.tick, executed.agent}] = executed;
        }
        ++sequence;
    }
    data = std::move(parsed);
    return true;
}

bool has_candidate(const TurnProbe::RankSnapshot& rank, int location) {
    return std::any_of(
        rank.candidates.begin(), rank.candidates.end(),
        [location](const TurnProbe::RankedCandidate& candidate) {
            return candidate.location == location;
        });
}

bool same_rank_receipt(const TurnProbe::TurnReceipt& lhs,
                       const TurnProbe::TurnReceipt& rhs) {
    return lhs.received == rhs.received && lhs.kind == rhs.kind &&
           lhs.selected_location == rhs.selected_location &&
           lhs.selected_heuristic == rhs.selected_heuristic &&
           lhs.selected_turns == rhs.selected_turns &&
           lhs.best_equal_turns == rhs.best_equal_turns;
}

RankChoice choose_rank(
        const std::vector<TurnProbe::RankEvent>& ranks,
        const Probe::ExecEvent& executed,
        const std::vector<Probe::ExecEvent>& starts, std::size_t start_index,
        int selected, const Probe::Grid& grid) {
    std::vector<const TurnProbe::RankEvent*> latest;
    int latest_tick = -1;
    for (const auto& rank : ranks) {
        if (rank.tick > executed.tick || rank.sequence >= executed.sequence ||
            rank.snapshot.current_location != executed.location ||
            !has_candidate(rank.snapshot, selected)) continue;
        if (rank.tick > latest_tick) {
            latest.clear();
            latest_tick = rank.tick;
        }
        if (rank.tick == latest_tick) latest.push_back(&rank);
    }
    if (latest.empty()) return {};
    const TurnProbe::TurnReceipt expected = TurnProbe::classify_turn(
        starts, start_index, &latest.front()->snapshot, grid);
    if (!expected.received) return {};
    for (std::size_t i = 1; i < latest.size(); ++i) {
        const TurnProbe::TurnReceipt observed = TurnProbe::classify_turn(
            starts, start_index, &latest[i]->snapshot, grid);
        if (!same_rank_receipt(expected, observed))
            return {nullptr, latest_tick, static_cast<int>(latest.size()), true};
    }
    return {&latest.front()->snapshot, latest_tick,
            static_cast<int>(latest.size()), false};
}

void write_turn_header(std::ostream& out) {
    out << "tick,agent,location,orientation,action,kind,selected_loc,"
           "selected_h,selected_turns,best_equal_turns,rank_tick,"
           "rank_events_agree\n";
}

void add_turn_kind(TurnStats& stats, TurnProbe::TurnKind kind) {
    if (kind == TurnProbe::TurnKind::kUnavoidableSameClaim)
        ++stats.unavoidable;
    else if (kind == TurnProbe::TurnKind::kAvoidableEqualRank)
        ++stats.avoidable;
    else if (kind == TurnProbe::TurnKind::kNoForwardConversion)
        ++stats.no_forward;
    else
        ++stats.unclassified;
}

TurnStats reduce_turns(const TraceData& trace, const Probe::Grid& grid,
                       std::ostream& detail) {
    std::map<int, std::vector<Probe::ExecEvent>> starts_by_agent;
    for (const auto& item : trace.executed) {
        const Probe::ExecEvent& event = item.second;
        if (TurnProbe::detail::is_action_start(event))
            starts_by_agent[event.agent].push_back(event);
    }
    TurnStats stats;
    for (const auto& item : starts_by_agent) {
        const auto& starts = item.second;
        const auto rank_it = trace.ranks.find(item.first);
        for (std::size_t i = 0; i < starts.size(); ++i) {
            const auto& start = starts[i];
            if (start.staged_action != TurnProbe::kClockwise &&
                start.staged_action != TurnProbe::kCounterClockwise) continue;
            ++stats.executed;
            const auto conversion =
                TurnProbe::detail::find_conversion(starts, i, grid);
            RankChoice choice;
            if (conversion.converted && rank_it != trace.ranks.end()) {
                choice = choose_rank(rank_it->second, start, starts, i,
                                     conversion.selected_location, grid);
            }
            if (choice.ambiguous) ++stats.rank_ambiguous;
            const TurnProbe::TurnReceipt receipt = TurnProbe::classify_turn(
                starts, i, choice.snapshot, grid);
            add_turn_kind(stats, receipt.kind);
            detail << start.tick << ',' << start.agent << ',' << start.location
                   << ',' << start.orientation << ',' << start.staged_action
                   << ',' << TurnProbe::turn_kind_name(receipt.kind) << ','
                   << receipt.selected_location << ','
                   << receipt.selected_heuristic << ','
                   << receipt.selected_turns << ','
                   << receipt.best_equal_turns << ',' << choice.tick << ','
                   << choice.agreeing_events << '\n';
        }
    }
    return stats;
}

void print_turn_summary(const TurnStats& stats, const char* detail_path) {
    const long long closed = stats.unavoidable + stats.avoidable +
                             stats.no_forward + stats.unclassified;
    std::printf(
        "[EXEC_TURN] executed=%lld unavoidable_claim=%lld "
        "avoidable_equal_h=%lld no_forward=%lld unclassified=%lld\n",
        stats.executed, stats.unavoidable, stats.avoidable, stats.no_forward,
        stats.unclassified);
    std::printf(
        "[EXEC_TURN] closure=%lld/%lld rank_ambiguous=%lld detail=%s\n",
        closed, stats.executed, stats.rank_ambiguous, detail_path);
}

void write_header(std::ostream& out) {
    out << "guide_tick,exec_tick,agent,start,start_ori,goal,current_fwd,"
           "current_rot,current_actions,exact_fwd,exact_rot,exact_actions,"
           "excess_rot,length_delta,action_delta,g,op_flow,vertex_flow,"
           "planned_action,exec_action,exec_command,expanded,generated,"
           "peak_open,state_capacity,exact_us\n";
}

bool write_receipt(std::ostream& out, const Probe::GuideEvent& guide,
                   const Probe::ExecEvent& executed, int planned_action,
                   const Probe::Grid& grid, ReducerStats& stats) {
    const Probe::PathCost current =
        Probe::path_cost(guide.path, guide.start_orientation, grid);
    const auto started = std::chrono::steady_clock::now();
    const Probe::ExactResult exact = Probe::exact_fastest_actions(
        grid, guide.start, guide.start_orientation, guide.goal);
    const long long exact_us =
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - started).count();
    const Probe::Receipt receipt = Probe::make_receipt(
        current, exact.cost, planned_action, executed.staged_action, true);
    if (!receipt.received) return false;
    out << guide.tick << ',' << executed.tick << ',' << guide.agent << ','
        << guide.start << ',' << guide.start_orientation << ',' << guide.goal
        << ',' << current.forward << ',' << current.rotations << ','
        << current.action_ticks() << ',' << exact.cost.forward << ','
        << exact.cost.rotations << ',' << exact.cost.action_ticks() << ','
        << receipt.excess_rotations << ',' << receipt.length_delta << ','
        << receipt.action_delta << ',' << guide.g << ',' << guide.op_flow << ','
        << guide.vertex_flow << ',' << planned_action << ','
        << executed.staged_action << ',' << executed.command << ','
        << exact.metrics.expanded << ',' << exact.metrics.generated << ','
        << exact.metrics.peak_open << ',' << exact.metrics.state_capacity << ','
        << exact_us << '\n';
    stats.excess_rotations += receipt.excess_rotations;
    stats.action_delta += receipt.action_delta;
    stats.exact_us += exact_us;
    stats.exact_us_max = std::max(stats.exact_us_max, exact_us);
    stats.expanded += exact.metrics.expanded;
    stats.generated += exact.metrics.generated;
    stats.peak_open = std::max(stats.peak_open, exact.metrics.peak_open);
    stats.state_capacity =
        std::max(stats.state_capacity, exact.metrics.state_capacity);
    return true;
}

int per_mille(long long numerator, long long denominator) {
    if (denominator <= 0) return 0;
    return static_cast<int>(numerator * 1000 / denominator);
}

ReducerResult reduce_trace(const TraceData& trace, const Probe::Grid& grid,
                           std::ostream& detail, int max_receipts) {
    std::set<std::pair<int, int>> used_guides;
    ReducerResult result;
    for (const auto& item : trace.executed) {
        const Probe::ExecEvent& executed = item.second;
        if (!Probe::is_executor_action_start(executed)) continue;
        ++result.stats.eligible_exec;
        int planned_action = -1;
        const auto guides = trace.guides.find(executed.agent);
        if (guides == trace.guides.end()) continue;
        const int index = Probe::received_guide_index(
            guides->second, executed, grid, planned_action);
        if (index < 0) continue;
        ++result.stats.action_matched;
        if (!used_guides.insert({executed.agent, index}).second) continue;
        ++result.stats.unique_guides;
        const auto& guide = trace.guides.at(executed.agent)[index];
        if (!write_receipt(detail, guide, executed, planned_action, grid,
                           result.stats)) continue;
        ++result.receipts;
        if (result.receipts >= max_receipts) break;
    }
    return result;
}

void print_summary(const ReducerResult& result, const char* detail_path) {
    const ReducerStats& stats = result.stats;
    const long long exact_mean =
        result.receipts > 0 ? stats.exact_us / result.receipts : 0;
    std::printf(
        "[GUIDE_TURN] eligible=%lld matched=%lld unique=%lld receipts=%d "
        "match_pm=%d excess_rot=%lld action_delta=%lld\n",
        stats.eligible_exec, stats.action_matched, stats.unique_guides,
        result.receipts, per_mille(stats.action_matched, stats.eligible_exec),
        stats.excess_rotations, stats.action_delta);
    std::printf(
        "[GUIDE_TURN] exact_us_mean=%lld exact_us_max=%lld expanded=%llu "
        "generated=%llu peak_open=%zu states=%zu detail=%s\n",
        exact_mean, stats.exact_us_max,
        static_cast<unsigned long long>(stats.expanded),
        static_cast<unsigned long long>(stats.generated), stats.peak_open,
        stats.state_capacity, detail_path);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 4 || argc > 5) {
        std::fprintf(stderr,
                     "usage: guide_turn_probe <trace.jsonl> <map.map> "
                     "<detail.csv> [max_receipts]\n");
        return 2;
    }
    int max_receipts = argc == 5 ? std::atoi(argv[4]) : kDefaultMaxReceipts;
    if (max_receipts <= 0 || max_receipts > kMaxReceiptLimit) {
        std::fprintf(stderr, "max_receipts must be in [1,%d]\n",
                     kMaxReceiptLimit);
        return 2;
    }
    Probe::Grid grid;
    TraceData trace;
    if (!load_map(argv[2], grid) || !load_trace(argv[1], grid.cols, trace)) {
        std::fprintf(stderr, "failed to load map or trace\n");
        return 2;
    }
    std::ofstream detail(argv[3]);
    if (!detail) {
        std::fprintf(stderr, "cannot open detail output\n");
        return 2;
    }
    write_header(detail);
    const ReducerResult result = reduce_trace(trace, grid, detail, max_receipts);
    print_summary(result, argv[3]);
    const std::string turn_detail_path = std::string(argv[3]) + ".turns.csv";
    std::ofstream turn_detail(turn_detail_path);
    if (!turn_detail) {
        std::fprintf(stderr, "cannot open executed-turn detail output\n");
        return 2;
    }
    write_turn_header(turn_detail);
    const TurnStats turn_stats = reduce_turns(trace, grid, turn_detail);
    print_turn_summary(turn_stats, turn_detail_path.c_str());
    return result.receipts > 0 ? 0 : 1;
}
