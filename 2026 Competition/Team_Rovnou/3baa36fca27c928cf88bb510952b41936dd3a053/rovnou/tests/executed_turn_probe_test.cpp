#include <cassert>
#include <string>
#include <vector>

#include "../../src/dp_fork/executed_turn_probe.h"

namespace Probe = DPFork::ExecutedTurnProbe;
namespace Guide = DPFork::GuideTurnProbe;

static Guide::Grid open_grid(int rows, int cols) {
    return {rows, cols,
            std::vector<std::uint8_t>(
                static_cast<std::size_t>(rows * cols), 1)};
}

static Guide::ExecEvent action_start(int tick, int location, int orientation,
                                     int action, int goal = 8) {
    Guide::ExecEvent event;
    event.tick = tick;
    event.location = location;
    event.orientation = orientation;
    event.command = 0;
    event.goal = goal;
    event.staged_action = action;
    event.counter = 0;
    return event;
}

static void test_unavoidable_turn_converts_to_same_claim() {
    const Guide::Grid grid = open_grid(3, 3);
    const std::vector<Guide::ExecEvent> starts = {
        action_start(10, 4, 0, Probe::kClockwise),
        action_start(11, 4, 1, Probe::kForward),
    };
    const Probe::RankSnapshot rank{
        4, {{7, 2}, {5, 1}, {3, 3}},
    };

    const Probe::TurnReceipt receipt =
        Probe::classify_turn(starts, 0, &rank, grid);
    assert(receipt.received);
    assert(receipt.kind == Probe::TurnKind::kUnavoidableSameClaim);
    assert(receipt.selected_location == 7);
    assert(receipt.selected_turns == 1);
}

static void test_equal_live_rank_exposes_avoidable_turn() {
    const Guide::Grid grid = open_grid(3, 3);
    const std::vector<Guide::ExecEvent> starts = {
        action_start(10, 4, 0, Probe::kClockwise),
        action_start(11, 4, 1, Probe::kForward),
    };
    const Probe::RankSnapshot rank{
        4, {{7, 2}, {5, 2}, {3, 3}},
    };

    const Probe::TurnReceipt receipt =
        Probe::classify_turn(starts, 0, &rank, grid);
    assert(receipt.received);
    assert(receipt.kind == Probe::TurnKind::kAvoidableEqualRank);
    assert(receipt.best_equal_turns == 0);
}

static void test_turn_without_following_forward_is_separate_loss() {
    const Guide::Grid grid = open_grid(3, 3);
    const std::vector<Guide::ExecEvent> starts = {
        action_start(10, 4, 0, Probe::kClockwise),
        action_start(11, 4, 1, Probe::kWait),
    };

    const Probe::TurnReceipt receipt =
        Probe::classify_turn(starts, 0, nullptr, grid);
    assert(receipt.received);
    assert(receipt.kind == Probe::TurnKind::kNoForwardConversion);
    assert(receipt.selected_location == -1);
}

static void test_two_turn_claim_classifies_each_executed_turn() {
    const Guide::Grid grid = open_grid(3, 3);
    const std::vector<Guide::ExecEvent> starts = {
        action_start(10, 4, 0, Probe::kClockwise),
        action_start(11, 4, 1, Probe::kClockwise),
        action_start(12, 4, 2, Probe::kForward),
    };
    const Probe::RankSnapshot rank{4, {{3, 1}, {5, 2}}};

    const Probe::TurnReceipt first =
        Probe::classify_turn(starts, 0, &rank, grid);
    const Probe::TurnReceipt second =
        Probe::classify_turn(starts, 1, &rank, grid);
    assert(first.kind == Probe::TurnKind::kUnavoidableSameClaim);
    assert(first.selected_turns == 2);
    assert(second.kind == Probe::TurnKind::kUnavoidableSameClaim);
    assert(second.selected_turns == 1);
}

static void test_rank_trace_parser_fails_closed() {
    const std::string line =
        "{\"tick\":10,\"agent\":7,\"layer\":\"pibt\","
        "\"event\":\"cands\",\"data\":{\"current_loc\":4,"
        "\"best_h\":1,\"cands\":[{\"loc\":5,\"h\":2,\"rank\":0},"
        "{\"loc\":7,\"h\":2,\"rank\":1}]}}";
    Probe::RankEvent event;
    assert(Probe::parse_rank_event(line, event));
    assert(event.tick == 10);
    assert(event.agent == 7);
    assert(event.snapshot.current_location == 4);
    assert(event.snapshot.candidates.size() == 2);
    assert(event.snapshot.candidates[1].location == 7);
    assert(event.snapshot.candidates[1].heuristic == 2);

    Probe::RankEvent malformed;
    assert(!Probe::parse_rank_event(
        "{\"layer\":\"pibt\",\"event\":\"cands\","
        "\"data\":{\"current_loc\":4,\"cands\":[]}}",
        malformed));
}

int main() {
    test_unavoidable_turn_converts_to_same_claim();
    test_equal_live_rank_exposes_avoidable_turn();
    test_turn_without_following_forward_is_separate_loss();
    test_two_turn_claim_classifies_each_executed_turn();
    test_rank_trace_parser_fails_closed();
    return 0;
}
