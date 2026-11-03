#include <cassert>
#include <string>
#include <vector>

#include "harness/timed_arena.h"

using namespace rovnou;

static test::TimedArena make_arena(std::vector<test::DelayEvent> delays) {
    Grid grid;
    assert(Grid::parse("type o\nheight 2\nwidth 6\nmap\n......\n......\n",
                       grid));
    Oracle oracle;
    oracle.build(grid, 1);
    std::vector<test::TimedAgent> agents = {
        test::TimedAgent{0, 5, 0, 0, 0, 0},
        test::TimedAgent{11, 6, 11, 11, 0, 0},
    };
    return test::TimedArena(grid, oracle, agents, std::move(delays));
}

static void make_grid_and_oracle(Grid& grid, Oracle& oracle) {
    assert(Grid::parse("type o\nheight 2\nwidth 6\nmap\n......\n......\n",
                       grid));
    oracle.build(grid, 1);
}

static void test_three_tick_atomic_move() {
    test::TimedArena arena = make_arena({});
    assert(arena.agents()[0].loc == 0);
    arena.tick(0);
    assert(arena.agents()[0].loc == 0);
    assert(arena.agents()[0].action_ticks_left == 2);
    arena.tick(1);
    assert(arena.agents()[0].loc == 0);
    assert(arena.agents()[0].action_ticks_left == 1);
    arena.tick(2);
    assert(arena.agents()[0].loc == 1);
    assert(arena.agents()[0].action_ticks_left == 0);
}

static void test_delay_freezes_new_action_start() {
    test::TimedArena arena = make_arena({test::DelayEvent{0, 0, 2}});
    arena.tick(0);
    assert(arena.agents()[0].loc == 0);
    assert(arena.agents()[0].delay_ticks_left == 1);
    assert(arena.agents()[0].action_ticks_left == 0);
    arena.tick(1);
    assert(arena.agents()[0].loc == 0);
    assert(arena.agents()[0].delay_ticks_left == 0);
    arena.tick(2);
    assert(arena.agents()[0].action_ticks_left == 2);
}

static void test_delay_trace_replay_is_byte_identical() {
    const std::vector<test::DelayEvent> delays = {
        test::DelayEvent{0, 0, 2},
        test::DelayEvent{4, 1, 3},
        test::DelayEvent{8, 0, 1},
    };
    const std::string first = test::run_timed_trace(make_arena(delays), 16);
    const std::string second = test::run_timed_trace(make_arena(delays), 16);
    assert(first == second);
    assert(first.find("tick=0 a0=0:0:0") != std::string::npos);
    assert(first.find("tick=1 a0=0:0:1") != std::string::npos);
}

static void test_adversarial_delay_generator_is_deterministic() {
    Grid grid;
    Oracle oracle;
    make_grid_and_oracle(grid, oracle);
    const std::vector<test::TimedAgent> agents = {
        test::TimedAgent{4, 5, 4, 4, 0, 0},
        test::TimedAgent{11, 6, 11, 11, 0, 0},
        test::TimedAgent{0, 5, 0, 0, 0, 0},
    };

    const std::vector<test::DelayEvent> first =
        test::adversarial_near_goal_delays(oracle, agents, 2, 3, 4, 2);
    const std::vector<test::DelayEvent> second =
        test::adversarial_near_goal_delays(oracle, agents, 2, 3, 4, 2);

    assert(first.size() == 4);
    assert(first[0].agent == 0);
    assert(first[1].tick == 5);
    assert(first[2].duration == 2);
    for (size_t i = 0; i < first.size(); ++i) {
        assert(first[i].tick == second[i].tick);
        assert(first[i].agent == second[i].agent);
        assert(first[i].duration == second[i].duration);
    }
}

int main() {
    test_three_tick_atomic_move();
    test_delay_freezes_new_action_start();
    test_delay_trace_replay_is_byte_identical();
    test_adversarial_delay_generator_is_deterministic();
    return 0;
}
