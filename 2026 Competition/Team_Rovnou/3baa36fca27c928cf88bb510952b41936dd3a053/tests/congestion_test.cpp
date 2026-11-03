// Unit test for src/dp_fork/congestion.h — the live congestion counter
// behind the opt-in LORR_CONG knob (R3 default OFF; weight LORR_CONG_W).
//
// Honesty note (design brief item 5): the rollout wiring (begin at every
// rollout start including each restart, per-step destination accumulation,
// PIBT/EPIBT ranking terms) is framework-coupled and is NOT re-tested
// here; it is covered by guard greps in tests/runtime_tuning_guard_test.sh.
// This test pins the pure layer: the three-state gate, weight resolution,
// and the counter's seed/add/remove/epoch-reset semantics, determinism
// (R5) and level() bounds.
//
// Pure logic, no framework headers (begin_episode is duck-typed on a stub
// env — the lane_field.h pattern); compiled standalone by
// `make test-standalone` in four arms (the env gates cache their read, so
// every override state needs its own process):
//   /tmp/cg_test                                   (gate unset: map default)
//   LORR_CONG=on /tmp/cg_test on                   (forced on, weight 1)
//   LORR_CONG=on LORR_CONG_W=2 /tmp/cg_test on w2  (forced on, weight 2)
//   LORR_CONG=off /tmp/cg_test off                 (forced off beats map)
#include <cassert>
#include <cstring>
#include <vector>

#include "../src/dp_fork/congestion.h"

namespace CG = DPFork::Congestion;

// Minimal duck-typed env stub: exactly the members begin_episode reads.
struct StubState {
    int location = -1;
};
struct StubEnv {
    std::vector<int> map;
    int num_of_agents = 0;
    std::vector<StubState> start_states;
};

// Three-state gate + weight resolution, per process arm (see file header).
// The map default is process-mutable (set at init in production), so the
// unset arm can exercise the map semantics dynamically; the env override
// arms must beat it in BOTH directions.
static void test_gate_and_weight(bool forced_on, bool forced_off,
                                 int env_weight) {
    CG::map_default_w() = 0;
    if (forced_on) {
        assert(CG::env_override() == 1);
        assert(CG::enabled());
        // Weight: env LORR_CONG_W wins, else map default, else 1 (the
        // design default — LORR_CONG=on alone is a live W=1 arm).
        const int expect_w = env_weight > 0 ? env_weight : 1;
        assert(CG::cong_w() == expect_w);
        CG::map_default_w() = 5;
        assert(CG::enabled());
        assert(CG::cong_w() == (env_weight > 0 ? env_weight : 5));
    } else if (forced_off) {
        assert(CG::env_override() == -1);
        assert(!CG::enabled() && CG::cong_w() == 0);
        CG::map_default_w() = 5;  // env off WINS over a map default
        assert(!CG::enabled() && CG::cong_w() == 0);
    } else {
        assert(CG::env_override() == 0);
        // Unset: the per-map default decides (ships 0 everywhere — R3).
        assert(!CG::enabled() && CG::cong_w() == 0);
        CG::map_default_w() = 2;
        assert(CG::enabled());
        assert(CG::cong_w() == 2);  // map default doubles as the weight
    }
    CG::map_default_w() = 0;
}

static void test_counter_seed_add_remove() {
    CG::Counter c;
    c.begin(16);
    assert(c.size() == 16);
    for (int i = 0; i < 16; ++i) assert(c.level(i) == 0);

    c.add(3);
    c.add(3);
    c.add(7);
    assert(c.level(3) == 2 && c.level(7) == 1 && c.level(0) == 0);

    c.remove(3);
    assert(c.level(3) == 1);
    c.remove(3);
    c.remove(3);  // floor at 0, never negative
    assert(c.level(3) == 0);
    c.remove(9);  // remove on a never-added cell is a no-op
    assert(c.level(9) == 0);
}

static void test_epoch_reset() {
    CG::Counter c;
    c.begin(8);
    c.add(1);
    c.add(1);
    c.add(5);
    assert(c.level(1) == 2 && c.level(5) == 1);

    // begin() with the SAME size must not reallocate semantics away: a
    // single epoch bump makes every stale count read 0.
    c.begin(8);
    for (int i = 0; i < 8; ++i) assert(c.level(i) == 0);
    c.add(1);
    assert(c.level(1) == 1);  // fresh accumulation, not 3

    // Size change reallocates and zeroes.
    c.begin(4);
    assert(c.size() == 4);
    for (int i = 0; i < 4; ++i) assert(c.level(i) == 0);
}

static void test_begin_episode_seeding() {
    StubEnv env;
    env.map.assign(25, 0);
    env.num_of_agents = 3;
    env.start_states = {{6}, {6}, {12}};  // two agents share a cell

    CG::Counter c;
    c.begin_episode(&env);
    assert(c.size() == 25);
    assert(c.level(6) == 2);   // shared current cell counts twice
    assert(c.level(12) == 1);
    assert(c.level(0) == 0);

    // Rebuild (the per-restart hook): same env -> identical seeds, no
    // carry-over from the previous rollout's accumulation.
    c.add(8);
    c.add(12);
    c.begin_episode(&env);
    assert(c.level(6) == 2 && c.level(12) == 1 && c.level(8) == 0);

    // Null env degrades to an empty counter (defensive only).
    c.begin_episode(static_cast<StubEnv*>(nullptr));
    assert(c.size() == 0 && c.level(0) == 0);
}

static void test_bounds_and_saturation() {
    CG::Counter c;
    c.begin(4);
    // Out-of-range cells: level 0, add/remove are no-ops, never UB.
    assert(c.level(-1) == 0 && c.level(4) == 0 && c.level(1 << 20) == 0);
    c.add(-1);
    c.add(4);
    c.remove(-1);
    assert(c.level(-1) == 0 && c.level(4) == 0);

    // int16 saturation: counts cap at kMaxCount, never wrap negative.
    for (int i = 0; i < 40000; ++i) c.add(2);
    assert(c.level(2) == CG::Counter::kMaxCount);
    c.add(2);
    assert(c.level(2) == CG::Counter::kMaxCount);
    c.remove(2);
    assert(c.level(2) == CG::Counter::kMaxCount - 1);

    // level() bounds invariant: 0 <= level <= kMaxCount on every cell.
    for (int i = 0; i < 4; ++i) {
        assert(c.level(i) >= 0 && c.level(i) <= CG::Counter::kMaxCount);
    }
}

static void test_determinism() {
    // R5: identical call sequences on two instances -> identical levels
    // (pure counters: no clock, no RNG, no hidden state).
    CG::Counter a, b;
    for (CG::Counter* c : {&a, &b}) {
        c->begin(32);
        for (int i = 0; i < 500; ++i) c->add((i * 7) % 32);
        for (int i = 0; i < 100; ++i) c->remove((i * 13) % 32);
        c->begin(32);
        for (int i = 0; i < 200; ++i) c->add((i * 5) % 32);
    }
    for (int i = 0; i < 32; ++i) assert(a.level(i) == b.level(i));

    // Epoch independence: many resets never resurrect stale counts.
    for (int e = 0; e < 1000; ++e) {
        a.begin(32);
        assert(a.level(7) == 0);
        a.add(7);
        assert(a.level(7) == 1);
    }
}

int main(int argc, char** argv) {
    const bool forced_on = argc > 1 && std::strcmp(argv[1], "on") == 0;
    const bool forced_off = argc > 1 && std::strcmp(argv[1], "off") == 0;
    const int env_weight = (argc > 2 && std::strcmp(argv[2], "w2") == 0) ? 2 : 0;
    test_gate_and_weight(forced_on, forced_off, env_weight);
    test_counter_seed_add_remove();
    test_epoch_reset();
    test_begin_episode_seeding();
    test_bounds_and_saturation();
    test_determinism();
    return 0;
}
