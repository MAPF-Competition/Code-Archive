// Unit test for src/dp_fork/lane_field.h — per-map directed lane fields
// behind the opt-in LORR_LANES knob (R3 default OFF).
//
// Covers the spec'd cases: synthetic 1-wide corridor map -> alternating
// directions (including the real-map pitfall: corridor rows all sharing one
// parity), wide passage -> split cross-section, connectivity preservation,
// and determinism. Pure logic, no framework headers (init is duck-typed);
// compiled standalone by `make test-standalone` (own Makefile line).
//
// Bonus mode: `lane_field_test <file.map>` builds the field on a real map
// and prints the [LaneField] stats line (build-cost target check: <100ms
// small maps, <2s iron) — kept here so no tools/gen_lanes.cpp is needed.
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#include "../src/dp_fork/lane_field.h"

using DPFork::LaneField;

namespace {

constexpr int E = LaneField::kE;
constexpr int S = LaneField::kS;
constexpr int W = LaneField::kW;
constexpr int N = LaneField::kN;
constexpr int OK = LaneField::kOk;
constexpr int AG = LaneField::kAgainst;

// Minimal duck-typed stand-ins for the SharedEnvironment/MapConfig fields
// init() reads: rows, cols, map / name.
struct FakeEnv {
    int rows = 0;
    int cols = 0;
    std::vector<int> map;
};
struct FakeCfg {
    const char* name = "synthetic";
    // f1aa633: init() applies the per-map ship default (MapConfig.lanes)
    // to the three-state gate before reading it. False mirrors every map
    // except fulfill.
    bool lanes = false;
    // Per-map soft-dose override (with_lanes); 0 => keep the kAgainst/kAgainstShip
    // default. Mirrors MapConfig.lanes_penalty so init() can read it duck-typed.
    int lanes_penalty = 0;
};

FakeEnv make_env(const std::vector<std::string>& art) {
    FakeEnv env;
    env.rows = static_cast<int>(art.size());
    env.cols = static_cast<int>(art[0].size());
    env.map.assign(static_cast<size_t>(env.rows) * env.cols, 1);
    for (int r = 0; r < env.rows; ++r) {
        for (int c = 0; c < env.cols; ++c) {
            if (art[r][c] == '.') env.map[r * env.cols + c] = 0;
        }
    }
    return env;
}

LaneField build(const FakeEnv& env) {
    LaneField lf;
    lf.build(env.rows, env.cols, env.map, "synthetic", /*log=*/false);
    return lf;
}

void expect_neutral(const LaneField& lf, int cell) {
    for (int d = 0; d < 4; ++d) assert(lf.weight(cell, d) == OK);
}

void test_gate_default_off() {
    // Production default (R3): the test runner sets neither env var, so the
    // real gate must read OFF, and init() must be a zero-cost no-op.
    assert(!LaneField::enabled());
    assert(LaneField::parse_on("on"));
    assert(LaneField::parse_on("1"));
    assert(!LaneField::parse_on("off"));
    assert(!LaneField::parse_on("0"));
    assert(!LaneField::parse_on(""));
    assert(!LaneField::parse_on("ON"));  // strict, like every other gate
    assert(!LaneField::parse_on(nullptr));

    FakeEnv env = make_env({"...", "...", "..."});
    FakeCfg cfg;
    LaneField lf;
    lf.init(&env, cfg);  // gate off -> must not build
    assert(!lf.built());
    assert(lf.weight(0, E) == OK && lf.weight(4, W) == OK);

    LaneField lf2;
    lf2.init_impl(&env, cfg, /*on=*/true);  // forced path builds
    assert(lf2.built());

    // f1aa633 three-state gate: with the env unset, the per-map ship
    // default decides (fulfill ships lanes=true). Restore the process
    // global afterwards so later tests stay on the OFF default.
    FakeCfg cfg_ship;
    cfg_ship.lanes = true;
    LaneField lf3;
    lf3.init(&env, cfg_ship);  // map default ON -> builds
    assert(lf3.built());
    assert(LaneField::enabled());
    LaneField::map_default() = false;
    LaneField::penalty_default() = LaneField::kAgainst;  // cfg_ship raised it
    assert(!LaneField::enabled());
}

void test_one_wide_corridors_alternate() {
    // The real warehouse pitfall, in miniature: corridor rows 1, 3, 5 ALL
    // share odd parity (shelf rows between them), exactly like rows
    // 9,11,13,... on warehouse_long_corridor_large. Literal row parity
    // would give every corridor the same direction; corridor ORDINAL
    // parity must alternate E, W, E.
    FakeEnv env = make_env({
        "@@@@@@@@@@@@",
        "............",
        "@@@@@@@@@@@@",
        "............",
        "@@@@@@@@@@@@",
        "............",
        "@@@@@@@@@@@@",
    });
    LaneField lf = build(env);
    const int cols = env.cols;
    for (int c = 0; c < cols; ++c) {
        // ordinal 0 -> eastbound: the against edge is W, everything else OK.
        assert(lf.weight(1 * cols + c, W) == AG);
        assert(lf.weight(1 * cols + c, E) == OK);
        assert(lf.weight(1 * cols + c, N) == OK);
        assert(lf.weight(1 * cols + c, S) == OK);
        // ordinal 1 -> westbound.
        assert(lf.weight(3 * cols + c, E) == AG);
        assert(lf.weight(3 * cols + c, W) == OK);
        // ordinal 2 -> eastbound again.
        assert(lf.weight(5 * cols + c, W) == AG);
        assert(lf.weight(5 * cols + c, E) == OK);
    }
    assert(lf.stats().h1 == 3 * cols);
    assert(lf.stats().v1 == 0);
    assert(lf.stats().connectivity_ok);
}

void test_one_wide_vertical_corridors() {
    // Transpose: 1-wide vertical corridors at columns 1, 3, 5 -> S, N, S
    // by column ordinal (even ordinal southbound, the guidance.h
    // crisscross convention).
    std::vector<std::string> art(7, "@.@.@.@");
    FakeEnv env = make_env(art);
    LaneField lf = build(env);
    const int cols = env.cols;
    for (int r = 0; r < env.rows; ++r) {
        assert(lf.weight(r * cols + 1, N) == AG);  // southbound
        assert(lf.weight(r * cols + 1, S) == OK);
        assert(lf.weight(r * cols + 3, S) == AG);  // northbound
        assert(lf.weight(r * cols + 3, N) == OK);
        assert(lf.weight(r * cols + 5, N) == AG);  // southbound
    }
    assert(lf.stats().v1 == 3 * env.rows);
    assert(lf.stats().h1 == 0);
}

void test_wide_passage_split() {
    // 8-wide horizontal passage (orz class): rows 1..8 open inside a wall
    // ring. Cross-section split: lanes k=0..3 (north half) westbound,
    // k=4..7 (south half) eastbound — right-hand traffic.
    std::vector<std::string> art;
    art.push_back(std::string(30, '@'));
    for (int i = 0; i < 8; ++i)
        art.push_back("@" + std::string(28, '.') + "@");
    art.push_back(std::string(30, '@'));
    FakeEnv env = make_env(art);
    LaneField lf = build(env);
    const int cols = env.cols;
    for (int c = 1; c <= 28; ++c) {
        for (int r = 1; r <= 4; ++r) {  // k = r-1 in 0..3 -> westbound
            assert(lf.weight(r * cols + c, E) == AG);
            assert(lf.weight(r * cols + c, W) == OK);
            assert(lf.weight(r * cols + c, N) == OK);
            assert(lf.weight(r * cols + c, S) == OK);
        }
        for (int r = 5; r <= 8; ++r) {  // k in 4..7 -> eastbound
            assert(lf.weight(r * cols + c, W) == AG);
            assert(lf.weight(r * cols + c, E) == OK);
        }
    }
    assert(lf.stats().wide == 8 * 28);
    assert(lf.stats().neutral_mid == 0);
    assert(lf.stats().connectivity_ok);
}

void test_odd_width_middle_neutral() {
    // 5-wide passage: halves split (k=0,1 west / k=3,4 east), middle lane
    // k=2 stays neutral.
    std::vector<std::string> art;
    art.push_back(std::string(30, '@'));
    for (int i = 0; i < 5; ++i)
        art.push_back("@" + std::string(28, '.') + "@");
    art.push_back(std::string(30, '@'));
    FakeEnv env = make_env(art);
    LaneField lf = build(env);
    const int cols = env.cols;
    for (int c = 1; c <= 28; ++c) {
        assert(lf.weight(1 * cols + c, E) == AG);
        assert(lf.weight(2 * cols + c, E) == AG);
        expect_neutral(lf, 3 * cols + c);  // middle lane
        assert(lf.weight(4 * cols + c, W) == AG);
        assert(lf.weight(5 * cols + c, W) == AG);
    }
    assert(lf.stats().neutral_mid == 28);
}

void test_cavern_neutral() {
    // Open cavern (interior 18x28, cross-section 18 > kMaxLaneWidth):
    // every cell neutral — including wall-adjacent cells, which ARE zoned
    // by clearance but exceed the lane-width cap.
    std::vector<std::string> art;
    art.push_back(std::string(30, '@'));
    for (int i = 0; i < 18; ++i)
        art.push_back("@" + std::string(28, '.') + "@");
    art.push_back(std::string(30, '@'));
    FakeEnv env = make_env(art);
    LaneField lf = build(env);
    for (int r = 0; r < env.rows; ++r)
        for (int c = 0; c < env.cols; ++c)
            expect_neutral(lf, r * env.cols + c);
    assert(lf.stats().biased == 0);
    assert(lf.stats().zoned > 0);  // borders zoned, still neutral
}

void test_connectivity_and_weight_domain() {
    // Two disconnected corridors + a wide passage: component structure must
    // survive (weights, never masks), and every weight is exactly kOk or
    // kAgainst.
    FakeEnv env = make_env({
        "@@@@@@@@@@@@",
        "............",
        "@@@@@@@@@@@@",
        "....@@@@@@@@",
        "@@@@@@@@@@@@",
    });
    LaneField lf = build(env);
    assert(lf.stats().connectivity_ok);
    for (int i = 0; i < env.rows * env.cols; ++i) {
        for (int d = 0; d < 4; ++d) {
            const int w = lf.weight(i, d);
            assert(w == OK || w == AG);
        }
    }
}

void test_determinism() {
    // Same map twice -> bit-identical fields; rebuilding after a DIFFERENT
    // map must fully reset state (no carry-over).
    FakeEnv wh = make_env({
        "@@@@@@@@@@@@",
        "............",
        "@@@@@@@@@@@@",
        "............",
        "@@@@@@@@@@@@",
    });
    FakeEnv other = make_env({"....", "....", "....", "...."});
    LaneField a = build(wh);
    LaneField b = build(wh);
    LaneField c = build(other);
    c.build(wh.rows, wh.cols, wh.map, "synthetic", /*log=*/false);
    for (int i = 0; i < wh.rows * wh.cols; ++i) {
        for (int d = 0; d < 4; ++d) {
            assert(a.weight(i, d) == b.weight(i, d));
            assert(a.weight(i, d) == c.weight(i, d));
        }
    }
    assert(a.stats().biased == b.stats().biased);
}

void test_against_penalty_env() {
    // LORR_LANES_PENALTY overrides the against-lane edge cost (default
    // kAgainst=10), clamped to [2,255]. Read fresh per build (build runs once
    // per map), so the penalty sweep needs no recompile -- and so it is
    // unit-testable within one process (unlike the static-cached gate).
    unsetenv("LORR_LANES_PENALTY");
    assert(LaneField::against_penalty() == LaneField::kAgainst);

    setenv("LORR_LANES_PENALTY", "50", 1);
    assert(LaneField::against_penalty() == 50);
    // the built field's against edges must carry the overridden penalty.
    FakeEnv env = make_env({
        "@@@@@@@@@@@@",
        "............",
        "@@@@@@@@@@@@",
    });
    LaneField lf = build(env);
    const int cols = env.cols;
    assert(lf.weight(1 * cols + 0, W) == 50);  // ordinal-0 eastbound: W = penalty
    assert(lf.weight(1 * cols + 0, E) == OK);

    setenv("LORR_LANES_PENALTY", "1", 1);    // below kOk -> clamp up to 2
    assert(LaneField::against_penalty() == 2);
    setenv("LORR_LANES_PENALTY", "300", 1);  // above unsigned char -> clamp 255
    assert(LaneField::against_penalty() == 255);

    unsetenv("LORR_LANES_PENALTY");           // restore default for later runs
    assert(LaneField::against_penalty() == LaneField::kAgainst);
}

void test_ship_penalty_default() {
    // init() raises the per-map default to kAgainstShip for maps that ship
    // lanes (the FW-parity ship value), and leaves kAgainst for maps without.
    // The env knob still overrides either. This is what makes the env-free
    // eval box get the strong penalty on fulfill.
    unsetenv("LORR_LANES_PENALTY");
    FakeEnv env = make_env({"@@@@@@", "......", "@@@@@@"});

    FakeCfg cfg_lanes;
    cfg_lanes.lanes = true;
    LaneField lf;
    lf.init(&env, cfg_lanes);  // ships lanes -> strong penalty default
    assert(LaneField::penalty_default() == LaneField::kAgainstShip);
    assert(LaneField::against_penalty() == LaneField::kAgainstShip);
    // the built field carries the ship penalty with NO env set.
    const int cols = env.cols;
    assert(lf.weight(1 * cols + 0, W) == LaneField::kAgainstShip);

    FakeCfg cfg_plain;  // lanes=false
    LaneField lf2;
    lf2.init(&env, cfg_plain);
    assert(LaneField::penalty_default() == LaneField::kAgainst);

    // env override still wins over the map default.
    cfg_lanes.lanes = true;
    LaneField lf3;
    lf3.init(&env, cfg_lanes);  // default would be kAgainstShip
    setenv("LORR_LANES_PENALTY", "30", 1);
    assert(LaneField::against_penalty() == 30);

    unsetenv("LORR_LANES_PENALTY");
    LaneField::map_default() = false;  // restore process globals
    LaneField::penalty_default() = LaneField::kAgainst;
}

// Real-map mode: parse the startkit .map format (`height H`, `width W`,
// `map`, then the grid; '@'/'T' blocked, everything else walkable), build
// with logging, and let the [LaneField] line report coverage + build_ms.
int run_on_map_file(const char* path) {
    std::ifstream in(path);
    if (!in) {
        std::fprintf(stderr, "cannot open %s\n", path);
        return 2;
    }
    std::string tok;
    int rows = 0, cols = 0;
    while (in >> tok) {
        if (tok == "height") in >> rows;
        else if (tok == "width") in >> cols;
        else if (tok == "map") break;
    }
    if (rows <= 0 || cols <= 0) {
        std::fprintf(stderr, "bad header in %s\n", path);
        return 2;
    }
    std::vector<int> map(static_cast<size_t>(rows) * cols, 1);
    std::string line;
    std::getline(in, line);  // consume EOL after "map"
    for (int r = 0; r < rows && std::getline(in, line); ++r) {
        for (int c = 0; c < cols && c < static_cast<int>(line.size()); ++c) {
            if (line[c] != '@' && line[c] != 'T') map[r * cols + c] = 0;
        }
    }
    LaneField lf;
    lf.build(rows, cols, map, path, /*log=*/true);
    return lf.stats().connectivity_ok ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 1) return run_on_map_file(argv[1]);
    test_gate_default_off();
    test_one_wide_corridors_alternate();
    test_one_wide_vertical_corridors();
    test_wide_passage_split();
    test_odd_width_middle_neutral();
    test_cavern_neutral();
    test_connectivity_and_weight_domain();
    test_determinism();
    test_against_penalty_env();
    test_ship_penalty_default();
    std::printf("lane_field_test: ok\n");
    return 0;
}
