// Regression lock for the maze LANES ship (commit 34717a2, remote +2.49%).
//
// maze ships directed lanes at the SOFT dose penalty=10. The danger is the
// kAgainstShip=100 default that `lanes=true` would otherwise trigger: maze has
// 31 truly 1-wide cells whose one-way edges disconnect the graph once the
// against-penalty exceeds kAgainst=10, so the connectivity self-check fails and
// the whole field resets to neutral = INERT — the +2.49% silently vanishes with
// no compile/test failure. This locks the empirically-verified behaviour:
//   penalty=10  -> conn=ok,  lanes engaged
//   penalty=100 -> conn=FAIL, field inert (no surviving against-lanes)
// so any future edit that raises maze's lane dose (or weakens the soft-dose pin)
// is caught here, not in production. argv[1] = path to maze-32-32-2.map.
#include "../src/dp_fork/lane_field.h"

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

using DPFork::LaneField;

namespace {
struct FakeEnv {
    int rows = 0, cols = 0;
    std::vector<int> map;  // 0 = free, 1 = obstacle
};
struct FakeCfg {
    const char* name = "maze";
    bool lanes = true;     // map-default ON (mirrors with_lanes(...))
    int lanes_penalty = 0;
};

FakeEnv load_map(const char* path) {
    std::ifstream f(path);
    std::string line;
    int h = 0, w = 0;
    std::getline(f, line);                 // type octile
    std::getline(f, line); std::sscanf(line.c_str(), "height %d", &h);
    std::getline(f, line); std::sscanf(line.c_str(), "width %d", &w);
    std::getline(f, line);                 // map
    FakeEnv env;
    env.rows = h; env.cols = w;
    env.map.assign(static_cast<size_t>(h) * w, 1);
    for (int r = 0; r < h; ++r) {
        std::getline(f, line);
        for (int c = 0; c < w && c < static_cast<int>(line.size()); ++c)
            if (line[c] == '.') env.map[r * w + c] = 0;
    }
    return env;
}

bool any_against(const LaneField& lf, int cells) {
    for (int cell = 0; cell < cells; ++cell)
        for (int d = 0; d < 4; ++d)
            if (lf.weight(cell, d) != LaneField::kOk) return true;
    return false;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) { std::fprintf(stderr, "usage: %s <maze.map>\n", argv[0]); return 2; }
    FakeEnv env = load_map(argv[1]);
    if (env.rows != 32 || env.cols != 32) {
        std::fprintf(stderr, "bad maze map %dx%d\n", env.rows, env.cols); return 2;
    }
    const int cells = env.rows * env.cols;

    // Soft dose 10 (the shipped, validated config): field engages, conn ok.
    FakeCfg cfg10; cfg10.lanes_penalty = 10;
    LaneField lf10; lf10.init(&env, cfg10);
    if (!lf10.stats().connectivity_ok) {
        std::fprintf(stderr, "FAIL: maze lanes penalty=10 conn not ok\n"); return 1;
    }
    if (!any_against(lf10, cells)) {
        std::fprintf(stderr, "FAIL: maze lanes penalty=10 produced no against-lanes (inert)\n");
        return 1;
    }

    // Ship default 100 (the TRAP): disconnects -> conn FAIL -> field reset to
    // neutral -> inert. This is exactly why maze pins penalty=10.
    FakeCfg cfg100; cfg100.lanes_penalty = 100;
    LaneField lf100; lf100.init(&env, cfg100);
    if (lf100.stats().connectivity_ok) {
        std::fprintf(stderr, "FAIL: maze lanes penalty=100 unexpectedly conn ok "
                             "(trap assumption broken — re-check the soft-dose pin)\n");
        return 1;
    }
    if (any_against(lf100, cells)) {
        std::fprintf(stderr, "FAIL: maze lanes penalty=100 left against-lanes "
                             "(field not reset to neutral after conn FAIL)\n");
        return 1;
    }

    std::printf("maze_lanes_trap: OK (penalty=10 engaged conn=ok; penalty=100 conn=FAIL inert)\n");
    return 0;
}
