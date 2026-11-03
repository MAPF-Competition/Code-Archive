#pragma once
// The OFFICIAL simulator, used as the oracle for every ATLAS differential test.
//
// ATLAS's whole bet is that planner and executor can share the simulator's own
// action-tube geometry. That bet is only checkable against the real thing, so
// these tests compile `src/ActionModel.cpp` in directly rather than describing
// its behaviour in prose. When the organizers change it, the tests break -- and
// that is the point.
//
// Two accommodations are needed and no more:
//   * `Logger::log_warning` is stubbed. ActionModel calls it when it forces an
//     agent to wait; linking the real one drags in boost::log for no benefit.
//     We never install a logger, so the stub is never reached.
//   * `Grid` has no constructor but `Grid(filename)`, so `make_grid` writes a
//     movingai map to a temp file. `rows/cols/map` are public afterwards.
//
// Include this in exactly ONE translation unit per test binary: it pulls in
// ActionModel.cpp, whose anonymous-namespace helpers (moving_boxes_collide,
// BoxMotion, ...) then become visible to the test -- that is deliberate, it is
// how a differential test reaches the real primitive instead of a copy.
#include <unistd.h>   // getpid -- the fixture path must be private to this process

#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "../../../src/ActionModel.cpp"

void Logger::log_warning(std::string) {}
void Logger::log_warning(std::string, int) {}

namespace atlas_test {

// Writes `body` (movingai rows, '.'=free '@'=wall) to `path` and loads it.
//
// THE PATH IS MADE PRIVATE TO THIS PROCESS, and that is not tidiness. Every caller passes a FIXED
// name under /tmp ("/tmp/atlas_cap_contract2.map"), and this repository routinely has two agent
// sessions running the same suite at once. Two processes then write and read the SAME file: one
// truncates it while the other is parsing, boost's tokenizer dereferences an iterator over a line
// that is suddenly empty, and the run dies on `Assertion failed: (valid_)` inside a test whose seed
// is a compile-time constant. MEASURED: aborts twice under `make -C atlas test`, then 30/30 clean
// in isolation and 12/12 clean under ASan -- the signature of a collision, not of a bug in the code
// under test. A contract suite that can abort because a NEIGHBOUR ran is not a gate; it is a coin
// flip that occasionally deletes an afternoon.
inline Grid make_grid(const std::string& body, int rows, int cols,
                      const std::string& path) {
    const std::string mine =
        path + "." + std::to_string(static_cast<long long>(::getpid()));
    std::ofstream f(mine);
    f << "type octile\nheight " << rows << "\nwidth " << cols << "\nmap\n"
      << body;
    f.close();
    Grid g(mine);
    std::remove(mine.c_str());   // the fixture is consumed; leave no litter to collide with
    return g;
}

// A robot at `loc` facing `ori`, idle, with an action duration of `d` ticks.
inline State state_at(int loc, int ori, int d) {
    State s;
    s.location = loc;
    s.timestep = 0;
    s.orientation = ori;
    s.counter = Counter(d);
    s.current_action = Action::NA;
    return s;
}

// Mid-action: `count` ticks of `act` already elapsed (0 < count < d).
inline State state_midaction(int loc, int ori, int d, Action act, int count) {
    State s = state_at(loc, ori, d);
    s.current_action = act;
    s.counter.count = count;
    return s;
}

// `ActionModelWithRotate::step` REWRITES `actions` in place with what it
// actually let each agent do, and prints a line per forced wait. Capture both.
struct Decision {
    std::vector<Action> decided;   // what the simulator permitted
    std::vector<State> next;       // resulting states
    std::vector<char> waited;      // 1 where a non-W request became W
    std::string chatter;           // the simulator's stdout, for cycle reasons
};

inline Decision official_step(ActionModelWithRotate& model,
                              const std::vector<State>& prev,
                              std::vector<Action> requested, int timestep = 0) {
    Decision d;
    std::ostringstream sink;
    std::streambuf* saved = std::cout.rdbuf(sink.rdbuf());
    d.next = model.step(prev, requested, timestep);
    std::cout.rdbuf(saved);
    d.decided = requested;   // step() overwrote it
    d.waited = model.get_wait_agents();
    d.chatter = sink.str();
    return d;
}

// The tick-start OCCUPANCY rule: a forward may GO only when its target cell is
// currently unoccupied. This is what `default_executor.cpp::mcp` degenerates to
// on a tick-start snapshot, and it is the head-only tax we are measuring.
//
// It is an APPROXIMATION of `mcp`, not a copy. `mcp` consults `tpg[next]`, the
// PLANNED visiting order, so on a cell two robots contest it serialises them by
// plan order. This function does not model the plan, so it over-permits the
// contested wedge (both robots read the target as free). It agrees with `mcp`
// exactly on the cases the tax is measured over -- trains and frozen leaders --
// and `official_contract_test` pins the divergence so nobody mistakes this for
// the executor.
inline std::vector<char> next_cell_free_go(const std::vector<State>& prev,
                                           const std::vector<Action>& requested,
                                           int cols) {
    const int moves[4] = {1, cols, -1, -cols};
    std::vector<char> occupied_next(prev.size(), 0);
    std::vector<char> go(prev.size(), 0);
    for (std::size_t i = 0; i < prev.size(); ++i) {
        if (requested[i] != Action::FW) {
            go[i] = 1;  // rotations and waits always "go" (they stay put)
            continue;
        }
        const int next = prev[i].location + moves[prev[i].orientation];
        bool blocked = false;
        for (std::size_t j = 0; j < prev.size(); ++j) {
            if (j != i && prev[j].location == next) blocked = true;
        }
        go[i] = blocked ? 0 : 1;
    }
    (void)occupied_next;
    return go;
}

}  // namespace atlas_test
