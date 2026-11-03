// RED-first tests for the region heat instrument (PR-F5a).
//
// planviz on random-64-64-10 shows the fleet sucked into the middle of the map.
// `LORR_ROVNOU_EXEC_COMPAT` cannot fix that: it refuses moves the executor would
// delete, it does not choose a different route. Before pricing anything we must
// be able to say, in numbers, that the centre is the problem.
//
// One correction to the obvious framing: in STEADY STATE inflow == outflow by
// conservation -- occupancy cannot rise forever. Accumulation is a transient.
// The load-bearing measures are therefore DENSITY (agents per free cell) and
// what the agents inside are doing (frozen / advancing), with inflow-outflow
// kept as the transient and asymmetry diagnostic.
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

#include "../core/grid.h"
#include "../telemetry/heat.h"

using namespace rovnou;

namespace {

Grid parse(const std::string& body) {
    Grid g;
    assert(Grid::parse(body, g));
    return g;
}

Grid open_map(int rows, int cols) {
    std::string body;
    for (int r = 0; r < rows; ++r) body += std::string(static_cast<size_t>(cols), '.') + "\n";
    return parse("type o\nheight " + std::to_string(rows) + "\nwidth " +
                 std::to_string(cols) + "\nmap\n" + body);
}

void centre_box_is_the_middle_third_and_symmetric() {
    const Grid g = open_map(64, 64);
    HeatMap h;
    h.build(g);
    // 64/3 = 21 -> rows [21, 43), which leaves 21 outside on each side.
    assert(h.region().r0 == 21 && h.region().r1 == 43);
    assert(h.region().c0 == 21 && h.region().c1 == 43);
    assert(!h.inside(g.at(20, 30)) && h.inside(g.at(21, 30)));
    assert(h.inside(g.at(42, 30)) && !h.inside(g.at(43, 30)));
    assert(h.free_cells_inside() == 22 * 22);
}

// Walls inside the box are not capacity.
void density_divides_by_free_cells_not_area() {
    const Grid g = parse(
        "type o\nheight 3\nwidth 3\nmap\n"
        "...\n"
        ".@.\n"
        "...\n");
    HeatMap h;
    h.build(g);
    assert(h.region().r0 == 1 && h.region().r1 == 2);  // 3/3 = 1 -> [1,2)
    assert(h.free_cells_inside() == 0 && "the only centre cell is a wall");
    assert(h.stats(0).density == 0.0 && "no capacity => no division by zero");
}

void inflow_and_outflow_count_boundary_crossings_only() {
    const Grid g = open_map(9, 9);  // centre rows/cols [3, 6)
    HeatMap h;
    h.build(g);
    const std::vector<char> active(4, 1);
    const std::vector<Cell> prev = {g.at(0, 0), g.at(4, 4), g.at(4, 4), g.at(0, 0)};
    const std::vector<Cell> cur = {g.at(3, 3), g.at(0, 0), g.at(4, 5), g.at(1, 1)};
    //                              in            out         stay-in    stay-out
    h.observe(prev, cur, active, nullptr, nullptr);
    const HeatStats s = h.stats(0);
    assert(s.inflow == 1 && s.outflow == 1);
    assert(s.occupancy == 2);  // agents 0 and 2 are inside now
}

void parked_agents_are_not_occupancy() {
    const Grid g = open_map(9, 9);
    HeatMap h;
    h.build(g);
    const std::vector<char> active = {1, 0};
    const std::vector<Cell> prev = {g.at(4, 4), g.at(4, 4)};
    const std::vector<Cell> cur = {g.at(4, 4), g.at(4, 4)};
    h.observe(prev, cur, active, nullptr, nullptr);
    assert(h.stats(0).occupancy == 1);
}

// Frozen-inside and advancing-inside separate "the centre is full" from
// "the centre is jammed".
void inside_agents_are_split_by_what_they_do() {
    const Grid g = open_map(9, 9);
    HeatMap h;
    h.build(g);
    const std::vector<char> active(3, 1);
    const std::vector<Cell> prev = {g.at(4, 4), g.at(4, 5), g.at(0, 0)};
    const std::vector<Cell> cur = prev;
    using Row = std::vector<ActionKind>;
    const std::vector<Row> actions = {
        {ActionKind::kWait, ActionKind::kWait},        // frozen, inside
        {ActionKind::kForward, ActionKind::kWait},     // advancing, inside
        {ActionKind::kWait, ActionKind::kWait},        // frozen, OUTSIDE
    };
    const std::vector<char> demoted = {1, 0, 1};
    h.observe(prev, cur, active, &actions, &demoted);
    const HeatStats s = h.stats(0);
    assert(s.frozen_inside == 1);
    assert(s.forward_inside == 1);
    assert(s.demoted_inside == 1 && "the outside demotion is not the centre's");
}

// Hot cells accumulate across calls and tie-break deterministically by cell id.
void top_cells_are_deterministic() {
    const Grid g = open_map(9, 9);
    HeatMap h;
    h.build(g);
    const std::vector<char> active(2, 1);
    for (int i = 0; i < 3; ++i)
        h.observe({g.at(4, 4), g.at(4, 5)}, {g.at(4, 4), g.at(4, 5)}, active,
                  nullptr, nullptr);
    h.observe({g.at(4, 4), g.at(4, 4)}, {g.at(4, 4), g.at(4, 4)}, active,
              nullptr, nullptr);

    const HeatStats s = h.stats(2);
    assert(s.top_cells.size() == 2);
    assert(s.top_cells[0].first == g.at(4, 4) && s.top_cells[0].second == 5);
    assert(s.top_cells[1].first == g.at(4, 5) && s.top_cells[1].second == 3);

    HeatMap h2;
    h2.build(g);
    for (int i = 0; i < 3; ++i)
        h2.observe({g.at(4, 4), g.at(4, 5)}, {g.at(4, 4), g.at(4, 5)}, active,
                   nullptr, nullptr);
    h2.observe({g.at(4, 4), g.at(4, 4)}, {g.at(4, 4), g.at(4, 4)}, active,
               nullptr, nullptr);
    assert(h2.stats(2).top_cells == s.top_cells);
}

// The claim this instrument must be able to REFUTE: "agents accumulate in the
// centre". Conservation says a steady state has inflow == outflow, so a run
// that only ever reports inflow > outflow is measuring a transient (or a leak).
void steady_state_conserves_flow() {
    const Grid g = open_map(9, 9);
    HeatMap h;
    h.build(g);
    const std::vector<char> active(1, 1);
    h.observe({g.at(0, 0)}, {g.at(4, 4)}, active, nullptr, nullptr);  // in
    h.observe({g.at(4, 4)}, {g.at(0, 0)}, active, nullptr, nullptr);  // out
    const HeatStats s = h.stats(0);
    assert(s.inflow == 0 && s.outflow == 1 && "per-call values");
    assert(s.inflow_total == 1 && s.outflow_total == 1 && "conserved");
    assert(s.occupancy == 0);
}

}  // namespace

int main() {
    centre_box_is_the_middle_third_and_symmetric();
    density_divides_by_free_cells_not_area();
    inflow_and_outflow_count_boundary_crossings_only();
    parked_agents_are_not_occupancy();
    inside_agents_are_split_by_what_they_do();
    top_cells_are_deterministic();
    steady_state_conserves_flow();
    std::puts("heat_test ok");
    return 0;
}
