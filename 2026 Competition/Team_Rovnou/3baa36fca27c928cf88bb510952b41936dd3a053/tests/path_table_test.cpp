#include <algorithm>
#include <cassert>
#include <cstdio>
#include <vector>

#include "constraint_table.h"
#include "path_table.h"

namespace L = DPFork::Lacam;
using DPFork::WLns::Path;
using DPFork::WLns::PathTable;
using DPFork::WLns::ConstraintTable;

static Path make_path(std::initializer_list<int> locs, int ori) {
    Path p;
    for (int loc : locs) p.push_back(L::State{loc, ori});
    return p;
}

static bool contains(const std::vector<int>& values, int target) {
    return std::find(values.begin(), values.end(), target) != values.end();
}

static void test_vertex_and_delete_are_incremental() {
    L::Grid g = L::Grid::open(2, 3);
    PathTable table;
    table.reset(g, 2, 3);

    const Path a0 = make_path({0, 1, 2}, 0);
    const Path a1 = make_path({3, 1, 5}, 0);
    table.insert_path(0, a0);
    assert(table.vertex_count(1, 1) == 1);
    assert(table.total_conflicts() == 0);

    table.insert_path(1, a1);
    assert(table.vertex_count(1, 1) == 2);
    assert(table.total_conflicts() == 1);
    auto agents = table.conflicting_agents(a1, 1);
    assert(contains(agents, 0));

    table.delete_path(1, a1);
    assert(table.vertex_count(1, 1) == 1);
    assert(table.total_conflicts() == 0);
    table.clear();
    assert(table.vertex_count(1, 1) == 0);
    assert(table.total_conflicts() == 0);
    std::printf("  path_table vertex/delete/touched-clear: OK\n");
}

static void test_swap_constraints() {
    L::Grid g = L::Grid::open(1, 3);
    PathTable table;
    table.reset(g, 1, 2);

    const Path east = make_path({0, 1}, 0);
    const Path west = make_path({1, 0}, 2);
    table.insert_path(0, east);
    assert(table.opposing_edge_count(0, 1, 0) == 1);
    assert(table.path_conflicts(west) == 1);
    table.insert_path(1, west);
    assert(table.total_conflicts() == 1);

    ConstraintTable constraints(table);
    assert(constraints.constrained_vertex(1, 1));
    assert(constraints.constrained_move(0, 1, 0));
    table.delete_path(1, west);
    table.delete_path(0, east);
    assert(table.total_conflicts() == 0);
    std::printf("  path_table swap/constraint lookup: OK\n");
}

int main() {
    test_vertex_and_delete_are_incremental();
    test_swap_constraints();
    std::printf("path_table: all OK\n");
    return 0;
}
