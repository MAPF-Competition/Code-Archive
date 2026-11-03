#pragma once
// ============================================================================
// arena_maps.h -- instance matrix (inline string maps) + deterministic task
// and start-state generators for the planner arena.
//
// Maps ('.' walkable, '@' wall; parsed by arena_grid.h parse_grid):
//   open8          8x8 fully open. Density sweeps = same map, vary the
//                  num_agents argument of make_start_states().
//   corridor_strip 6x40, three parallel 1-wide horizontal corridors joined by
//                  sparse, offset crossings -- the head-on / wedge "stuck"
//                  archetype (arena_types.h V2/V4).
//   mini_warehouse 24x40, 2x4 shelf blocks, 1-wide aisles every 3rd row and
//                  every 5th column plus a border ring.
//   maze16         16x16 recursive-backtracker maze (fixed offline seed) with
//                  six loop openings so detours exist.
// All four maps are single connected components (verified offline AND
// assertable at runtime via grid_connected()).
//
// Determinism (arena_types.h frozen stream ids):
//   stream 1 = task generation, stream 2 = start states. TaskStream further
//   splits stream 1 per agent (split_seed(task_master, agent)) so agent i's
//   k-th task is IDENTICAL across planners regardless of completion order --
//   required for paired-seed comparisons and consistent with the contract's
//   "agent i always works its own pre-generated task chain" scope decision.
//   All uniform draws go through delay_duration_draw(), the arena's only
//   sanctioned raw-mt19937 uniform-int primitive (cross-stdlib determinism).
// ============================================================================

#include <cassert>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include "arena_grid.h"
#include "arena_types.h"

namespace arena {

// ----------------------------------------------------------------------------
// Inline string maps
// ----------------------------------------------------------------------------
inline const char* open8_text() {
    return "........\n"
           "........\n"
           "........\n"
           "........\n"
           "........\n"
           "........\n"
           "........\n"
           "........\n";
}

// Corridor rows 0/2/4 are full-width 1-wide lanes; wall rows 1/3 have sparse
// crossings at offset columns (7,26 and 13,33) forcing long shared detours;
// row 5 is solid wall (keeps the 6x40 footprint).
inline const char* corridor_strip_text() {
    return "........................................\n"
           "@@@@@@@.@@@@@@@@@@@@@@@@@@.@@@@@@@@@@@@@\n"
           "........................................\n"
           "@@@@@@@@@@@@@.@@@@@@@@@@@@@@@@@@@.@@@@@@\n"
           "........................................\n"
           "@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@\n";
}

// 24x40: walkable iff border, row % 3 == 0, or col % 5 == 0 (generated
// offline from that formula; connectivity verified: 495/495 cells reachable).
inline const char* mini_warehouse_text() {
    return "........................................\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           "........................................\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           "........................................\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           "........................................\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           "........................................\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           "........................................\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           "........................................\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           "........................................\n"
           ".@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@@.@@@.\n"
           "........................................\n";
}

// Recursive-backtracker maze (offline python seed 7) + 6 loop openings.
// Connectivity verified offline: 133/133 walkable cells reachable.
inline const char* maze16_text() {
    return "@@@@@@@@@@@@@@@@\n"
           "@.............@.\n"
           "@@@.@@@@@.@@@.@.\n"
           "@.@.....@.@.@.@.\n"
           "@.@@@@@...@.@.@.\n"
           "@.......@.@.@.@.\n"
           "@@@.@@@.@.@.@.@.\n"
           "@...@.....@.....\n"
           "@.@.@..@@.@@@@@.\n"
           "@.@.@...@...@.@.\n"
           "@.@.@@@.@.@.@...\n"
           "@.@.@...@.@.@...\n"
           "@.@.@.@@@.@.@.@@\n"
           "@.@.@.@...@.@.@.\n"
           "@.@@@.@@@@@.@.@.\n"
           "@...........@...\n";
}

// ----------------------------------------------------------------------------
// Instance matrix
// ----------------------------------------------------------------------------
struct InstanceDef {
    const char* name;
    const char* map_text;
    int suggested_agents;  // a sensible default; density sweeps override it
};

inline const std::vector<InstanceDef>& instance_matrix() {
    static const std::vector<InstanceDef> defs = {
        {"open8", open8_text(), 8},
        {"corridor_strip", corridor_strip_text(), 10},
        {"mini_warehouse", mini_warehouse_text(), 40},
        {"maze16", maze16_text(), 12},
    };
    return defs;
}

inline Grid make_instance_grid(const std::string& name) {
    for (const InstanceDef& d : instance_matrix()) {
        if (name == d.name) return parse_grid(d.map_text);
    }
    assert(false && "make_instance_grid: unknown instance name");
    return Grid{};
}

// ----------------------------------------------------------------------------
// Walkable-cell collection (shared by generators)
// ----------------------------------------------------------------------------
inline std::vector<int> walkable_cells(const Grid& g) {
    std::vector<int> cells;
    cells.reserve(static_cast<size_t>(g.size()));
    for (int loc = 0; loc < g.size(); ++loc) {
        if (g.walkable(loc)) cells.push_back(loc);  // ascending: deterministic
    }
    return cells;
}

// ----------------------------------------------------------------------------
// Lifelong task stream
// ----------------------------------------------------------------------------
// next_task(agent) reveals agent's next errand chain: 2-3 errands, each drawn
// uniformly over ALL walkable cells (duplicates allowed -- the sim charges
// one tick per duplicate consecutive errand, see contract sec. 1f). Tasks are
// revealed only on completion (the sim calls next_task when the previous task
// finishes), but the per-agent rng substream makes the k-th task of agent i
// invariant across planners and completion orders.
class TaskStream {
public:
    TaskStream(const Grid& grid, std::uint64_t master_seed, int num_agents)
        : walkable_(walkable_cells(grid)) {
        assert(!walkable_.empty() && "TaskStream: map has no walkable cells");
        assert(num_agents > 0);
        const std::uint64_t task_master = split_seed(master_seed, 1);  // stream 1
        rngs_.reserve(static_cast<size_t>(num_agents));
        for (int i = 0; i < num_agents; ++i) {
            // Per-agent substream of the frozen task stream (see file header).
            // mt19937 seeding uses the value mod 2^32 (standard); mask
            // explicitly so the dropped bits are documented, not accidental.
            rngs_.emplace_back(static_cast<std::uint32_t>(
                split_seed(task_master, static_cast<std::uint64_t>(i))));
        }
    }

    Task next_task(int agent) {
        assert(agent >= 0 && agent < static_cast<int>(rngs_.size()));
        std::mt19937& rng = rngs_[static_cast<size_t>(agent)];
        Task t;
        t.task_id = next_id_++;
        t.next_idx = 0;
        const int n_errands = 2 + delay_duration_draw(rng, 0, 1);  // 2 or 3
        t.errands.reserve(static_cast<size_t>(n_errands));
        const int hi = static_cast<int>(walkable_.size()) - 1;
        for (int k = 0; k < n_errands; ++k) {
            t.errands.push_back(
                walkable_[static_cast<size_t>(delay_duration_draw(rng, 0, hi))]);
        }
        return t;
    }

private:
    std::vector<std::mt19937> rngs_;  // one substream per agent
    std::vector<int> walkable_;
    int next_id_ = 0;  // ids are revelation-ordered; identity only, not normative
};

// ----------------------------------------------------------------------------
// Start states
// ----------------------------------------------------------------------------
// Distinct uniform walkable cells (rejection sampling, deterministic draw
// order) + uniform orientation, from frozen stream 2. counter = 0,
// current_action = NA, delay_remaining = 0 (contract: runs start at an
// episode boundary with everyone idle).
inline std::vector<AgentState> make_start_states(const Grid& grid,
                                                 int num_agents,
                                                 std::uint64_t master_seed) {
    const std::vector<int> cells = walkable_cells(grid);
    assert(num_agents > 0 &&
           num_agents <= static_cast<int>(cells.size()) &&
           "make_start_states: more agents than walkable cells");
    std::mt19937 rng(static_cast<std::uint32_t>(split_seed(master_seed, 2)));
    std::vector<std::uint8_t> taken(cells.size(), 0);
    std::vector<AgentState> states;
    states.reserve(static_cast<size_t>(num_agents));
    const int hi = static_cast<int>(cells.size()) - 1;
    for (int i = 0; i < num_agents; ++i) {
        int idx = delay_duration_draw(rng, 0, hi);
        while (taken[static_cast<size_t>(idx)] != 0) {
            idx = delay_duration_draw(rng, 0, hi);  // rejection: deterministic
        }
        taken[static_cast<size_t>(idx)] = 1;
        AgentState s;
        s.loc = cells[static_cast<size_t>(idx)];
        s.ori = delay_duration_draw(rng, 0, 3);
        s.counter = 0;
        s.current_action = NA;
        s.delay_remaining = 0;
        states.push_back(s);
    }
    return states;
}

}  // namespace arena
