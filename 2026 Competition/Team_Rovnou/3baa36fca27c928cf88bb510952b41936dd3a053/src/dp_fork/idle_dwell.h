#pragma once
// ============================================================================
// PER-MAP IDLE-AGENT DWELL DISPERSAL (LORR_IDLE_DWELL, default OFF — R3).
//
// Problem (verified on room-64-64-16 / room-example_150): cap_agents caps the
// active fleet (room cap=100); the surplus agents (id >= cap) are permanently
// idle and park at their SPAWN cell, because the planner sets their dummy_goal
// to start_states[i].location (planner.cpp:122) and an agent already on its
// goal ranks WAIT best forever (pibt.cpp). Those motionless "movable obstacles"
// sit in the room INTERIORS that the active fleet must flow through (door ->
// interior -> door), so they fragment the free space and worsen the one-wide
// door congestion. The user's principle: an idle robot must NOT dwell where it
// blocks the passages / flow.
//
// Fix (Policy B): for an idle agent, pick a dwell cell that is
//   (1) NOT a 1-wide passage/door cell,
//   (2) at least `clearance` cells away from any passage, and
//   (3) as PERIPHERAL as possible (maximally wall-adjacent => out of the
//       central door-to-door flow),
// spread across agents (a per-agent hash) so 50 idle agents do not pile onto
// one corner. The dwell cell becomes the agent's dummy_goal, so it paths there
// ONCE and then dwells — preserving the proven cap "parked obstacle" benefit
// (+46.75 tasks, room 4-seed A/B) while moving the obstacle OUT of the flow.
//
// PER-MAP (R3): this ships OFF on EVERY map. MapConfig.idle_dwell is the per-
// map default (false everywhere until a room A/B flips it); LORR_IDLE_DWELL is
// the three-state env override (on/1 -> on, off/0 -> off, unset -> map default)
// — the GlobalAssign / Congestion gate precedent. It must never apply to maps
// other than the one a measured A/B validates (the user's explicit constraint:
// a global idle policy can hurt other maps).
//
// Pure, deterministic, header-only geometry over a 0=free/non-0=blocked map
// vector (no SharedEnv, no RNG, no wall clock — R5). Out-of-bounds neighbours
// count as walls. Unit tested standalone by tests/idle_dwell_test.cpp.
// ============================================================================

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace DPFork {
namespace IdleDwell {

// ----------------------------------------------------------------- gates -----

// Cached env override (R5: read once): unset -> 0, on/1 -> +1, off/0 -> -1.
inline int env_override() {
    static const int v = [] {
        const char* p = std::getenv("LORR_IDLE_DWELL");
        if (p == nullptr) return 0;
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return -1;
        return 0;
    }();
    return v;
}

// Per-map default (MapConfig.idle_dwell), set at planner init BEFORE the
// [Knobs] banner reads enabled(). Ships false on every map (R3).
inline bool& map_default() {
    static bool d = false;
    return d;
}

// THE single gate (R2): env override wins, else the per-map default.
inline bool enabled() {
    const int o = env_override();
    return o != 0 ? (o > 0) : map_default();
}

// Minimum cells an idle dwell cell must keep clear of any passage. Env override
// LORR_IDLE_DWELL_CLEAR (default 2). Read once.
inline int clearance() {
    static const int v = [] {
        const char* p = std::getenv("LORR_IDLE_DWELL_CLEAR");
        if (p == nullptr) return 2;
        const long x = std::strtol(p, nullptr, 10);
        return x < 0 ? 0 : static_cast<int>(x);
    }();
    return v;
}

// BFS search radius (cells) for a dwell target around the spawn. Env override
// LORR_IDLE_DWELL_RADIUS (default 12). Read once.
inline int radius() {
    static const int v = [] {
        const char* p = std::getenv("LORR_IDLE_DWELL_RADIUS");
        if (p == nullptr) return 12;
        const long x = std::strtol(p, nullptr, 10);
        return x < 1 ? 1 : static_cast<int>(x);
    }();
    return v;
}

// --------------------------------------------------------------- geometry ----

// Out-of-bounds counts as a wall (R: real maps have a wall border, but this
// keeps every accessor robust on hand-built test maps with no border).
inline bool cell_blocked(const std::vector<int>& map, int rows, int cols,
                         int r, int c) {
    if (r < 0 || r >= rows || c < 0 || c >= cols) return true;
    return map[static_cast<std::size_t>(r) * cols + c] != 0;
}

inline bool cell_free(const std::vector<int>& map, int rows, int cols,
                      int cell) {
    if (cell < 0 || cell >= rows * cols) return false;
    if (static_cast<int>(map.size()) < rows * cols) return false;
    return map[static_cast<std::size_t>(cell)] == 0;
}

// A 1-wide passage/door: a free cell pinched by walls on an opposite pair
// (both horizontal neighbours walls, or both vertical neighbours walls).
inline bool is_passage(const std::vector<int>& map, int rows, int cols,
                       int cell) {
    if (!cell_free(map, rows, cols, cell)) return false;
    const int r = cell / cols, c = cell % cols;
    const bool horiz = cell_blocked(map, rows, cols, r, c - 1) &&
                       cell_blocked(map, rows, cols, r, c + 1);
    const bool vert = cell_blocked(map, rows, cols, r - 1, c) &&
                      cell_blocked(map, rows, cols, r + 1, c);
    return horiz || vert;
}

// Count of blocked 4-neighbours (peripherality: 0 = open interior, 2 = room
// corner). Out-of-bounds counts as blocked.
inline int blocked_neighbors(const std::vector<int>& map, int rows, int cols,
                             int cell) {
    if (cell < 0 || cell >= rows * cols) return 0;
    const int r = cell / cols, c = cell % cols;
    return static_cast<int>(cell_blocked(map, rows, cols, r - 1, c)) +
           static_cast<int>(cell_blocked(map, rows, cols, r + 1, c)) +
           static_cast<int>(cell_blocked(map, rows, cols, r, c - 1)) +
           static_cast<int>(cell_blocked(map, rows, cols, r, c + 1));
}

// BFS distance (over free cells) to the nearest passage, capped at `cap`.
// Returns 0 if the cell itself is a passage, else the step count to the
// closest passage, or `cap` when none is within `cap` steps (>= cap = far).
inline int dist_to_passage(const std::vector<int>& map, int rows, int cols,
                           int cell, int cap) {
    if (!cell_free(map, rows, cols, cell)) return 0;
    if (is_passage(map, rows, cols, cell)) return 0;
    if (cap <= 0) return 0;
    const int n = rows * cols;
    std::vector<char> seen(static_cast<std::size_t>(n), 0);
    seen[static_cast<std::size_t>(cell)] = 1;
    std::vector<int> frontier{cell};
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};
    for (int d = 1; d <= cap; ++d) {
        std::vector<int> nxt;
        for (int v : frontier) {
            const int vr = v / cols, vc = v % cols;
            for (int k = 0; k < 4; ++k) {
                const int nr = vr + dr[k], nc = vc + dc[k];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                const int nb = nr * cols + nc;
                if (seen[static_cast<std::size_t>(nb)]) continue;
                seen[static_cast<std::size_t>(nb)] = 1;
                if (map[static_cast<std::size_t>(nb)] != 0) continue;  // wall
                if (is_passage(map, rows, cols, nb)) return d;
                nxt.push_back(nb);
            }
        }
        if (nxt.empty()) break;
        frontier.swap(nxt);
    }
    return cap;
}

// Deterministic spread hash over (agent_id, cell) — splits otherwise-equal
// dwell candidates across agents so they do not all pick the same corner.
inline std::uint32_t spread_key(int agent_id, int cell) {
    std::uint32_t x = static_cast<std::uint32_t>(agent_id) * 0x9E3779B1u ^
                      static_cast<std::uint32_t>(cell) * 0x85EBCA77u;
    x ^= x >> 16;
    x *= 0x7FEB352Du;
    x ^= x >> 15;
    x *= 0x846CA68Bu;
    x ^= x >> 16;
    return x;
}

// ----------------------------------------------------------- dwell target ----

// Choose an idle dwell cell for `agent_id` spawned at `spawn_cell`.
//
// Returns spawn_cell unchanged when: inputs are invalid, the spawn is not
// walkable, no eligible (non-passage, clearance-clear) cell exists within
// `radius`, or the spawn is ALREADY maximally peripheral among the eligible
// cells (minimal perturbation — never move what is already out of the flow).
// Otherwise returns the most-peripheral eligible cell, ties broken by the
// per-agent spread hash then by cell id (R5: deterministic).
inline int dwell_target(const std::vector<int>& map, int rows, int cols,
                        int agent_id, int spawn_cell, int clearance_cells = 2,
                        int search_radius = 12) {
    const int n = rows * cols;
    if (rows <= 0 || cols <= 0 || static_cast<int>(map.size()) < n)
        return spawn_cell;
    if (!cell_free(map, rows, cols, spawn_cell)) return spawn_cell;
    if (clearance_cells < 0) clearance_cells = 0;
    if (search_radius < 0) search_radius = 0;

    int best = -1, best_blocked = -1, max_blocked = -1;
    std::uint32_t best_key = 0;
    bool spawn_eligible = false;
    int spawn_blocked = -1;

    auto consider = [&](int cell) {
        if (is_passage(map, rows, cols, cell)) return;
        if (dist_to_passage(map, rows, cols, cell, clearance_cells) <
            clearance_cells)
            return;
        const int b = blocked_neighbors(map, rows, cols, cell);
        if (cell == spawn_cell) {
            spawn_eligible = true;
            spawn_blocked = b;
        }
        if (b > max_blocked) max_blocked = b;
        const std::uint32_t key = spread_key(agent_id, cell);
        const bool better =
            best < 0 || b > best_blocked ||
            (b == best_blocked &&
             (key < best_key || (key == best_key && cell < best)));
        if (better) {
            best = cell;
            best_blocked = b;
            best_key = key;
        }
    };

    std::vector<char> seen(static_cast<std::size_t>(n), 0);
    seen[static_cast<std::size_t>(spawn_cell)] = 1;
    std::vector<int> frontier{spawn_cell};
    consider(spawn_cell);
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};
    for (int depth = 0; depth < search_radius && !frontier.empty(); ++depth) {
        std::vector<int> nxt;
        for (int v : frontier) {
            const int vr = v / cols, vc = v % cols;
            for (int k = 0; k < 4; ++k) {
                const int nr = vr + dr[k], nc = vc + dc[k];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                const int nb = nr * cols + nc;
                if (seen[static_cast<std::size_t>(nb)]) continue;
                seen[static_cast<std::size_t>(nb)] = 1;
                if (map[static_cast<std::size_t>(nb)] != 0) continue;  // wall
                nxt.push_back(nb);
                consider(nb);
            }
        }
        frontier.swap(nxt);
    }

    if (best < 0) return spawn_cell;  // nothing eligible within radius
    if (spawn_eligible && spawn_blocked == max_blocked)
        return spawn_cell;  // already maximally peripheral — do not move it
    return best;
}

}  // namespace IdleDwell
}  // namespace DPFork
