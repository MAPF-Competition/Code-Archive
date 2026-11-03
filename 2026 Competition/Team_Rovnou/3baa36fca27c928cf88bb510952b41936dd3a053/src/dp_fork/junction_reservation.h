#pragma once
// ============================================================================
// src/dp_fork/junction_reservation.h -- space-time tile reservation at map
// junctions. NOVEL_ARCHITECTURE_PROPOSALS.md Section 5.2.
//
// Autonomous-Intersection-Management idea (Dresner & Stone, JAIR 2008): agents
// reserve (cell, time) tiles through an intersection so their crossings are
// ordered and conflict-free. Here the intersections are the degree>=3 free
// cells (where 3+ ways meet). Agents request the junction tiles on their
// planned path, in a fixed priority order; a request is GRANTED if the (cell,t)
// tile and the swap edge are still free, otherwise DENIED and the agent is HELD
// (its junction entry this tick becomes a WAIT).
//
// This respects the executor's acyclic invariant -- the failure mode that made
// BTPG passing-order reordering -74.8%. We never REORDER a committed plan: a
// denied agent only WAITs (always collision-safe), and grants follow a single
// total priority order, so no cycle of "A waits for B waits for A" can form.
// Booking a higher-priority agent's next `horizon` junction tiles ahead of time
// is what gives the reservation teeth over a bare one-tick PIBT priority: a
// lower-priority agent cannot cut into a junction another agent has claimed.
//
// Header-only, framework-independent (plain cell ids), unit-testable in
// isolation. The SharedEnvironment-facing driver lives in planner.cpp.
// ============================================================================

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <unordered_map>
#include <vector>

namespace DPFork {
namespace JuncReserve {

// LORR_JUNC_RESERVE=on|1 arms the scheduler. Default OFF => no gating.
inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_JUNC_RESERVE");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

// LORR_JUNC_HORIZON: how many future steps of each agent's path to reserve
// ahead (>=1). A longer horizon lets a claim hold a junction corridor.
inline int horizon() {
    static const int v = [] {
        const char* p = std::getenv("LORR_JUNC_HORIZON");
        if (p == nullptr || *p == '\0') return 8;
        const int n = std::atoi(p);
        return n >= 1 ? n : 8;
    }();
    return v;
}

// The degree>=3 free cells: the map's true junctions (intersections).
inline std::vector<std::uint8_t> junction_cells(
    int rows, int cols, const std::vector<std::uint8_t>& walk) {
    const int n = rows * cols;
    std::vector<std::uint8_t> j(n, 0);
    if (n <= 0 || static_cast<int>(walk.size()) != n) return j;
    for (int cell = 0; cell < n; ++cell) {
        if (!walk[cell]) continue;
        const int r = cell / cols, c = cell % cols;
        int deg = 0;
        if (c + 1 < cols && walk[cell + 1]) ++deg;
        if (c - 1 >= 0 && walk[cell - 1]) ++deg;
        if (r + 1 < rows && walk[cell + cols]) ++deg;
        if (r - 1 >= 0 && walk[cell - cols]) ++deg;
        if (deg >= 3) j[cell] = 1;
    }
    return j;
}

// A space-time reservation board: (cell, time) vertex tiles and undirected
// (cellA, cellB, time) swap edges, each ownable by at most one agent.
struct Board {
    std::unordered_map<long long, int> vertex;  // key(cell,t) -> agent
    std::unordered_map<long long, int> edge;    // key(edge,t) -> agent

    static long long vkey(int cell, int t) {
        return static_cast<long long>(cell) * 1024 + t;
    }
    static long long ekey(int a, int b, int t) {
        const int lo = a < b ? a : b, hi = a < b ? b : a;
        // pack (lo,hi,t); cells fit in 32 bits, t small.
        return (static_cast<long long>(lo) << 40) ^
               (static_cast<long long>(hi) << 12) ^ t;
    }

    // Reserve (cell,t) for `agent`. Granted if free or already held by the same
    // agent; denied if a different agent owns it.
    bool book_vertex(int agent, int cell, int t) {
        auto it = vertex.find(vkey(cell, t));
        if (it == vertex.end()) {
            vertex[vkey(cell, t)] = agent;
            return true;
        }
        return it->second == agent;
    }
    // Reserve the swap edge from->to at time t (blocks the opposite crossing).
    bool book_edge(int agent, int from, int to, int t) {
        if (from == to) return true;  // a wait crosses no edge
        auto it = edge.find(ekey(from, to, t));
        if (it == edge.end()) {
            edge[ekey(from, to, t)] = agent;
            return true;
        }
        return it->second == agent;
    }
};

struct Decision {
    std::vector<std::uint8_t> hold;  // per agent: 1 = must WAIT this tick
    int held = 0;                    // count of held agents
    int junction_entries = 0;        // agents whose next step enters a junction
};

// Decide which agents may enter a junction this tick.
//   is_junction : per-cell junction flag.
//   paths       : per-agent planned cell sequence (paths[i][0] = current cell;
//                 paths[i][t] = the cell it would occupy after t steps).
//   order       : agent ids in DESCENDING priority (highest first).
//   h           : reservation horizon (>=1).
// An agent is HELD iff its immediate next cell (paths[i][1]) is a junction and
// that tile / swap edge is already owned by a higher-priority agent. Granted
// agents book their next `h` junction tiles so lower-priority agents cannot cut
// in. Agents whose next step is not a junction are never held (free flow).
inline Decision schedule(const std::vector<std::uint8_t>& is_junction,
                         const std::vector<std::vector<int>>& paths,
                         const std::vector<int>& order, int h) {
    Decision d;
    const int n = static_cast<int>(paths.size());
    d.hold.assign(n, 0);
    if (h < 1) h = 1;
    Board board;
    for (const int a : order) {
        if (a < 0 || a >= n) continue;
        const std::vector<int>& p = paths[a];
        if (p.size() < 2) continue;  // no move planned
        const int steps = std::min(h, static_cast<int>(p.size()) - 1);
        // Immediate step: gate junction entry by priority.
        const int next = p[1];
        if (next >= 0 && next < static_cast<int>(is_junction.size()) &&
            is_junction[next]) {
            ++d.junction_entries;
            const bool okv = board.book_vertex(a, next, 1);
            const bool oke = board.book_edge(a, p[0], next, 1);
            if (!okv || !oke) {
                d.hold[a] = 1;
                ++d.held;
                continue;  // held: reserve nothing further this tick
            }
        }
        // Look ahead: book this agent's future junction tiles so its claim
        // holds the corridor. A future conflict does not hold it THIS tick (its
        // immediate step is already granted); it just stops booking further.
        for (int t = 2; t <= steps; ++t) {
            const int cell = p[t];
            if (cell < 0 || cell >= static_cast<int>(is_junction.size()) ||
                !is_junction[cell])
                continue;
            const bool okv = board.book_vertex(a, cell, t);
            const bool oke = board.book_edge(a, p[t - 1], cell, t);
            if (!okv || !oke) break;  // corridor ahead is claimed; stop booking
        }
    }
    return d;
}

}  // namespace JuncReserve
}  // namespace DPFork
