#pragma once
// Room-zone affinity for the CUSTOM task scheduler (LORR_ZONE, default OFF).
//
// Motivation (docs/ROOM_ZONE_PLAN.md). room-64-64-16 is DOOR/CAP-limited: 42
// one-wide doors are the throughput ceiling, and per-1k throughput decays as
// the doors saturate. Phase 0 measured intra_room_rate = 7.1% (only 97/1375
// tasks keep both errands in one room), so full confinement ("pure") is
// physically impossible — 93% of tasks span two rooms and MUST cross a door.
// The viable lever is the softened form: charge the ASSIGNMENT cost for the
// door crossings on the approach leg (agent -> first errand), so a task whose
// first errand sits in the agent's current room is preferred over one that
// forces extra door transits just to start. This trims wasted door traffic
// without changing which tasks get done (the errand->errand crossings are
// fixed by the task and independent of the agent).
//
// This header is pure geometry: it depends only on (rows, cols, map) where
// map[r*cols+c]==0 means free, nonzero means blocked. The SharedEnvironment /
// Task glue lives in src/TaskScheduler.cpp. Built ONCE at scheduler
// initialize(), immutable afterwards (never per-window — mirrors idle_dwell.h
// and lane_field.h; avoids the map-sized-structure-per-window failure class).
//
// Gate: LORR_ZONE = off | affinity  (pure dropped by the Phase 0 gate).
//       LORR_ZONE_LAMBDA = door-crossing weight in h-step units (default 32).
// OFF is byte-identical: approach_penalty() returns 0 and nothing is built.

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iostream>
#include <vector>

namespace DPFork {

class RoomZones {
public:
    enum class Mode { kOff, kAffinity };

    // Process-start gate, read once and cached. Default OFF on every map (R3).
    // "pure" is intentionally NOT accepted: the Phase 0 gate dropped it
    // (intra_room_rate 7.1% < 10%). Any unrecognized value maps to OFF.
    static Mode mode() {
        static const Mode m = [] {
            const char* p = std::getenv("LORR_ZONE");
            if (p != nullptr && std::strcmp(p, "affinity") == 0)
                return Mode::kAffinity;
            return Mode::kOff;
        }();
        return m;
    }
    static bool enabled() { return mode() != Mode::kOff; }

    // Door-crossing cost weight (h-step units). Env override, default 32.
    static int lambda() {
        static const int w = [] {
            const char* p = std::getenv("LORR_ZONE_LAMBDA");
            if (p == nullptr || *p == '\0') return 32;
            char* end = nullptr;
            const long v = std::strtol(p, &end, 10);
            return (end != p && v >= 0) ? static_cast<int>(v) : 32;
        }();
        return w;
    }

    // --- Door-wait penalty gate (planner/PIBT side) ---------------------------
    // Heavily penalize STANDING STILL on or next to a 1-wide door so an agent
    // never stalls the same-direction queue at the chokepoint: it must commit
    // through (PIBT priority inheritance then pushes any blocker) rather than
    // wait. Soft-additive at the ranking layer (the wait successor stays in the
    // candidate list) so an agent with no legal move still waits -> no deadlock.
    //
    // Three-state gate like idle_dwell/local_phi: an explicit LORR_DOOR_WAIT env
    // wins in both directions; otherwise the per-map pin (room only, set by the
    // planner from MapConfig) decides; default OFF everywhere else. This MUST be
    // per-map: maze/warehouse have 1-wide cells everywhere, so applying it there
    // would churn the whole map. It is a room-signature lever.
    static bool& door_wait_map_default() {
        static bool d = false;
        return d;
    }
    static bool door_wait_enabled() {
        static const int env = [] {
            const char* p = std::getenv("LORR_DOOR_WAIT");
            if (p == nullptr || *p == '\0') return -1;  // unset -> use map pin
            return (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) ? 1 : 0;
        }();
        if (env >= 0) return env == 1;
        return door_wait_map_default();
    }
    // Penalty added to the wait successor's ranking key when near a door.
    // "Very heavy" by default so waiting at a door is strictly last-resort.
    static int door_wait_w() {
        static const int w = [] {
            const char* p = std::getenv("LORR_DOOR_WAIT_W");
            if (p == nullptr || *p == '\0') return 1000;
            char* end = nullptr;
            const long v = std::strtol(p, &end, 10);
            return (end != p && v >= 0) ? static_cast<int>(v) : 1000;
        }();
        return w;
    }

    // --- Door-rotation penalty gate (planner/PIBT side) -----------------------
    // Penalize the ROTATE successors (R/C) in causalPIBT when the agent sits on
    // a door/mouth cell, so the multi-step rollout prefers trajectories that
    // turn to face the door in open room space BEFORE reaching the chokepoint
    // (measured: 2,517 tick of "rotate at the mouth while the door sits free").
    // Soft-additive on rotate successors ONLY (never the forward-through-door
    // move, never a mask) so an agent that must turn here still can.
    //
    // Three-state gate (env > per-map pin > OFF), room-signature pin. scope:
    // mouth (door + adjacent, = near_door) is the Phase 0 selection; door-only
    // failed the ceiling gate (651 < 2000 tick). LORR_DOOR_ROT_SCOPE=door
    // narrows it to door cells for an ablation arm.
    static bool& door_rot_map_default() {
        static bool d = false;
        return d;
    }
    static bool door_rot_enabled() {
        static const int env = [] {
            const char* p = std::getenv("LORR_DOOR_ROT");
            if (p == nullptr || *p == '\0') return -1;
            return (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) ? 1 : 0;
        }();
        if (env >= 0) return env == 1;
        return door_rot_map_default();
    }
    static int door_rot_w() {
        static const int w = [] {
            const char* p = std::getenv("LORR_DOOR_ROT_W");
            if (p == nullptr || *p == '\0') return 12;
            char* end = nullptr;
            const long v = std::strtol(p, &end, 10);
            return (end != p && v >= 0) ? static_cast<int>(v) : 12;
        }();
        return w;
    }
    // true = scope mouth (door + adjacent cells); false = door cells only.
    static bool door_rot_scope_mouth() {
        static const bool mouth = [] {
            const char* p = std::getenv("LORR_DOOR_ROT_SCOPE");
            return !(p != nullptr && std::strcmp(p, "door") == 0);
        }();
        return mouth;
    }

    // Shared singleton (the scheduler builds this once at initialize()).
    static RoomZones& instance() {
        static RoomZones z;
        return z;
    }

    bool built() const { return built_; }
    int num_zones() const { return num_zones_; }
    int num_doors() const { return num_doors_; }

    const std::vector<int>& door_cells() const { return door_cells_; }

    // Zone id of a cell, or -1 for wall / out of range.
    int zone_of(int cell) const {
        if (cell < 0 || cell >= static_cast<int>(zone_of_.size())) return -1;
        return zone_of_[cell];
    }

    // True when cell is a 1-wide door OR 4-adjacent to one — the set the
    // door-wait penalty keys on. Out of range / unbuilt → false (never crashes).
    bool near_door(int cell) const {
        if (cell < 0 || cell >= static_cast<int>(near_door_.size())) return false;
        return near_door_[cell] != 0;
    }

    // True ONLY for the 1-wide door cells themselves (door-rot scope=door).
    bool is_door(int cell) const {
        if (cell < 0 || cell >= static_cast<int>(is_door_.size())) return false;
        return is_door_[cell] != 0;
    }

    // The door-rot scope predicate: mouth (near_door) or door-only, per env.
    bool in_rot_scope(int cell) const {
        return door_rot_scope_mouth() ? near_door(cell) : is_door(cell);
    }

    // Door hops between the rooms containing a and b. Same room, wall, or an
    // unreachable/unknown pair all return 0 — safe-inert, so a labeling
    // artifact can never inject a spurious penalty into the assignment.
    int crossings(int cell_a, int cell_b) const {
        const int za = zone_of(cell_a), zb = zone_of(cell_b);
        if (za < 0 || zb < 0 || za == zb || num_zones_ <= 0) return 0;
        const long long idx = static_cast<long long>(za) * num_zones_ + zb;
        if (idx < 0 || idx >= static_cast<long long>(hops_.size())) return 0;
        const int h = hops_[static_cast<size_t>(idx)];
        return h < 0 ? 0 : h;
    }

    // Assignment-cost penalty for the approach leg agent_loc -> first errand.
    // Returns 0 when disabled or unbuilt → the OFF path is byte-identical.
    long long approach_penalty(int agent_loc, int first_errand) const {
        if (mode() == Mode::kOff || !built_) return 0;
        return static_cast<long long>(lambda()) *
               crossings(agent_loc, first_errand);
    }

    // Engagement counters — count COMMITTED assignments (what reaches the
    // executor), per feedback_counter_must_measure_executed. Cheap; safe to
    // call unconditionally at record time.
    void note_assignment(int agent_loc, int first_errand) {
        if (!built_) return;
        const int c = crossings(agent_loc, first_errand);
        if (c == 0) ++c_intra_;
        else ++c_cross_;
        c_hops_[c < kHopBins ? c : kHopBins - 1] += 1;
    }

    // Door-wait engagement counter. causalPIBT runs across speculative rollouts
    // on the planner worker thread, so this is a relaxed atomic (race-free,
    // ~free) — an honest "did the penalty fire" measure, not env intent.
    void note_door_wait() { c_door_wait_.fetch_add(1, std::memory_order_relaxed); }
    long long door_wait_count() const {
        return c_door_wait_.load(std::memory_order_relaxed);
    }
    void note_door_rot() { c_door_rot_.fetch_add(1, std::memory_order_relaxed); }
    long long door_rot_count() const {
        return c_door_rot_.load(std::memory_order_relaxed);
    }
    int near_door_cells() const {
        int n = 0;
        for (char v : near_door_) n += (v != 0);
        return n;
    }

    void log_heartbeat(int timestep) const {
        std::cerr << "[ZONE] owner=main timestep=" << timestep
                  << " mode=" << (mode() == Mode::kAffinity ? "affinity" : "off")
                  << " lambda=" << lambda() << " zones=" << num_zones_
                  << " doors=" << num_doors_ << " intra=" << c_intra_
                  << " cross=" << c_cross_
                  << " door_wait=" << (door_wait_enabled() ? "on" : "off")
                  << " door_wait_w=" << door_wait_w()
                  << " door_wait_hits=" << door_wait_count()
                  << " door_rot=" << (door_rot_enabled() ? "on" : "off")
                  << " door_rot_w=" << door_rot_w()
                  << " door_rot_hits=" << door_rot_count() << " hops=";
        for (int i = 0; i < kHopBins; ++i)
            std::cerr << (i ? "," : "") << c_hops_[static_cast<size_t>(i)];
        std::cerr << std::endl;
    }

    // Idempotent. rows*cols == map.size(); map[i]==0 means free.
    void build(int rows, int cols, const std::vector<int>& map);

private:
    static constexpr int kHopBins = 12;

    std::vector<int32_t> zone_of_;  // cell -> zone id (doors folded to nearest)
    std::vector<int16_t> hops_;     // num_zones_ x num_zones_ door-hop table
    std::vector<char> near_door_;   // cell is a door or 4-adjacent to one
    std::vector<char> is_door_;     // cell is a 1-wide door itself
    std::vector<int> door_cells_;   // immutable door catalog, built once
    int num_zones_ = 0;
    int num_doors_ = 0;
    bool built_ = false;

    long long c_intra_ = 0;
    long long c_cross_ = 0;
    std::array<long long, kHopBins> c_hops_{};
    std::atomic<long long> c_door_wait_{0};
    std::atomic<long long> c_door_rot_{0};
};

inline void RoomZones::build(int rows, int cols, const std::vector<int>& map) {
    if (built_) return;  // idempotent — first build wins
    const long long cells = static_cast<long long>(rows) * cols;

    // Degenerate input → a single inert labeling (all crossings 0).
    if (rows <= 0 || cols <= 0 ||
        static_cast<long long>(map.size()) != cells) {
        zone_of_.assign(cells > 0 ? static_cast<size_t>(cells) : 0, -1);
        near_door_.assign(cells > 0 ? static_cast<size_t>(cells) : 0, 0);
        is_door_.assign(cells > 0 ? static_cast<size_t>(cells) : 0, 0);
        door_cells_.clear();
        num_zones_ = 0;
        num_doors_ = 0;
        built_ = true;
        return;
    }

    const int n = static_cast<int>(cells);
    auto is_free = [&](int r, int c) -> bool {
        if (r < 0 || r >= rows || c < 0 || c >= cols) return false;
        return map[static_cast<size_t>(r) * cols + c] == 0;
    };

    // 1. Detect 1-wide passage (door) cells: free cells walled on N&S or E&W.
    std::vector<char> is_door(static_cast<size_t>(n), 0);
    int doors = 0;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (!is_free(r, c)) continue;
            const bool ns = !is_free(r - 1, c) && !is_free(r + 1, c);
            const bool ew = !is_free(r, c - 1) && !is_free(r, c + 1);
            if (ns || ew) {
                is_door[static_cast<size_t>(r) * cols + c] = 1;
                ++doors;
            }
        }
    }
    num_doors_ = doors;
    // Persist the door bitset (scope=door lookups + near_door construction).
    is_door_.assign(static_cast<size_t>(n), 0);
    door_cells_.clear();
    door_cells_.reserve(static_cast<std::size_t>(doors));
    for (int i = 0; i < n; ++i) {
        is_door_[static_cast<size_t>(i)] = is_door[static_cast<size_t>(i)];
        if (is_door[i]) door_cells_.push_back(i);
    }

    // near_door_: a door cell, or any free cell 4-adjacent to a door — the
    // approach mouths where the same-direction queue stalls.
    near_door_.assign(static_cast<size_t>(n), 0);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const int idx = r * cols + c;
            if (map[static_cast<size_t>(idx)] != 0) continue;  // wall
            bool nd = is_door[static_cast<size_t>(idx)] != 0;
            if (!nd) {
                if (r > 0 && is_door[static_cast<size_t>(idx - cols)]) nd = true;
                else if (r < rows - 1 && is_door[static_cast<size_t>(idx + cols)]) nd = true;
                else if (c > 0 && is_door[static_cast<size_t>(idx - 1)]) nd = true;
                else if (c < cols - 1 && is_door[static_cast<size_t>(idx + 1)]) nd = true;
            }
            near_door_[static_cast<size_t>(idx)] = nd ? 1 : 0;
        }
    }

    // 2. Flood-fill rooms over free, non-door cells (4-connected, row-safe).
    zone_of_.assign(static_cast<size_t>(n), -1);
    int nz = 0;
    std::deque<int> q;
    auto room_cell = [&](int idx) {
        return map[static_cast<size_t>(idx)] == 0 && !is_door[static_cast<size_t>(idx)];
    };
    for (int start = 0; start < n; ++start) {
        if (!room_cell(start) || zone_of_[static_cast<size_t>(start)] != -1)
            continue;
        zone_of_[static_cast<size_t>(start)] = nz;
        q.clear();
        q.push_back(start);
        while (!q.empty()) {
            const int u = q.front();
            q.pop_front();
            const int ur = u / cols, uc = u % cols;
            auto relax = [&](int v) {
                if (room_cell(v) && zone_of_[static_cast<size_t>(v)] == -1) {
                    zone_of_[static_cast<size_t>(v)] = nz;
                    q.push_back(v);
                }
            };
            if (ur > 0) relax(u - cols);
            if (ur < rows - 1) relax(u + cols);
            if (uc > 0) relax(u - 1);
            if (uc < cols - 1) relax(u + 1);
        }
        ++nz;
    }
    num_zones_ = nz;

    // 3. Fold each door cell into the nearest room via multi-source BFS seeded
    //    from every already-labeled room cell.
    q.clear();
    for (int i = 0; i < n; ++i)
        if (zone_of_[static_cast<size_t>(i)] >= 0) q.push_back(i);
    while (!q.empty()) {
        const int u = q.front();
        q.pop_front();
        const int ur = u / cols, uc = u % cols;
        const int zu = zone_of_[static_cast<size_t>(u)];
        auto relax = [&](int v) {
            if (map[static_cast<size_t>(v)] == 0 &&
                zone_of_[static_cast<size_t>(v)] == -1) {
                zone_of_[static_cast<size_t>(v)] = zu;
                q.push_back(v);
            }
        };
        if (ur > 0) relax(u - cols);
        if (ur < rows - 1) relax(u + cols);
        if (uc > 0) relax(u - 1);
        if (uc < cols - 1) relax(u + 1);
    }

    // 4. Room adjacency: a door cell whose neighbors touch >=2 distinct zones
    //    creates an edge between them (a 2-cell passage still connects because
    //    step 3 folded each door cell into the room on its own side).
    if (nz <= 0) {
        built_ = true;
        return;
    }
    std::vector<char> adj(static_cast<size_t>(nz) * nz, 0);
    for (int i = 0; i < n; ++i) {
        if (!is_door[static_cast<size_t>(i)]) continue;
        const int ir = i / cols, ic = i % cols;
        int zs[4];
        int cnt = 0;
        auto add = [&](int v) {
            if (map[static_cast<size_t>(v)] == 0 &&
                zone_of_[static_cast<size_t>(v)] >= 0)
                zs[cnt++] = zone_of_[static_cast<size_t>(v)];
        };
        if (ir > 0) add(i - cols);
        if (ir < rows - 1) add(i + cols);
        if (ic > 0) add(i - 1);
        if (ic < cols - 1) add(i + 1);
        for (int a = 0; a < cnt; ++a)
            for (int b = a + 1; b < cnt; ++b)
                if (zs[a] != zs[b]) {
                    adj[static_cast<size_t>(zs[a]) * nz + zs[b]] = 1;
                    adj[static_cast<size_t>(zs[b]) * nz + zs[a]] = 1;
                }
    }

    // 5. All-pairs door-hop distances via a BFS per source (nz is small).
    hops_.assign(static_cast<size_t>(nz) * nz, -1);
    for (int s = 0; s < nz; ++s) {
        hops_[static_cast<size_t>(s) * nz + s] = 0;
        std::deque<int> bq;
        bq.push_back(s);
        while (!bq.empty()) {
            const int u = bq.front();
            bq.pop_front();
            for (int v = 0; v < nz; ++v) {
                if (adj[static_cast<size_t>(u) * nz + v] &&
                    hops_[static_cast<size_t>(s) * nz + v] < 0) {
                    hops_[static_cast<size_t>(s) * nz + v] =
                        static_cast<int16_t>(hops_[static_cast<size_t>(s) * nz + u] + 1);
                    bq.push_back(v);
                }
            }
        }
    }

    built_ = true;
}

}  // namespace DPFork
