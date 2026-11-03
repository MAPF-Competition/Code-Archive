#pragma once
// ============================================================================
// JUNCTION INFLOW METERING (LORR_METER, per-map, default OFF — R3).
//
// The one congestion direction NOT yet tried on these maps. Throughput through
// a congested region is maximized at a CRITICAL density; past it, throughput
// COLLAPSES into gridlock (traffic-flow fundamental diagram). Every prior lever
// either pushed MORE agents into the jam (exec_chain/bypass — all net-negative)
// or rerouted AROUND it (CONG/OCC/lanes — refuted: room junctions have no
// alternate route). Metering does the OPPOSITE: it HOLDS an agent OUT of a
// region already at critical density, so the region keeps flowing instead of
// jamming. Holding == emitting STOP, which is ALWAYS collision-safe (it never
// adds a move), so — unlike exec_chain — this can never produce an invalid
// action.
//
// Region model: the grid is partitioned into `block`x`block` coarse regions
// (row-major region ids), a cheap proxy for the room/junction structure
// (room-64-64-16 has ~16 rooms ≈ 64/16 blocks). An agent is metered only when
// its move CROSSES into a DIFFERENT region whose current occupancy is at/over
// `crit`; intra-region moves are never metered (the jam is at region INFLOW,
// not internal shuffling). crit<=0 disables metering.
//
// PER-MAP (R3): MapConfig.meter is the per-map default (false everywhere);
// LORR_METER is the three-state env override (the GlobalAssign/IdleDwell gate
// precedent). LORR_METER_BLOCK / LORR_METER_CAP are value knobs.
//
// Pure, deterministic, header-only over ints/vectors (no SharedEnv, no RNG, no
// clock — R5). Unit tested standalone by tests/meter_test.cpp.
// ============================================================================

#include <cstdlib>
#include <cstring>
#include <utility>
#include <vector>

namespace DPFork {
namespace Meter {

// Cached env override (R5): unset -> 0, on/1 -> +1, off/0 -> -1.
inline int env_override() {
    static const int v = [] {
        const char* p = std::getenv("LORR_METER");
        if (p == nullptr) return 0;
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return -1;
        return 0;
    }();
    return v;
}

// Per-map default (MapConfig.meter), set at init before the [Knobs] banner.
inline bool& map_default() {
    static bool d = false;
    return d;
}

// THE single gate (R2): env override wins, else the per-map default.
inline bool enabled() {
    const int o = env_override();
    return o != 0 ? (o > 0) : map_default();
}

// Region side length in cells. LORR_METER_BLOCK (default 16). Read once.
inline int block_size() {
    static const int v = [] {
        const char* p = std::getenv("LORR_METER_BLOCK");
        if (p == nullptr) return 16;
        const long x = std::strtol(p, nullptr, 10);
        return x < 1 ? 1 : static_cast<int>(x);
    }();
    return v;
}

// Critical per-region occupancy (max agents allowed in a region before its
// inflow is metered). LORR_METER_CAP (default 0 = metering off until set).
// Read once.
inline int critical() {
    static const int v = [] {
        const char* p = std::getenv("LORR_METER_CAP");
        if (p == nullptr) return 0;
        const long x = std::strtol(p, nullptr, 10);
        return x < 0 ? 0 : static_cast<int>(x);
    }();
    return v;
}

// Hysteresis CLOSE/OPEN ratios as a fraction of a region's free-cell capacity
// (RampMeter). LORR_METER_HI / LORR_METER_LO in hundredths (70 -> 0.70).
// Defaults 0.70 / 0.55 (the review's crit_hi/crit_lo). Read once.
inline double hi_ratio() {
    static const double v = [] {
        const char* p = std::getenv("LORR_METER_HI");
        if (p == nullptr) return 0.70;
        const long x = std::strtol(p, nullptr, 10);
        return x > 0 ? x / 100.0 : 0.70;
    }();
    return v;
}
inline double lo_ratio() {
    static const double v = [] {
        const char* p = std::getenv("LORR_METER_LO");
        if (p == nullptr) return 0.55;
        const long x = std::strtol(p, nullptr, 10);
        return x > 0 ? x / 100.0 : 0.55;
    }();
    return v;
}

// Liveness / token-bucket knobs in EXECUTION TICKS; <= 0 means "unset" so the
// executor derives the default from max_counter (max_hold = 3*max_counter,
// release = 2*max_counter — the review's spec). Read once.
inline int max_hold_ticks() {
    static const int v = [] {
        const char* p = std::getenv("LORR_METER_MAXHOLD");
        return p != nullptr ? static_cast<int>(std::strtol(p, nullptr, 10)) : -1;
    }();
    return v;
}
inline int release_ticks() {
    static const int v = [] {
        const char* p = std::getenv("LORR_METER_RELEASE");
        return p != nullptr ? static_cast<int>(std::strtol(p, nullptr, 10)) : -1;
    }();
    return v;
}

// Focused junction/corner regions (NOVEL_ARCHITECTURE_PROPOSALS §3): when
// LORR_METER_FOCUS is set, metering targets only the selected cells and their
// Manhattan-radius neighborhoods instead of every block x block region.
inline int focus_radius() {
    static const int v = [] {
        const char* p = std::getenv("LORR_METER_RADIUS");
        if (p == nullptr) return 1;
        const long x = std::strtol(p, nullptr, 10);
        return x < 0 ? 0 : static_cast<int>(x);
    }();
    return v;
}

inline bool focus_sep(char c) {
    return c == ',' || c == ';' || c == ' ' || c == '\t' || c == '\n';
}

inline std::vector<int> parse_focus_centers(const char* spec, int cols) {
    std::vector<int> out;
    if (spec == nullptr || cols <= 0) return out;
    const char* p = spec;
    while (*p != '\0') {
        while (*p != '\0' && focus_sep(*p)) ++p;
        if (*p == '\0') break;
        char* end = nullptr;
        const long first = std::strtol(p, &end, 10);
        if (end == p) break;
        p = end;
        if (*p == ':') {
            ++p;
            char* end2 = nullptr;
            const long second = std::strtol(p, &end2, 10);
            if (end2 == p) break;
            p = end2;
            if (first >= 0 && second >= 0)
                out.push_back(static_cast<int>(first * cols + second));
        } else if (first >= 0) {
            out.push_back(static_cast<int>(first));
        }
        while (*p != '\0' && focus_sep(*p)) ++p;
    }
    return out;
}

inline std::vector<int> focus_centers(int cols) {
    return parse_focus_centers(std::getenv("LORR_METER_FOCUS"), cols);
}

// Number of block x block regions tiling a rows x cols grid (ceil on each
// axis so border cells belong to an edge region).
inline int num_regions(int rows, int cols, int block) {
    if (rows <= 0 || cols <= 0 || block < 1) return 0;
    const int rb = (rows + block - 1) / block;
    const int cb = (cols + block - 1) / block;
    return rb * cb;
}

// Row-major region id of `cell`, or -1 for an out-of-range cell.
inline int region_id(int cell, int rows, int cols, int block) {
    if (rows <= 0 || cols <= 0 || block < 1) return -1;
    if (cell < 0 || cell >= rows * cols) return -1;
    const int r = cell / cols, c = cell % cols;
    const int cb = (cols + block - 1) / block;
    return (r / block) * cb + (c / block);
}

struct Regions {
    int rows = 0;
    int cols = 0;
    int block = 1;
    int count = 0;
    bool focused = false;
    std::vector<int> cell_region;
};

inline Regions make_block_regions(int rows, int cols, int block) {
    Regions r;
    r.rows = rows;
    r.cols = cols;
    r.block = block < 1 ? 1 : block;
    r.count = num_regions(rows, cols, r.block);
    r.focused = false;
    return r;
}

inline Regions make_focus_regions(int rows, int cols,
                                  const std::vector<int>& centers,
                                  int radius) {
    Regions r;
    r.rows = rows;
    r.cols = cols;
    r.block = 1;
    r.focused = true;
    const int n = rows * cols;
    if (rows <= 0 || cols <= 0 || n <= 0) return r;
    r.cell_region.assign(static_cast<std::size_t>(n), -1);
    const int rad = radius < 0 ? 0 : radius;
    int rid = 0;
    for (const int center : centers) {
        if (center < 0 || center >= n) continue;
        const int cr = center / cols;
        const int cc = center % cols;
        for (int dr = -rad; dr <= rad; ++dr) {
            const int rr = cr + dr;
            if (rr < 0 || rr >= rows) continue;
            const int rem = rad - std::abs(dr);
            for (int dc = -rem; dc <= rem; ++dc) {
                const int c = cc + dc;
                if (c < 0 || c >= cols) continue;
                const int cell = rr * cols + c;
                int& slot = r.cell_region[static_cast<std::size_t>(cell)];
                if (slot < 0) slot = rid;
            }
        }
        ++rid;
    }
    r.count = rid;
    return r;
}

inline Regions configured_regions(int rows, int cols, int block) {
    const std::vector<int> centers = focus_centers(cols);
    if (!centers.empty())
        return make_focus_regions(rows, cols, centers, focus_radius());
    return make_block_regions(rows, cols, block);
}

inline int region_id(const Regions& regions, int cell) {
    if (!regions.focused)
        return region_id(cell, regions.rows, regions.cols, regions.block);
    if (cell < 0 || cell >= static_cast<int>(regions.cell_region.size()))
        return -1;
    return regions.cell_region[static_cast<std::size_t>(cell)];
}

// Per-region agent occupancy from live agent cells (the should_hold input,
// rebuilt each tick). Out-of-range cells are skipped (caller safety). Returns a
// vector sized num_regions; O(num_agents + num_regions). Pure (R5).
inline std::vector<int> compute_region_occ(const std::vector<int>& positions,
                                           int rows, int cols, int block) {
    std::vector<int> occ(
        static_cast<std::size_t>(num_regions(rows, cols, block)), 0);
    for (const int cell : positions) {
        const int r = region_id(cell, rows, cols, block);
        if (r >= 0 && static_cast<std::size_t>(r) < occ.size()) ++occ[r];
    }
    return occ;
}

inline std::vector<int> compute_region_occ(const std::vector<int>& positions,
                                           const Regions& regions) {
    std::vector<int> occ(static_cast<std::size_t>(regions.count), 0);
    for (const int cell : positions) {
        const int r = region_id(regions, cell);
        if (r >= 0 && static_cast<std::size_t>(r) < occ.size()) ++occ[r];
    }
    return occ;
}

// Per-region FREE-cell count (the denominator for hysteresis thresholds
// crit_hi/lo = ratio * capacity). map[cell] != 0 means blocked (the env->map
// convention); obstacles are excluded so a wall-heavy region has a smaller
// capacity. Returns a vector sized num_regions; O(num_cells). Pure (R5).
inline std::vector<int> compute_region_capacity(const std::vector<int>& map,
                                                int rows, int cols, int block) {
    std::vector<int> cap(
        static_cast<std::size_t>(num_regions(rows, cols, block)), 0);
    const int n = rows * cols;
    if (cap.empty() || static_cast<int>(map.size()) < n) return cap;
    for (int cell = 0; cell < n; ++cell) {
        if (map[static_cast<std::size_t>(cell)] != 0) continue;  // obstacle
        const int r = region_id(cell, rows, cols, block);
        if (r >= 0 && static_cast<std::size_t>(r) < cap.size()) ++cap[r];
    }
    return cap;
}

inline std::vector<int> compute_region_capacity(const std::vector<int>& map,
                                                const Regions& regions) {
    std::vector<int> cap(static_cast<std::size_t>(regions.count), 0);
    const int n = regions.rows * regions.cols;
    if (cap.empty() || static_cast<int>(map.size()) < n) return cap;
    for (int cell = 0; cell < n; ++cell) {
        if (map[static_cast<std::size_t>(cell)] != 0) continue;
        const int r = region_id(regions, cell);
        if (r >= 0 && static_cast<std::size_t>(r) < cap.size()) ++cap[r];
    }
    return cap;
}

// Hold (STOP) decision for an agent moving `from` -> `to`. region_occ[r] is the
// current agent count in region r. Returns true iff the move CROSSES into a
// DIFFERENT region whose occupancy is at/over `crit`. Intra-region moves,
// crit<=0, and out-of-range endpoints never hold (R5: pure, deterministic).
inline bool should_hold(int from, int to, const std::vector<int>& region_occ,
                        int rows, int cols, int block, int crit) {
    if (crit <= 0) return false;
    const int fr = region_id(from, rows, cols, block);
    const int tr = region_id(to, rows, cols, block);
    if (fr < 0 || tr < 0) return false;
    if (fr == tr) return false;  // inflow metering only — never intra-region
    if (tr >= static_cast<int>(region_occ.size())) return false;
    return region_occ[tr] >= crit;
}

inline bool should_hold(int from, int to, const std::vector<int>& region_occ,
                        const Regions& regions, int crit) {
    if (crit <= 0) return false;
    const int fr = region_id(regions, from);
    const int tr = region_id(regions, to);
    if (tr < 0) return false;
    if (!regions.focused && fr < 0) return false;
    if (fr == tr) return false;
    if (tr >= static_cast<int>(region_occ.size())) return false;
    return region_occ[tr] >= crit;
}

// ============================================================================
// STATEFUL ramp-metering controller (the review's C5..C9 + hysteresis + token
// bucket). STOP-only is collision-safe but NOT liveness-safe — a bare occ>=crit
// threshold self-locks. This adds the liveness machinery on top of should_hold's
// geometry:
//   C5 liveness    : an agent is force-admitted once it has been held for
//                    `max_hold` consecutive ticks (bounded wait).
//   C6 hysteresis  : a region closes at occ >= hi_ratio*cap, opens at
//                    occ <= lo_ratio*cap; inside the band the state is held.
//   C7 exit-priority + C8 boundary-only: only metered on an entry move into a
//                    DIFFERENT, currently-closed region (never intra/exit).
//   C9 action-only : a non-boundary (mid-action) robot is never metered.
//   token bucket   : even while closed, one waiter is admitted every
//                    `release_period` ticks, so inflow is throttled, not sealed.
// Pure/deterministic (R5): all dynamic inputs are injected; owns only small
// per-region / per-agent counters. begin() resets for a new run.
// ============================================================================
class RampMeter {
 public:
    void begin(int num_regions, int num_agents, std::vector<int> region_cap,
               double hi_ratio, double lo_ratio, int max_hold,
               int release_period) {
        nreg_ = num_regions > 0 ? num_regions : 0;
        const int nag = num_agents > 0 ? num_agents : 0;
        cap_ = std::move(region_cap);
        cap_.resize(static_cast<std::size_t>(nreg_), 0);
        hi_ratio_ = hi_ratio;
        lo_ratio_ = lo_ratio < hi_ratio ? lo_ratio : hi_ratio;  // lo <= hi
        max_hold_ = max_hold > 0 ? max_hold : 0;
        release_period_ = release_period > 0 ? release_period : 1;
        closed_.assign(static_cast<std::size_t>(nreg_), 0);
        last_admit_.assign(static_cast<std::size_t>(nreg_), kNever);
        streak_.assign(static_cast<std::size_t>(nag), 0);
        total_holds_ = 0;
    }

    // C6: refresh each region's open/closed state from current occupancy. Call
    // once per tick before decide_hold queries.
    void update_states(const std::vector<int>& occ) {
        for (int r = 0; r < nreg_; ++r) {
            const int cap = cap_[static_cast<std::size_t>(r)];
            if (cap <= 0) { closed_[static_cast<std::size_t>(r)] = 0; continue; }
            const double hi = hi_ratio_ * cap;
            const double lo = lo_ratio_ * cap;
            const double o =
                r < static_cast<int>(occ.size()) ? occ[static_cast<std::size_t>(r)] : 0.0;
            if (o >= hi) closed_[static_cast<std::size_t>(r)] = 1;
            else if (o <= lo) closed_[static_cast<std::size_t>(r)] = 0;
            // else in-band -> keep state (hysteresis)
        }
    }

    bool region_closed(int r) const {
        return r >= 0 && r < nreg_ && closed_[static_cast<std::size_t>(r)] != 0;
    }

    // Returns true iff agent `ai` moving `from`->`to` at tick `t` should be
    // held (GO downgraded to STOP). `at_boundary` = robot is at an action
    // boundary (cell center, about to start the move). Mutates the agent's
    // consecutive-hold streak and the region's token clock.
    bool decide_hold(int ai, int from, int to, const std::vector<int>& occ,
                     int t, bool at_boundary, int rows, int cols, int block) {
        (void)occ;
        if (!at_boundary) return admit(ai);            // C9
        const int fr = region_id(from, rows, cols, block);
        const int tr = region_id(to, rows, cols, block);
        if (fr < 0 || tr < 0 || fr == tr) return admit(ai);  // C7/C8
        if (!region_closed(tr)) return admit(ai);
        // tr is closed:
        if (max_hold_ > 0 && streak_at(ai) >= max_hold_) return admit(ai);  // C5
        if (last_admit_[static_cast<std::size_t>(tr)] == kNever ||
            t - last_admit_[static_cast<std::size_t>(tr)] >= release_period_) {
            last_admit_[static_cast<std::size_t>(tr)] = t;  // token bucket
            return admit(ai);
        }
        ++total_holds_;
        if (ai >= 0 && static_cast<std::size_t>(ai) < streak_.size())
            ++streak_[static_cast<std::size_t>(ai)];
        return true;
    }

    bool decide_hold(int ai, int from, int to, const std::vector<int>& occ,
                     int t, bool at_boundary, const Regions& regions) {
        (void)occ;
        if (!at_boundary) return admit(ai);
        const int fr = region_id(regions, from);
        const int tr = region_id(regions, to);
        if (tr < 0 || (!regions.focused && fr < 0) || fr == tr)
            return admit(ai);
        if (!region_closed(tr)) return admit(ai);
        if (max_hold_ > 0 && streak_at(ai) >= max_hold_) return admit(ai);
        if (last_admit_[static_cast<std::size_t>(tr)] == kNever ||
            t - last_admit_[static_cast<std::size_t>(tr)] >= release_period_) {
            last_admit_[static_cast<std::size_t>(tr)] = t;
            return admit(ai);
        }
        ++total_holds_;
        if (ai >= 0 && static_cast<std::size_t>(ai) < streak_.size())
            ++streak_[static_cast<std::size_t>(ai)];
        return true;
    }

    long total_holds() const { return total_holds_; }
    int agent_streak(int ai) const { return streak_at(ai); }

 private:
    static constexpr int kNever = -1000000000;

    int streak_at(int ai) const {
        return (ai >= 0 && static_cast<std::size_t>(ai) < streak_.size())
                   ? streak_[static_cast<std::size_t>(ai)]
                   : 0;
    }
    bool admit(int ai) {
        if (ai >= 0 && static_cast<std::size_t>(ai) < streak_.size())
            streak_[static_cast<std::size_t>(ai)] = 0;
        return false;
    }

    int nreg_ = 0;
    std::vector<int> cap_;
    std::vector<unsigned char> closed_;
    std::vector<int> last_admit_;
    std::vector<int> streak_;
    double hi_ratio_ = 0.0, lo_ratio_ = 0.0;
    int max_hold_ = 0, release_period_ = 1;
    long total_holds_ = 0;
};

// Command codes for the pure seam (the executor maps ExecutionCommand <-> these
// so apply_metering stays framework-free / unit-testable).
inline constexpr int kStop = 0;
inline constexpr int kGo = 1;

// PURE executor seam: for each agent whose command is GO and whose next move is
// a boundary forward ENTRY (next_fw[i] = destination cell, or < 0 for "not a
// metered move": rotation / wait / mid-action / no plan), ask the RampMeter
// whether to hold; if so, downgrade GO -> STOP. Returns the number of holds.
// Safety: only ever GO->STOP (C2), never the reverse, never touches a non-GO or
// next_fw<0 agent (C8/C9). All liveness/hysteresis/token logic lives in `ramp`
// (call ramp.update_states(region_occ) once per tick BEFORE this). Deterministic,
// agent-id order.
inline int apply_metering(std::vector<int>& cmd, const std::vector<int>& loc,
                          const std::vector<int>& next_fw,
                          const std::vector<int>& region_occ, RampMeter& ramp,
                          int t, int rows, int cols, int block) {
    int holds = 0;
    const int n = static_cast<int>(cmd.size());
    for (int i = 0; i < n; ++i) {
        if (cmd[static_cast<std::size_t>(i)] != kGo) continue;     // C2: GOs only
        const int to = next_fw[static_cast<std::size_t>(i)];
        if (to < 0) continue;                                       // C8/C9
        const int from = loc[static_cast<std::size_t>(i)];
        if (ramp.decide_hold(i, from, to, region_occ, t, /*at_boundary=*/true,
                             rows, cols, block)) {
            cmd[static_cast<std::size_t>(i)] = kStop;               // GO -> STOP
            ++holds;
        }
    }
    return holds;
}

inline int apply_metering(std::vector<int>& cmd, const std::vector<int>& loc,
                          const std::vector<int>& next_fw,
                          const std::vector<int>& region_occ, RampMeter& ramp,
                          int t, const Regions& regions) {
    int holds = 0;
    const int n = static_cast<int>(cmd.size());
    for (int i = 0; i < n; ++i) {
        if (cmd[static_cast<std::size_t>(i)] != kGo) continue;
        const int to = next_fw[static_cast<std::size_t>(i)];
        if (to < 0) continue;
        const int from = loc[static_cast<std::size_t>(i)];
        if (ramp.decide_hold(i, from, to, region_occ, t, true, regions)) {
            cmd[static_cast<std::size_t>(i)] = kStop;
            ++holds;
        }
    }
    return holds;
}

}  // namespace Meter
}  // namespace DPFork
