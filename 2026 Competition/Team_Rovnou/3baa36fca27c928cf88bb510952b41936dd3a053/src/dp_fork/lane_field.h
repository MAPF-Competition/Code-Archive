#pragma once
// ============================================================================
// Per-map DIRECTED LANE FIELDS (LORR_LANES, default OFF — R3).
//
// Reference design: the LoRR24 winner's GraphGuidance (Code-Archive/.../
// Team_No_Man's_Sky graph_guidance.cpp) ships per-map static one-way lanes
// with weights OK=20 vs PENALTY=200 — a 10x against-flow ratio — and bakes
// them into the HeuristicMatrix the rankers consult. Our soft edge-nudges on
// guide paths FAILED (p=8 regime flip); this module produces the static
// weight field so the ratio can live INSIDE the h the rankers use.
//
// Unit discipline (R1): weights are EDGE COSTS in OUR base unit, where one
// grid move costs 1. kOk=1, kAgainst=10 — the winner's 10x ratio expressed
// in base-edge-cost units, never ticks (the I3 unit incident).
//
// Generation (deterministic, init-time, O(cells) passes — no RNG, no wall
// clock in any decision):
//   (1) zoning: Chebyshev clearance DP (two-pass 8-neighbour chamfer, exact
//       L-inf distance to the nearest obstacle or map border); zone = cells
//       with clearance <= kZoneClearance (5) — the corridor-analysis
//       largest-free-square criterion (an 11x11 free square centred on a
//       cell means clearance > 5: cavern, no bias).
//   (2) lane assignment by passage cross-section width w = the shorter of
//       the two walkable runs through the cell:
//       * w == 1 (warehouse class): one-way corridors alternating by
//         corridor ORDINAL parity. NOT literal row parity: the real
//         warehouse_long_corridor_large has corridor rows at 9, 11, 13, ...
//         (all odd — measured on the shipped map), so literal row parity
//         collapses to a single global direction. Ordinal parity is the
//         winner's alternating column-mask equivalent that survives any
//         corridor spacing. Even ordinal -> E (rows) / S (cols), matching
//         the crisscross convention in guidance.h.
//       * 2 <= w <= kMaxLaneWidth (orz class, width 3-8 passages): split
//         the cross-section — lane index k = distance from the passage
//         wall; the half nearer one wall flows one way, the other half the
//         opposite way (right-hand traffic: heading E keeps to the south
//         lanes, heading S keeps to the west lanes). Odd-width middle lane
//         stays neutral.
//       * w > kMaxLaneWidth or run tie (junctions, caverns): neutral (1).
//   (3) validation: weights are never masks, so lane-allowed adjacency ==
//       base adjacency by construction; the build asserts it anyway with a
//       component-id sweep and falls back to an all-neutral field on
//       mismatch (fail-safe). Per-map coverage stats are printed at init.
//
// Knob (R2/R3): LORR_LANES=on|1 enables, default OFF. enabled() below is
// THE single gate; the [Knobs] banner in src/TaskScheduler.cpp calls it
// directly and scripts/verify_knobs.py KNOB_MAP mirrors it ("lanes",
// opt-in) — registered in the same change set as this file, together with
// the scripts/bench.sh docker -e passthrough entry.
//
// R4: planner/executor behaviour untouched — this change set builds the
// field and proves it; rankers integrate weight() in a later change set.
//
// Header-only pure logic over ints/vectors; init() is duck-typed on the
// env (needs rows, cols, map) and config (needs name) so
// tests/lane_field_test.cpp compiles standalone without framework headers
// (the epibt_ext.h pattern).
// ============================================================================

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>

namespace DPFork {

class LaneField {
 public:
    // Direction encoding matches get_d/Action order everywhere in the fork:
    // 0=E(+1), 1=S(+cols), 2=W(-1), 3=N(-cols).
    enum Dir { kE = 0, kS = 1, kW = 2, kN = 3 };

    // R1: edge costs in base units (one grid move = 1). 10x against-flow
    // ratio = the winner's OK=20 / PENALTY=200 in our unit.
    static constexpr int kOk = 1;
    static constexpr int kAgainst = 10;
    // Strong against-lane penalty shipped by maps that enable one-way lanes
    // (currently fulfill): multi-seed warehouse-2500 ~938 tasks = FW-parity,
    // FLOW-FREE (penalty 100 vs 200 statistically identical, p=1.0 -> 100 is on
    // the plateau). Maps without lanes keep kAgainst (untested at high penalty).
    static constexpr int kAgainstShip = 100;
    // Zoning threshold: clearance (L-inf distance to nearest obstacle or
    // border) <= 5 marks corridor/passage candidates; wider areas are
    // caverns/open and stay neutral.
    static constexpr int kZoneClearance = 5;
    // Cross-section cap for lane splitting (orz passages are 3-8 wide);
    // wider cross-sections are cavern interiors/junctions: neutral.
    static constexpr int kMaxLaneWidth = 8;

    struct Stats {
        int rows = 0, cols = 0;
        int walkable = 0;
        int zoned = 0;        // walkable cells with clearance <= threshold
        int h1 = 0, v1 = 0;   // 1-wide corridor cells (horizontal/vertical)
        int wide = 0;         // biased wide-passage lane cells (width 2..8)
        int neutral_mid = 0;  // odd-width middle lanes left neutral
        int biased = 0;       // cells carrying one kAgainst edge
        bool connectivity_ok = false;
        long long build_ms = 0;  // informational only (never a decision)
    };

    // Shared on/off parser: only "on" / "1" enable (same strict convention
    // as every other opt-in knob gate in the fork).
    static bool parse_on(const char* p) {
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }

    // LORR_LANES_PENALTY overrides the against-lane edge cost (default
    // kAgainst). Read fresh at build (build runs once per map), clamped to
    // [2, 255]: it must exceed kOk=1 to bias, and is stored as an unsigned
    // char in w_. Winners use a 10x..1e6x ratio (NMS 200/20, SYSU 1e6/1);
    // our default 10x may be too weak, so this lets us sweep it without a
    // recompile.
    // Per-map default against-lane penalty, set by init() from the MapConfig
    // (kAgainst until a map opts into the strong ship value). The env knob
    // LORR_LANES_PENALTY overrides it for experiments.
    static int& penalty_default() {
        static int v = kAgainst;
        return v;
    }
    static int against_penalty() {
        const char* p = std::getenv("LORR_LANES_PENALTY");
        if (p == nullptr) return penalty_default();
        int x = std::atoi(p);
        if (x < 2) return 2;
        if (x > 255) return 255;
        return x;
    }

    // Three-state gate (R2/R3, the SA precedent): env LORR_LANES=on/1
    // forces ON, =off/0 forces OFF, unset follows the per-map default
    // applied at init (fulfill ships true: S=4 +9.54% sig + S=1 +12.34%,
    // both regimes agree — the dual-budget rule). The [Knobs] banner
    // calls this AFTER init so it prints the EFFECTIVE state.
    static bool& map_default() {
        static bool d = false;
        return d;
    }
    static bool enabled() {
        const char* p = std::getenv("LORR_LANES");
        if (p != nullptr) {
            if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0)
                return true;
            if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0)
                return false;
        }
        return map_default();
    }

    static LaneField& instance() {
        static LaneField f;
        return f;
    }

    // Production entry point: applies the map default, then builds if the
    // effective gate is on (zero cost while off).
    template <class Env, class Cfg>
    void init(const Env* env, const Cfg& cfg) {
        map_default() = cfg.lanes;
        // Maps that ship one-way lanes also ship the strong against-lane
        // penalty (the measured FW-parity value); others keep the geometric
        // default. A per-map lanes_penalty (>0, via with_lanes) overrides it so a
        // map whose narrow cells disconnect at the strong value keeps a softer
        // validated dose (maze=10). LORR_LANES_PENALTY still overrides for experiments.
        penalty_default() = cfg.lanes_penalty > 0
                                ? cfg.lanes_penalty
                                : (cfg.lanes ? kAgainstShip : kAgainst);
        init_impl(env, cfg, enabled());
    }

    // Testable core: explicit flag instead of the env gate (unit tests
    // cannot re-toggle the static-cached gate within one process).
    template <class Env, class Cfg>
    void init_impl(const Env* env, const Cfg& cfg, bool on) {
        if (!on || env == nullptr) return;
        build(env->rows, env->cols, env->map, cfg.name, /*log=*/true);
    }

    // weight(from_cell, dir) -> kOk or kAgainst; O(1). Neutral (kOk) until
    // build() ran. dir uses the Dir encoding above.
    int weight(int from_cell, int dir) const {
        if (w_.empty()) return kOk;
        return w_[(static_cast<size_t>(from_cell) << 2) | (dir & 3)];
    }

    bool built() const { return !w_.empty(); }
    const Stats& stats() const { return stats_; }

    // Deterministic field generation (pure function of the map; map cell
    // semantics: 0 = walkable, nonzero = obstacle — same as the framework).
    void build(int rows, int cols, const std::vector<int>& map,
               const char* name, bool log = true) {
        const auto t0 = std::chrono::steady_clock::now();
        rows_ = rows;
        cols_ = cols;
        const int n = rows * cols;
        stats_ = Stats{};
        stats_.rows = rows;
        stats_.cols = cols;
        w_.assign(static_cast<size_t>(n) * 4, static_cast<unsigned char>(kOk));
        if (n <= 0 || static_cast<int>(map.size()) < n) return;

        auto walk = [&](int i) { return map[i] == 0; };
        for (int i = 0; i < n; ++i) {
            if (walk(i)) ++stats_.walkable;
        }

        // (1) Chebyshev clearance: two-pass 8-neighbour chamfer (exact for
        // L-inf). Out-of-bounds counts as an obstacle at distance 0, so
        // border-adjacent walkable cells get clearance 1.
        std::vector<int> clr(n);
        constexpr int kInf = 1 << 29;
        for (int i = 0; i < n; ++i) clr[i] = walk(i) ? kInf : 0;
        auto at = [&](int r, int c) -> int {
            if (r < 0 || r >= rows || c < 0 || c >= cols) return 0;
            return clr[r * cols + c];
        };
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                const int i = r * cols + c;
                if (clr[i] == 0) continue;
                int b = at(r - 1, c - 1);
                if (at(r - 1, c) < b) b = at(r - 1, c);
                if (at(r - 1, c + 1) < b) b = at(r - 1, c + 1);
                if (at(r, c - 1) < b) b = at(r, c - 1);
                if (b + 1 < clr[i]) clr[i] = b + 1;
            }
        }
        for (int r = rows - 1; r >= 0; --r) {
            for (int c = cols - 1; c >= 0; --c) {
                const int i = r * cols + c;
                if (clr[i] == 0) continue;
                int b = at(r + 1, c + 1);
                if (at(r + 1, c) < b) b = at(r + 1, c);
                if (at(r + 1, c - 1) < b) b = at(r + 1, c - 1);
                if (at(r, c + 1) < b) b = at(r, c + 1);
                if (b + 1 < clr[i]) clr[i] = b + 1;
            }
        }

        // (2a) walkable runs through every cell: horizontal (length + left
        // end) and vertical (length + top end). The shorter run is the
        // passage cross-section width; its offset is the lane index.
        std::vector<int> hlen(n, 0), hleft(n, 0), vlen(n, 0), vtop(n, 0);
        for (int r = 0; r < rows; ++r) {
            int c = 0;
            while (c < cols) {
                if (!walk(r * cols + c)) { ++c; continue; }
                int e = c;
                while (e < cols && walk(r * cols + e)) ++e;
                for (int k = c; k < e; ++k) {
                    hlen[r * cols + k] = e - c;
                    hleft[r * cols + k] = c;
                }
                c = e;
            }
        }
        for (int c = 0; c < cols; ++c) {
            int r = 0;
            while (r < rows) {
                if (!walk(r * cols + c)) { ++r; continue; }
                int e = r;
                while (e < rows && walk(e * cols + c)) ++e;
                for (int k = r; k < e; ++k) {
                    vlen[k * cols + c] = e - r;
                    vtop[k * cols + c] = r;
                }
                r = e;
            }
        }

        // Preferred-direction setter: a cell flows along dir, so the edge
        // OUT of it in the opposite direction pays kAgainst. Each cell gets
        // at most one against-edge by construction.
        // Penalty value (default kAgainst, env-overridable via LORR_LANES_PENALTY
        // for the no-recompile sweep). Resolved once per build.
        const int against = against_penalty();
        auto set_pref = [&](int i, int dir) {
            w_[(static_cast<size_t>(i) << 2) | ((dir + 2) & 3)] =
                static_cast<unsigned char>(against);
            ++stats_.biased;
        };

        // (2b) per-cell classification; 1-wide corridor cells are only
        // MARKED here — their direction comes from the ordinal pass below.
        std::vector<unsigned char> mark(n, 0);  // 1 = h1 cell, 2 = v1 cell
        std::vector<unsigned char> row_h1(rows, 0), col_v1(cols, 0);
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                const int i = r * cols + c;
                if (!walk(i) || clr[i] > kZoneClearance) continue;
                ++stats_.zoned;
                const int h = hlen[i], v = vlen[i];
                if (h == v) continue;  // junction/ambiguous: neutral
                if (h > v) {           // horizontal passage, width = v
                    const int w = v;
                    if (w == 1) {
                        mark[i] = 1;
                        row_h1[r] = 1;
                    } else if (w <= kMaxLaneWidth) {
                        const int k = r - vtop[i];  // 0 = north wall side
                        if (k < w / 2) {
                            set_pref(i, kW);  // north half: westbound
                            ++stats_.wide;
                        } else if (k >= (w + 1) / 2) {
                            set_pref(i, kE);  // south half: eastbound
                            ++stats_.wide;
                        } else {
                            ++stats_.neutral_mid;
                        }
                    }
                } else {  // vertical passage, width = h
                    const int w = h;
                    if (w == 1) {
                        mark[i] = 2;
                        col_v1[c] = 1;
                    } else if (w <= kMaxLaneWidth) {
                        const int k = c - hleft[i];  // 0 = west wall side
                        if (k < w / 2) {
                            set_pref(i, kS);  // west half: southbound
                            ++stats_.wide;
                        } else if (k >= (w + 1) / 2) {
                            set_pref(i, kN);  // east half: northbound
                            ++stats_.wide;
                        } else {
                            ++stats_.neutral_mid;
                        }
                    }
                }
            }
        }

        // (2c) 1-wide corridors: alternate by corridor ORDINAL parity (see
        // header comment — literal row parity is degenerate on the real
        // warehouse map). Even ordinal -> E / S, odd -> W / N.
        int ord = 0;
        for (int r = 0; r < rows; ++r) {
            if (!row_h1[r]) continue;
            const int dir = ((ord++ & 1) == 0) ? kE : kW;
            for (int c = 0; c < cols; ++c) {
                const int i = r * cols + c;
                if (mark[i] == 1) {
                    set_pref(i, dir);
                    ++stats_.h1;
                }
            }
        }
        ord = 0;
        for (int c = 0; c < cols; ++c) {
            if (!col_v1[c]) continue;
            const int dir = ((ord++ & 1) == 0) ? kS : kN;
            for (int r = 0; r < rows; ++r) {
                const int i = r * cols + c;
                if (mark[i] == 2) {
                    set_pref(i, dir);
                    ++stats_.v1;
                }
            }
        }

        // (3) connectivity: weights are never masks, so the lane-allowed
        // edge set equals base adjacency; assert with a component-id sweep
        // anyway and fail NEUTRAL (all kOk) on any mismatch.
        stats_.connectivity_ok = components_match(map);
        if (!stats_.connectivity_ok) {
            w_.assign(static_cast<size_t>(n) * 4,
                      static_cast<unsigned char>(kOk));
        }

        stats_.build_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                              std::chrono::steady_clock::now() - t0)
                              .count();
        if (log) print_stats(name);
    }

 private:
    bool components_match(const std::vector<int>& map) const {
        const int n = rows_ * cols_;
        const auto base = component_ids(map, /*lane_edges=*/false);
        const auto lane = component_ids(map, /*lane_edges=*/true);
        for (int i = 0; i < n; ++i) {
            if (base[i] != lane[i]) return false;
        }
        return true;
    }

    std::vector<int> component_ids(const std::vector<int>& map,
                                   bool lane_edges) const {
        const int n = rows_ * cols_;
        std::vector<int> comp(n, -1);
        std::vector<int> queue;
        queue.reserve(64);
        int id = 0;
        for (int seed = 0; seed < n; ++seed) {
            if (map[seed] != 0 || comp[seed] >= 0) continue;
            comp[seed] = id;
            queue.clear();
            queue.push_back(seed);
            for (size_t qi = 0; qi < queue.size(); ++qi) {
                const int cur = queue[qi];
                const int r = cur / cols_, c = cur % cols_;
                const int nbr[4] = {cur + 1, cur + cols_, cur - 1,
                                    cur - cols_};
                const bool ok[4] = {c + 1 < cols_, r + 1 < rows_, c > 0,
                                    r > 0};
                for (int d = 0; d < 4; ++d) {
                    if (!ok[d]) continue;
                    const int nx = nbr[d];
                    if (map[nx] != 0 || comp[nx] >= 0) continue;
                    // Lane edges are WEIGHTS, not masks: any finite weight
                    // (kOk or kAgainst) keeps the edge usable.
                    if (lane_edges && weight(cur, d) > kAgainst) continue;
                    comp[nx] = id;
                    queue.push_back(nx);
                }
            }
            ++id;
        }
        return comp;
    }

    void print_stats(const char* name) const {
        const Stats& s = stats_;
        const int denom = s.walkable > 0 ? s.walkable : 1;
        const long long pct10 =
            (static_cast<long long>(s.biased) * 1000 + denom / 2) / denom;
        std::cerr << "[LaneField] map=" << (name != nullptr ? name : "?")
                  << " " << s.rows << "x" << s.cols
                  << " walkable=" << s.walkable << " zoned=" << s.zoned
                  << " h1=" << s.h1 << " v1=" << s.v1 << " wide=" << s.wide
                  << " mid_neutral=" << s.neutral_mid
                  << " biased=" << s.biased << " coverage=" << pct10 / 10
                  << "." << pct10 % 10 << "%"
                  << " conn=" << (s.connectivity_ok ? "ok" : "FAIL")
                  << " penalty=" << against_penalty()
                  << " build_ms=" << s.build_ms << std::endl;
    }

    int rows_ = 0, cols_ = 0;
    std::vector<unsigned char> w_;
    Stats stats_;
};

}  // namespace DPFork
