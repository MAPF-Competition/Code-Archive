#pragma once
// Guide CONSUMPTION: turn each agent's supplied guide path into the near
// waypoint PIBT should chase, instead of the distant goal.
//
// Supply was previously an observation only -- GuideSupply built a pool every
// plan call and the live route ignored it, so a priced guide could not have
// changed a single action. This resolver closes the loop. It deliberately does
// NOT price anything: the point of the first consumption PR is to prove that a
// guide reaches PIBT's decision, with determinism and safety intact.
//
// The fallbacks carry the risk. A guide may be:
//   missing  -- never supplied, or its bounded search exhausted its budget
//   stale    -- the scheduler handed the agent a NEW errand, so the guide's
//               last cell is no longer the goal; following it would drive the
//               agent to the previous errand's endpoint
//   deviated -- the agent was pushed off the path further than `window`
// Each falls back to the raw goal (kNoCell waypoint), never to a stranger's
// waypoint. Only agents whose guide is present, fresh and locatable consume it.
//
// Pure and deterministic: no RNG, no wall clock, cursor monotone non-decreasing.
#include <algorithm>
#include <cstdint>
#include <vector>

#include "../core/fleet_state.h"
#include "../core/grid.h"
#include "../core/types.h"
#include "guide_path_pool.h"

namespace rovnou {

struct GuideTargets {
    // waypoint[a] == kNoCell  =>  route agent a on its raw fleet.goal_cell.
    std::vector<Cell> waypoint;
    GuidePathPool pool;  // cursors advanced

    struct Stats {
        int supplied = 0;          // agents holding a non-empty guide
        int consumed = 0;          // agents actually routed on a waypoint
        int fallback_missing = 0;  // no guide
        int fallback_stale = 0;    // guide's endpoint != current goal
        int deviation = 0;         // pushed off the guide beyond `window`
        int cursor_advanced = 0;   // agents whose cursor moved this call
        long long waypoint_dist_sum = 0;  // Manhattan(waypoint, goal), consumed
    };
    Stats stats;
};

// Cursor MAINTENANCE, separated from PIBT target selection. `observe` advances
// each agent's cursor along the guide it is already following and classifies
// who needs a new one. It never chooses a routing target, so it is safe to run
// with `guide_follow` off: the plan is byte-identical.
struct GuideObservation {
    GuidePathPool pool;        // cursors advanced (monotonic, never rewound)
    std::vector<char> needs;   // 1 => this agent must be re-supplied
    struct Reasons {
        int active = 0;            // active agents with a real errand
        int reused = 0;            // rode a usable guide
        int missing = 0;           // had no guide at all
        int stale = 0;             // guide built for a different errand
        int deviation = 0;         // pushed off the guide beyond `window`
        int cursor_advanced = 0;
        int needs() const { return missing + stale + deviation; }
    };
    Reasons reasons;
};

struct GuideCursor {
    // Advance cursors, classify staleness. No routing target is produced.
    static GuideObservation observe(const Grid& grid, const FleetState& fleet,
                                    const GuidePathPool& pool, int window) {
        const size_t n = fleet.loc.size();
        GuideObservation out;
        out.pool = pool;
        out.needs.assign(n, 0);
        std::vector<GuideCursorAdvance> advances;
        advances.reserve(n);

        for (size_t a = 0; a < n; ++a) {
            if (fleet.admit_state[a] != AdmitState::kActive) continue;
            const Cell loc = fleet.loc[a];
            if (loc == fleet.goal_cell[a]) continue;  // no errand
            ++out.reasons.active;

            if (a >= pool.slab.size() || pool.slab[a].cells.empty()) {
                ++out.reasons.missing;
                out.needs[a] = 1;
                continue;
            }
            const GuidePath& path = pool.slab[a];
            // Covers a changed errand AND a guide truncated by kMaxGuideLen:
            // either way its last cell is not where the agent is going.
            if (path.cells.back() != fleet.goal_cell[a]) {
                ++out.reasons.stale;
                out.needs[a] = 1;
                continue;
            }
            const int here = locate(path, loc, window);
            if (here < 0) {
                ++out.reasons.deviation;
                out.needs[a] = 1;
                continue;
            }
            if (here > static_cast<int>(path.cursor)) {
                advances.push_back(GuideCursorAdvance{
                    static_cast<AgentId>(a),
                    static_cast<std::uint16_t>(here - path.cursor)});
                ++out.reasons.cursor_advanced;
            }
            ++out.reasons.reused;
        }
        out.pool = out.pool.with_cursor_advances(advances);
        return out;
    }

    // TARGET SELECTION. Delegates cursor maintenance and staleness to
    // `observe` -- one definition of "this guide is usable", not two.
    // `lookahead` cells down the (advanced) cursor is the waypoint PIBT chases.
    static GuideTargets resolve(const Grid& grid, const FleetState& fleet,
                                const GuidePathPool& pool, int lookahead,
                                int window) {
        const GuideObservation obs = observe(grid, fleet, pool, window);
        GuideTargets out;
        out.pool = obs.pool;
        out.waypoint.assign(fleet.loc.size(), kNoCell);
        out.stats.supplied = obs.reasons.reused + obs.reasons.stale +
                             obs.reasons.deviation;
        out.stats.fallback_missing = obs.reasons.missing;
        out.stats.fallback_stale = obs.reasons.stale;
        out.stats.deviation = obs.reasons.deviation;
        out.stats.cursor_advanced = obs.reasons.cursor_advanced;

        for (std::size_t a = 0; a < fleet.loc.size(); ++a) {
            if (obs.needs[a] != 0) continue;  // no usable guide -> raw goal
            if (fleet.admit_state[a] != AdmitState::kActive) continue;
            if (fleet.loc[a] == fleet.goal_cell[a]) continue;
            const GuidePath& path = out.pool.slab[a];
            const int last = static_cast<int>(path.cells.size()) - 1;
            const int here = static_cast<int>(path.cursor);
            const int target = std::min(here + std::max(1, lookahead), last);
            const Cell wp = path.cells[static_cast<std::size_t>(target)];
            if (!grid.walkable(wp)) {  // defensive: never aim at a wall
                ++out.stats.deviation;
                continue;
            }
            out.waypoint[a] = wp;
            ++out.stats.consumed;
            out.stats.waypoint_dist_sum += manhattan(grid, wp, fleet.goal_cell[a]);
        }
        return out;
    }

  private:
    // Where is the agent on its own guide? Search forward from the cursor only,
    // so the cursor can never rewind: an agent that slid backwards keeps its
    // old cursor (and its old waypoint stays ahead of it).
    static int locate(const GuidePath& path, Cell loc, int window) {
        const int last = static_cast<int>(path.cells.size()) - 1;
        const int from = static_cast<int>(path.cursor);
        const int to = std::min(last, from + std::max(0, window));
        for (int i = from; i <= to; ++i) {
            if (path.cells[static_cast<size_t>(i)] == loc) return i;
        }
        // Still standing on (or behind) the cursor cell is fine -- it means the
        // agent has not progressed, not that it deviated.
        if (from <= last && path.cells[static_cast<size_t>(from)] == loc) {
            return from;
        }
        for (int i = 0; i < from; ++i) {
            if (path.cells[static_cast<size_t>(i)] == loc) return from;
        }
        return -1;
    }

    static long long manhattan(const Grid& grid, Cell a, Cell b) {
        const int cols = grid.cols;
        return std::abs(a / cols - b / cols) + std::abs(a % cols - b % cols);
    }
};

}  // namespace rovnou
