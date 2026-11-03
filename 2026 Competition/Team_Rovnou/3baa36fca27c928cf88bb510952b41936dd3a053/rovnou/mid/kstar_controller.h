#pragma once
// Peak-seeking K* cap controller.
//
// Measured law (project_rand_kstar_curve): throughput = K x rate(K) is UNIMODAL
// -- it rises to a productive peak (rand-64-64-10: K~800) then COLLAPSES as
// added fleet congests everyone (rate/agent 1.90 -> 0.53 by K=1500). Static
// LORR_CAP=800 recovers +30% on the collapsed 1500-fleet. So the control target
// is NOT "raise K*" but "find and hold the productive peak online".
//
// This replaces the earlier supply-ratio-gated controller (three defects flagged
// in review): it now (1) hill-climbs the COMPLETION-RATE signal (the AE-0
// validated compass) instead of processed/required, (2) evicts the
// LOWEST-productivity active agents instead of the highest ids, and (3)
// rate-limits every step and holds inside a dead-band so it settles at the peak
// instead of oscillating on noise.
#include <algorithm>
#include <utility>
#include <vector>

#include "../core/fleet_state.h"
#include "supply_ledger.h"

namespace rovnou {

// Controller state, carried across plan calls by the caller (single-writer).
struct KStarState {
    int target_active = 0;    // the active-count cap the controller currently wants
    float last_rate = 0.0F;   // completion rate observed at the last decision
    int last_dir = -1;        // last non-zero move (+1 more active, -1 fewer)
    bool primed = false;      // false until the first rate is observed
};

struct KStarTuning {
    int step = 1;           // agents admitted/evicted per decision (rate limit)
    float dead_band = 0.0F;  // |rate delta| <= this => hold (hysteresis vs noise)
    int k_total = 0;         // fleet size (upper bound on target)
    int k_min = 1;           // floor on active
};

struct KStarDecision {
    FleetState fleet;
    SupplyLedger ledger;
};

struct KStarController {
    // Extremum-seeking step: nudge the target active count toward the peak of
    // rate(K) using only the sign of the last change (gradient-free hill climb).
    static KStarState decide(const KStarState& s, float rate,
                             const KStarTuning& t) {
        KStarState n = s;
        if (!s.primed) {
            // No prior observation yet: record and probe DOWN (the congestion
            // prior -- we usually start above the peak). A wrong probe direction
            // self-corrects on the next reversal.
            n.primed = true;
            n.last_rate = rate;
            n.last_dir = -1;
            n.target_active = clamp(s.target_active - t.step, t);
            return n;
        }
        const float delta = rate - s.last_rate;
        int dir;
        if (delta > t.dead_band) {
            dir = s.last_dir;           // last move helped: keep going
        } else if (delta < -t.dead_band) {
            dir = -s.last_dir;          // last move hurt: reverse
        } else {
            dir = 0;                    // settled inside the dead-band: hold
        }
        n.last_rate = rate;
        if (dir != 0) n.last_dir = dir;
        n.target_active = clamp(s.target_active + dir * t.step, t);
        return n;
    }

    // Apply the target: evict the lowest-productivity ACTIVE agents (or admit
    // parked agents) to move active_count toward target_active. Immutable in the
    // input fleet; the per-call change is bounded because `decide` rate-limits
    // target to +/- step. productivity[a] higher = keep (evict the lowest).
    static KStarDecision apply(const KStarState& s, const FleetState& fleet,
                               const std::vector<float>& productivity,
                               const SupplyLedger& ledger) {
        KStarDecision d{fleet, ledger};  // one copy; input fleet untouched
        const int active = fleet.active_count();
        const int target =
            std::max(1, std::min(s.target_active, static_cast<int>(fleet.K)));

        if (target < active) {
            int to_evict = active - target;
            std::vector<std::pair<float, AgentId>> ranked;
            ranked.reserve(static_cast<size_t>(active));
            for (AgentId a = 0; a < fleet.K; ++a) {
                if (fleet.admit_state[static_cast<size_t>(a)] !=
                    AdmitState::kActive) {
                    continue;
                }
                const float p = a < static_cast<AgentId>(productivity.size())
                                    ? productivity[static_cast<size_t>(a)]
                                    : 0.0F;
                ranked.emplace_back(p, a);
            }
            std::stable_sort(ranked.begin(), ranked.end(),
                             [](const std::pair<float, AgentId>& x,
                                const std::pair<float, AgentId>& y) {
                                 if (x.first != y.first) return x.first < y.first;
                                 return x.second < y.second;
                             });
            for (int i = 0; i < to_evict &&
                            i < static_cast<int>(ranked.size());
                 ++i) {
                const AgentId a = ranked[static_cast<size_t>(i)].second;
                const size_t ai = static_cast<size_t>(a);
                d.fleet.admit_state[ai] = AdmitState::kParked;
                d.fleet.park_cell[ai] = d.fleet.loc[ai];
                d.ledger = d.ledger.with_evicted(1);
            }
        } else if (target > active) {
            int to_admit = target - active;
            for (AgentId a = 0; a < fleet.K && to_admit > 0; ++a) {
                const size_t ai = static_cast<size_t>(a);
                if (d.fleet.admit_state[ai] == AdmitState::kParked) {
                    d.fleet.admit_state[ai] = AdmitState::kActive;
                    d.ledger = d.ledger.with_admitted(1);
                    --to_admit;
                }
            }
        }
        return d;
    }

  private:
    static int clamp(int v, const KStarTuning& t) {
        const int hi = t.k_total > 0 ? t.k_total : v;
        return std::max(t.k_min, std::min(hi, v));
    }
};

}  // namespace rovnou
