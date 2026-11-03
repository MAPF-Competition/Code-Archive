#pragma once
// Phase 2: Hotspot Corridor Solver (minimal scope).
// Top-K=2 jammed corridors only. Claim + evacuation_override + min-priority.
// Uses corridor-local forkedPIBT mouth gating (via LocalServingSchedule).

#include "serving_schedule.h"
#include <vector>
#include <algorithm>
#include <iostream>

// Forward: CorridorMetricsTracker is used by select_and_activate
struct CorridorAccum;
struct CorridorSnapshot;

struct CorridorClaim {
    int corridor_id = -1;
    int majority_dir = 0;
    int remaining_ticks = 0;
    std::vector<int> evacuating_agents;
    bool active = false;

    enum State { IDLE, CLAIMED, RELEASING };
    State state = IDLE;
};

// Corridor-local serving schedule: admits() returns false only for
// minority direction on claimed corridors. All others → true.
struct LocalServingSchedule : public ServingSchedule {
    std::vector<int> claimed_corridors;
    std::vector<int> majority_directions;

    bool admits(int /*agent_id*/, int corridor_id, int direction) const override {
        for (int i = 0; i < static_cast<int>(claimed_corridors.size()); i++) {
            if (corridor_id == claimed_corridors[i]) {
                return direction == majority_directions[i];
            }
        }
        return true;
    }

    void rebuild(const std::vector<CorridorClaim>& claims) {
        claimed_corridors.clear();
        majority_directions.clear();
        for (const auto& cl : claims) {
            if (cl.active) {
                claimed_corridors.push_back(cl.corridor_id);
                majority_directions.push_back(cl.majority_dir);
            }
        }
    }
};

class HotspotSolver {
public:
    static constexpr int MAX_CONCURRENT = 2;
    static constexpr float SCORE_THRESHOLD = 100.0f;

    std::vector<CorridorClaim> claims;
    LocalServingSchedule local_serving;

    // Stats
    int total_claims = 0;
    int total_releases = 0;
    int total_rollbacks = 0;
    int total_evacuations = 0;

    // Select top-K corridors from hotspot scores.
    // scores: per-corridor hotspot score
    // entry_intent: per-corridor [dir0, dir1] intent
    template<typename MetricsT>
    int select_and_activate(const MetricsT& metrics,
                            const std::vector<int>& corridor_lengths) {
        struct Scored { int id; float score; };
        std::vector<Scored> candidates;
        for (int c = 0; c < metrics.num_corridors; c++) {
            float s = metrics.accum[c].hotspot_score;
            if (s >= SCORE_THRESHOLD) {
                bool already = false;
                for (const auto& cl : claims) {
                    if (cl.active && cl.corridor_id == c) { already = true; break; }
                }
                if (!already) candidates.push_back({c, s});
            }
        }

        std::sort(candidates.begin(), candidates.end(),
            [](const Scored& a, const Scored& b) { return a.score > b.score; });

        int active_count_val = active_count();
        int new_claims = 0;

        for (const auto& cand : candidates) {
            if (active_count_val >= MAX_CONCURRENT) break;

            int dir0 = metrics.snapshot[cand.id].entry_intent[0];
            int dir1 = metrics.snapshot[cand.id].entry_intent[1];
            int maj_dir = (dir0 >= dir1) ? 0 : 1;

            int length = (cand.id < static_cast<int>(corridor_lengths.size()))
                         ? corridor_lengths[cand.id] : 1;
            int duration = std::max(40, length * 10 + 20);

            CorridorClaim cl;
            cl.corridor_id = cand.id;
            cl.majority_dir = maj_dir;
            cl.remaining_ticks = duration;
            cl.active = true;
            cl.state = CorridorClaim::CLAIMED;
            claims.push_back(cl);
            active_count_val++;
            new_claims++;
            total_claims++;
        }

        if (new_claims > 0) rebuild_local_serving();
        return new_claims;
    }

    int inject_evacuations(
        int claim_idx,
        const std::vector<int>& contra_body_agents,
        const std::vector<int>& hub_for_agent,
        std::vector<bool>& evacuation_override,
        std::vector<int>& evacuation_target,
        std::vector<bool>& require_guide_path
    ) {
        if (claim_idx < 0 || claim_idx >= static_cast<int>(claims.size())) return 0;
        auto& cl = claims[claim_idx];
        if (!cl.active) return 0;

        int injected = 0;
        for (size_t i = 0; i < contra_body_agents.size(); i++) {
            int agent = contra_body_agents[i];
            int hub = (i < hub_for_agent.size()) ? hub_for_agent[i] : -1;
            if (hub < 0) continue;
            if (agent < 0 || agent >= static_cast<int>(evacuation_override.size())) continue;

            evacuation_override[agent] = true;
            evacuation_target[agent] = hub;
            require_guide_path[agent] = true;
            cl.evacuating_agents.push_back(agent);
            injected++;
            total_evacuations++;
        }

        if (injected == 0 && cl.evacuating_agents.empty()) {
            cl.active = false;
            cl.state = CorridorClaim::IDLE;
            total_rollbacks++;
            rebuild_local_serving();
            return 0;
        }

        return injected;
    }

    void tick_and_release(
        int elapsed,
        std::vector<bool>& evacuation_override,
        std::vector<int>& evacuation_target,
        std::vector<bool>& require_guide_path
    ) {
        bool changed = false;
        for (auto& cl : claims) {
            if (!cl.active) continue;
            cl.remaining_ticks -= elapsed;

            if (cl.remaining_ticks <= 0) {
                for (int agent : cl.evacuating_agents) {
                    if (agent >= 0 && agent < static_cast<int>(evacuation_override.size())) {
                        evacuation_override[agent] = false;
                        evacuation_target[agent] = -1;
                        require_guide_path[agent] = true;
                    }
                }
                cl.active = false;
                cl.state = CorridorClaim::RELEASING;
                total_releases++;
                changed = true;
            }
        }

        claims.erase(
            std::remove_if(claims.begin(), claims.end(),
                [](const CorridorClaim& c) { return c.state == CorridorClaim::RELEASING; }),
            claims.end());

        if (changed) rebuild_local_serving();
    }

    bool is_claimed(int corridor_id) const {
        for (const auto& cl : claims) {
            if (cl.active && cl.corridor_id == corridor_id) return true;
        }
        return false;
    }

    int get_majority_dir(int corridor_id) const {
        for (const auto& cl : claims) {
            if (cl.active && cl.corridor_id == corridor_id) return cl.majority_dir;
        }
        return -1;
    }

    int active_count() const {
        int n = 0;
        for (const auto& cl : claims) { if (cl.active) n++; }
        return n;
    }

    const ServingSchedule* get_local_serving() const {
        return &local_serving;
    }

    void log_stats(int timestep) const {
        std::cerr << "[HotspotSolver] ts=" << timestep
                  << " active=" << active_count()
                  << " claims=" << total_claims
                  << " releases=" << total_releases
                  << " rollbacks=" << total_rollbacks
                  << " evacuations=" << total_evacuations;
        for (const auto& cl : claims) {
            if (cl.active) {
                std::cerr << " c" << cl.corridor_id
                          << "(dir=" << cl.majority_dir
                          << ",rem=" << cl.remaining_ticks
                          << ",evac=" << cl.evacuating_agents.size() << ")";
            }
        }
        std::cerr << std::endl;
    }

private:
    void rebuild_local_serving() {
        local_serving.rebuild(claims);
    }
};
