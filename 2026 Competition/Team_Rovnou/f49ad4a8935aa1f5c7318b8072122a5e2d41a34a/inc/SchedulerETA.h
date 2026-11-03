#pragma once
// Online Delay Model for throughput-aware scheduler.
// Learns delay_factor per (agent_zone, pickup_zone) pair from completed tasks.
// eta(agent, task) = optimistic_ticks × (1 + delay_factor)

#include <vector>
#include <cmath>
#include <algorithm>

struct SchedulerETA {
    // delay_factor[az][pz] = learned delay multiplier for zone pair
    std::vector<std::vector<float>> zone_pair_delay;
    std::vector<std::vector<int>> zone_pair_samples;

    // Marginal per-pickup-zone (fallback when pair has <3 samples)
    std::vector<float> pickup_zone_delay;
    std::vector<int> pickup_zone_samples;

    float global_delay = 1.0f;  // fallback when zone has <5 samples
    int global_samples = 0;
    float alpha = 0.1f;         // EMA smoothing

    int num_zones = 0;

    void init(int nz) {
        num_zones = nz;
        zone_pair_delay.assign(nz, std::vector<float>(nz, global_delay));
        zone_pair_samples.assign(nz, std::vector<int>(nz, 0));
        pickup_zone_delay.assign(nz, global_delay);
        pickup_zone_samples.assign(nz, 0);
    }

    // Update from a completed task.
    // close_time: actual ticks from t_effective to t_completed
    // optimistic_ticks: map_distance × 10
    void update(int agent_zone, int pickup_zone, int close_time, int optimistic_ticks) {
        if (agent_zone < 0 || agent_zone >= num_zones) return;
        if (pickup_zone < 0 || pickup_zone >= num_zones) return;
        if (optimistic_ticks < 10) optimistic_ticks = 10;

        float observed = static_cast<float>(close_time - optimistic_ticks)
                       / static_cast<float>(optimistic_ticks);
        if (observed < 0.0f) observed = 0.0f;  // can't be faster than optimistic

        // Zone-pair EMA
        auto& zpd = zone_pair_delay[agent_zone][pickup_zone];
        auto& zps = zone_pair_samples[agent_zone][pickup_zone];
        if (zps == 0) {
            zpd = observed;
        } else {
            zpd = alpha * observed + (1.0f - alpha) * zpd;
        }
        zps++;

        // Marginal pickup-zone EMA
        auto& pzd = pickup_zone_delay[pickup_zone];
        auto& pzs = pickup_zone_samples[pickup_zone];
        if (pzs == 0) {
            pzd = observed;
        } else {
            pzd = alpha * observed + (1.0f - alpha) * pzd;
        }
        pzs++;

        // Global EMA
        if (global_samples == 0) {
            global_delay = observed;
        } else {
            global_delay = alpha * observed + (1.0f - alpha) * global_delay;
        }
        global_samples++;
    }

    // Get delay factor with fallback hierarchy.
    float get_delay_factor(int agent_zone, int pickup_zone) const {
        // 1. Zone-pair (≥3 samples)
        if (agent_zone >= 0 && agent_zone < num_zones &&
            pickup_zone >= 0 && pickup_zone < num_zones &&
            zone_pair_samples[agent_zone][pickup_zone] >= 3) {
            return zone_pair_delay[agent_zone][pickup_zone];
        }
        // 2. Pickup-zone marginal (≥5 samples)
        if (pickup_zone >= 0 && pickup_zone < num_zones &&
            pickup_zone_samples[pickup_zone] >= 5) {
            return pickup_zone_delay[pickup_zone];
        }
        // 3. Global
        return global_delay;
    }

    // Estimate close time.
    float estimate(int agent_zone, int pickup_zone, int optimistic_ticks) const {
        float df = get_delay_factor(agent_zone, pickup_zone);
        return static_cast<float>(optimistic_ticks) * (1.0f + df);
    }
};
