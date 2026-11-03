#pragma once

#include "epibt_core.h"
#include "restart_racing.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <thread>
#include <vector>

namespace DPFork {
namespace EpibtRace {

inline constexpr int kMaxRaceWorkers = 64;

inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_EPIBT_RACE");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline int race_k() {
    static const int v = [] {
        const char* p = std::getenv("LORR_EPIBT_RACE_K");
        if (p == nullptr) return 0;
        int k = std::atoi(p);
        if (k < 0) k = 0;
        if (k > kMaxRaceWorkers) k = kMaxRaceWorkers;
        return k;
    }();
    return v;
}

inline bool mem_log_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_RACE_MEM_LOG");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

struct SharedRO {
    const SharedEnvironment* env = nullptr;
    const TrajLNS* lns = nullptr;
    std::vector<int> dummy_goals;
    int num_steps = 0;
};

struct MemoryEstimate {
    std::size_t shared_bytes = 0;
    std::size_t worker_bytes = 0;
    std::size_t total_bytes = 0;
};

inline std::uint64_t mix(std::uint64_t h, std::uint64_t v) {
    h ^= v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
    return h;
}

inline std::uint64_t hash_int_vector(std::uint64_t h,
                                     const std::vector<int>& values) {
    h = mix(h, values.size());
    for (int value : values) h = mix(h, static_cast<std::uint64_t>(value + 1));
    return h;
}

inline std::uint64_t hash_trajlns(std::uint64_t h, const TrajLNS* lns) {
    if (lns == nullptr) return mix(h, 0);
    h = mix(h, 1);
    h = hash_int_vector(h, lns->tasks);
    h = mix(h, static_cast<std::uint64_t>(lns->soc + 1));
    h = mix(h, lns->trajs.size());
    for (const Traj& traj : lns->trajs) h = hash_int_vector(h, traj);
    return h;
}

inline std::uint64_t shared_hash(const SharedRO& shared) {
    std::uint64_t h = 1469598103934665603ull;
    h = mix(h, static_cast<std::uint64_t>(shared.num_steps));
    h = mix(h, shared.dummy_goals.size());
    for (int goal : shared.dummy_goals) h = mix(h, static_cast<std::uint64_t>(goal + 1));
    if (shared.env == nullptr) return h;
    h = mix(h, static_cast<std::uint64_t>(shared.env->rows));
    h = mix(h, static_cast<std::uint64_t>(shared.env->cols));
    h = mix(h, static_cast<std::uint64_t>(shared.env->num_of_agents));
    h = mix(h, shared.env->map.size());
    for (int cell : shared.env->map) h = mix(h, static_cast<std::uint64_t>(cell + 1));
    for (const State& state : shared.env->start_states) {
        h = mix(h, static_cast<std::uint64_t>(state.location + 1));
        h = mix(h, static_cast<std::uint64_t>(state.orientation + 1));
    }
    for (const auto& goals : shared.env->goal_locations) {
        h = mix(h, goals.size());
        if (!goals.empty()) h = mix(h, static_cast<std::uint64_t>(goals.front().first + 1));
    }
    h = hash_trajlns(h, shared.lns);
    return h;
}

inline MemoryEstimate estimate_memory(std::size_t cells, int layers,
                                      int agents, int workers) {
    const std::size_t safe_layers =
        static_cast<std::size_t>(std::max(1, layers));
    const std::size_t safe_agents =
        static_cast<std::size_t>(std::max(0, agents));
    const std::size_t owner_stamp = cells * safe_layers *
                                    (sizeof(std::int32_t) + sizeof(std::uint32_t));
    const std::size_t per_agent =
        safe_agents * (sizeof(int) * 10 + sizeof(long long) * 2 + 64);
    MemoryEstimate est;
    est.shared_bytes = cells + safe_agents * sizeof(int) * 3;
    est.worker_bytes = owner_stamp + per_agent;
    est.total_bytes =
        est.shared_bytes + est.worker_bytes * static_cast<std::size_t>(std::max(1, workers));
    return est;
}

struct PlanRequest {
    int time_limit_ms = 0;
    int num_steps = 0;
    int k = 1;
    bool parallel = false;
    TrajLNS* lns = nullptr;
    std::vector<int> dummy_goals;
    std::function<long long(const std::vector<std::vector<Action>>&)> score;
};

struct PlanResult {
    std::vector<std::vector<Action>> actions;
    std::vector<std::vector<Action>> first_actions;
    std::vector<long long> scores;
    int workers = 0;
    int best_index = 0;
    long long score_spread = 0;
    long long wall_us = 0;
    long long cpu_us = 0;
    int flips_per_worker = 0;
    bool parallel = false;
    std::vector<int> worker_budget_ms;
    std::uint64_t shared_hash_before = 0;
    std::uint64_t shared_hash_after = 0;
};

inline int default_k() {
    const unsigned hw = std::thread::hardware_concurrency();
    const int hwi = hw == 0 ? 1 : static_cast<int>(hw);
    return std::max(1, std::min(4, hwi));
}

inline int effective_k(int requested) {
    if (requested > 0) return std::max(1, std::min(kMaxRaceWorkers, requested));
    return default_k();
}

struct ParallelSafety {
    bool safe = true;
    const char* reason = "ok";
};

inline bool dist_oracle_lru_mutates_for_epibt(int agents) {
    if (!DistOracle::enabled()) return false;
    const DistOracle::State& s = DistOracle::st();
    if (!s.ready || s.ap != nullptr) return false;
    if (s.budget_tables <= static_cast<std::size_t>(std::max(0, agents))) {
        return false;
    }
    if (s.walkable > DistOracle::exact_table_limit() &&
        !DistOracle::gpu_field_tier_active()) {
        return false;
    }
    return true;
}

inline ParallelSafety parallel_safety(int agents) {
    if (dist_oracle_lru_mutates_for_epibt(agents)) {
        return {false, "dist_oracle_lru"};
    }
    if (EPIBT::sa_enabled()) return {false, "epibt_sa"};
    if (EPIBT::opsa_enabled()) return {false, "epibt_opsa"};
    if (OpGenVar::enabled()) return {false, "opgen_var"};
    return {true, "ok"};
}

inline int millis_until(std::chrono::steady_clock::time_point deadline) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) return 0;
    return static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - now).count());
}

inline int sequential_slice_budget_ms(int remaining_ms,
                                      int remaining_workers) {
    if (remaining_ms <= 0 || remaining_workers <= 0) return 0;
    return (remaining_ms + remaining_workers - 1) / remaining_workers;
}

inline PlanResult plan(SharedEnvironment* env, const PlanRequest& request) {
    using Clock = std::chrono::steady_clock;
    PlanResult result;
    if (env == nullptr || env->num_of_agents <= 0 || request.num_steps <= 0) {
        return result;
    }
    const int k = effective_k(request.k);
    result.parallel = request.parallel && k > 1;
    result.workers = k;
    result.flips_per_worker = request.num_steps > 0 ? 1 : 0;
    result.scores.assign(static_cast<std::size_t>(k), 0);
    result.worker_budget_ms.assign(static_cast<std::size_t>(k), 0);
    std::vector<std::vector<std::vector<Action>>> candidates(
        static_cast<std::size_t>(k));

    SharedRO shared;
    shared.env = env;
    shared.lns = request.lns;
    shared.dummy_goals = request.dummy_goals;
    shared.num_steps = request.num_steps;
    result.shared_hash_before = shared_hash(shared);

    std::vector<long long> worker_us(static_cast<std::size_t>(k), 0);
    auto run_worker = [&](int worker_index, int worker_budget_ms) {
        const auto t0 = Clock::now();
        EPIBT::Core core;
        EPIBT::PlanOptions options;
        options.perturb_priority = worker_index > 0;
        options.perturb_seed =
            Restarts::seed_for(env->system_timestep, worker_index);
        options.race_worker = worker_index;
        std::vector<std::vector<Action>> local(
            static_cast<std::size_t>(env->num_of_agents));
        result.worker_budget_ms[static_cast<std::size_t>(worker_index)] =
            worker_budget_ms;
        core.plan(worker_budget_ms, local, env, request.num_steps,
                  request.dummy_goals, request.lns,
                  EPIBT::CommitMode::kEnv,
                  EPIBT::FlowOpMode::kEnv,
                  EPIBT::StraightOpMode::kEnv,
                  options);
        result.scores[static_cast<std::size_t>(worker_index)] =
            request.score ? request.score(local) : 0;
        candidates[static_cast<std::size_t>(worker_index)] = std::move(local);
        worker_us[static_cast<std::size_t>(worker_index)] =
            std::chrono::duration_cast<std::chrono::microseconds>(
                Clock::now() - t0).count();
    };

    const auto wall_t0 = Clock::now();
    int executed = 0;
    if (result.parallel) {
        std::vector<std::thread> pool;
        pool.reserve(static_cast<std::size_t>(k - 1));
        for (int i = 1; i < k; ++i) {
            pool.emplace_back(run_worker, i, request.time_limit_ms);
        }
        run_worker(0, request.time_limit_ms);
        for (std::thread& th : pool) th.join();
        executed = k;
    } else {
        const int requested_ms = std::max(0, request.time_limit_ms);
        const auto deadline = wall_t0 + std::chrono::milliseconds(requested_ms);
        for (int i = 0; i < k; ++i) {
            const int remaining_workers = k - i;
            const int remaining_ms =
                i == 0 ? requested_ms : millis_until(deadline);
            if (i > 0 && remaining_ms <= 0) break;
            const int worker_budget =
                sequential_slice_budget_ms(remaining_ms, remaining_workers);
            run_worker(i, worker_budget);
            ++executed;
        }
    }
    result.wall_us = std::chrono::duration_cast<std::chrono::microseconds>(
        Clock::now() - wall_t0).count();
    if (executed <= 0) executed = 1;
    result.workers = executed;
    result.scores.resize(static_cast<std::size_t>(executed));
    result.worker_budget_ms.resize(static_cast<std::size_t>(executed));
    for (int i = 0; i < executed; ++i) {
        result.cpu_us += worker_us[static_cast<std::size_t>(i)];
    }

    int best = 0;
    long long lo = result.scores.empty() ? 0 : result.scores[0];
    long long hi = lo;
    for (int i = 1; i < executed; ++i) {
        const long long score = result.scores[static_cast<std::size_t>(i)];
        if (score > result.scores[static_cast<std::size_t>(best)]) best = i;
        lo = std::min(lo, score);
        hi = std::max(hi, score);
    }
    result.best_index = best;
    result.score_spread = hi - lo;
    result.first_actions = candidates.empty() ? std::vector<std::vector<Action>>{}
                                              : candidates[0];
    result.actions = candidates[static_cast<std::size_t>(best)];
    result.shared_hash_after = shared_hash(shared);
    return result;
}

}  // namespace EpibtRace
}  // namespace DPFork
