#pragma once

// AE-1 realized-domain annealing (docs/ANNEAL_EXEC_PLAN.md §2 AE-1), gated by
// LORR_ANNEAL_EXEC (default OFF => the planner path is byte-identical to the
// shipped binary). This header holds the PURE seams: the env gate, the
// stuck-agent destroy selector, the targeted permutation proposal, and the
// framework-free replay glue that diagnoses the current task's entire remaining
// errand chain through the arena model. Admission is executor-bound and lives in
// executor_causal_selection.h; the chain driver
// (run_anneal_exec) lives in planner.cpp next to its restart/refine siblings.
//
// Design provenance: AE-0 validated replay of the front errand (corr 0.91-0.97)
// but did not price whole-task completion. This node extends that same physics
// to the immutable remaining task chain. Full-chain values only describe the
// proposal pool; they cannot buy writeback. The gate remains default OFF.
//
// The replay engine is the frozen planner-arena (exact LoRR multi-tick
// counter + conflict semantics, arena_types.h NORMATIVE block) -- included
// from its home rather than duplicated (repo house rule). It is stdlib-only
// C++17, so this include adds no framework coupling.

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <random>
#include <unordered_set>
#include <utility>
#include <vector>

#include "../../tests/planner_arena/ae_calibrate.h"
#include "executor_causal_selection.h"

namespace DPFork {
namespace AnnealExec {

// LORR_ANNEAL_EXEC=on|1: enable the chain. Cached once per process (hot
// path: checked every episode).
inline bool enabled() {
    static const bool value = [] {
        const char* raw = std::getenv("LORR_ANNEAL_EXEC");
        return raw != nullptr &&
            (std::strcmp(raw, "on") == 0 || std::strcmp(raw, "1") == 0);
    }();
    return value;
}

constexpr int kMaxCandidateBudget = 16384;

inline int bounded_candidate_budget(int requested, int fallback) {
    const int positive_fallback = std::max(1, fallback);
    const int value = requested > 0 ? requested : positive_fallback;
    return std::min(kMaxCandidateBudget, value);
}

// LORR_ANNEAL_ITERS: proposal budget per episode (the deadline margin still
// truncates). Default 24 -- on maze the planner idles ~97% of its episode
// budget and one proposal costs a rollout (~sub-ms) + a replay (~us).
inline int max_iters() {
    static const int v = [] {
        const char* p = std::getenv("LORR_ANNEAL_ITERS");
        const int parsed = p ? std::atoi(p) : 0;
        return bounded_candidate_budget(parsed, 24);
    }();
    return v;
}

// Reuse the executor's diagnostic staging-depth override when ranking the
// planner prefix. The environment is process-immutable, so resolve it once.
inline int commit_depth_override() {
    static const int value = [] {
        const char* raw = std::getenv("LORR_EXEC_WINDOW");
        const int parsed = raw == nullptr ? 0 : std::atoi(raw);
        return std::max(0, parsed);
    }();
    return value;
}

enum class EvalHorizonMode {
    kFull,
    kP90,
    kCommitMultiple,
};

constexpr int kEvalCommitMultiplier = 2;

inline EvalHorizonMode parse_eval_horizon_mode(const char* raw) {
    if (raw != nullptr && std::strcmp(raw, "p90") == 0) {
        return EvalHorizonMode::kP90;
    }
    if (raw != nullptr && std::strcmp(raw, "commit_mult") == 0) {
        return EvalHorizonMode::kCommitMultiple;
    }
    return EvalHorizonMode::kFull;
}

inline EvalHorizonMode eval_horizon_mode() {
    static const EvalHorizonMode mode = parse_eval_horizon_mode(
        std::getenv("LORR_ANNEAL_EVAL_HORIZON"));
    return mode;
}

inline const char* eval_horizon_mode_name(EvalHorizonMode mode) {
    if (mode == EvalHorizonMode::kP90) return "p90";
    if (mode == EvalHorizonMode::kCommitMultiple) return "commit_mult";
    return "full";
}

inline int resolve_eval_horizon_steps(
        EvalHorizonMode mode, int commit_steps, int p90_steps,
        int full_steps) {
    const int full = std::max(0, full_steps);
    if (mode == EvalHorizonMode::kP90) {
        return std::min(full, std::max(0, p90_steps));
    }
    if (mode == EvalHorizonMode::kCommitMultiple) {
        return std::min(full, std::max(0, commit_steps) *
                                  kEvalCommitMultiplier);
    }
    return full;
}

enum class AdmissionRankMode {
    kP90,
    kNearCommit,
    kChainEta,
};

constexpr int kNearCommitMultiplier = 2;

inline AdmissionRankMode parse_admission_rank_mode(const char* raw) {
    if (raw != nullptr && std::strcmp(raw, "chain_eta") == 0) {
        return AdmissionRankMode::kChainEta;
    }
    return raw != nullptr && std::strcmp(raw, "near_commit") == 0
        ? AdmissionRankMode::kNearCommit
        : AdmissionRankMode::kP90;
}

inline AdmissionRankMode admission_rank_mode() {
    static const AdmissionRankMode mode = parse_admission_rank_mode(
        std::getenv("LORR_ANNEAL_ADMISSION"));
    return mode;
}

inline const char* admission_rank_mode_name(AdmissionRankMode mode) {
    if (mode == AdmissionRankMode::kChainEta) return "chain_eta";
    return mode == AdmissionRankMode::kNearCommit ? "near_commit" : "p90";
}

// Destroy selector (§1.1: microscope-guided, not uniform-random): rank
// agents by the incumbent replay's OWN stuck streak (arena
// RunTrace::max_stuck_streak), longest first, ties by lower agent id,
// zero-streak agents excluded. The incumbent's replay -- already paid for by
// the acceptance evaluation -- doubles as the loss attribution.
inline std::vector<int> stuck_ranking(const std::vector<long long>& streaks) {
    std::vector<int> ids;
    for (std::size_t i = 0; i < streaks.size(); ++i) {
        if (streaks[i] > 0) ids.push_back(static_cast<int>(i));
    }
    std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) {
        return streaks[static_cast<std::size_t>(a)] >
               streaks[static_cast<std::size_t>(b)];
    });
    return ids;
}

// Proposal: k pair swaps of the incumbent permutation, each ANCHORED on a
// destroy-ranked agent (partner uniform-random). Falls back to plain random
// pairs when nothing is stuck (then a local random move is the honest
// null). Raw rng() draws with modulo, mirroring Restarts::perturbed_perm's
// portability argument (mt19937 output is standard-specified).
inline std::vector<int> targeted_perturb(const std::vector<int>& perm,
                                         const std::vector<int>& ranking,
                                         int k, std::mt19937& rng) {
    std::vector<int> out = perm;
    if (out.empty()) return out;
    const std::uint32_t n = static_cast<std::uint32_t>(out.size());
    for (int j = 0; j < k; ++j) {
        const std::uint32_t a =
            ranking.empty()
                ? rng() % n
                : static_cast<std::uint32_t>(
                      ranking[static_cast<std::size_t>(j) % ranking.size()]);
        const std::uint32_t b = rng() % n;
        std::swap(out[a], out[b]);
    }
    return out;
}

// Per-map candidate guidance seam. A portal approach is the first one-wide
// door on an agent's current guide suffix, together with the rooms on either
// side. `distance` is measured in guide steps from the live start cell.
struct PortalApproach {
    int agent = -1;
    int portal = -1;
    int from_zone = -1;
    int to_zone = -1;
    int distance = 0;
};

inline bool is_valid_permutation(const std::vector<int>& values) {
    std::vector<unsigned char> seen(values.size(), 0);
    for (int value : values) {
        if (value < 0 || value >= static_cast<int>(values.size())) return false;
        unsigned char& slot = seen[static_cast<std::size_t>(value)];
        if (slot != 0) return false;
        slot = 1;
    }
    return true;
}

inline std::vector<PortalApproach> first_portal_approaches(
        const std::vector<std::vector<int>>& guide_suffixes,
        const std::vector<unsigned char>& door_mask,
        const std::vector<int>& zone_by_cell) {
    std::vector<PortalApproach> approaches;
    for (std::size_t agent = 0; agent < guide_suffixes.size(); ++agent) {
        const std::vector<int>& path = guide_suffixes[agent];
        for (std::size_t step = 0; step < path.size(); ++step) {
            const int portal = path[step];
            if (portal < 0 ||
                portal >= static_cast<int>(door_mask.size()) ||
                door_mask[static_cast<std::size_t>(portal)] == 0) {
                continue;
            }
            int from_zone = -1;
            for (std::size_t cursor = step; cursor > 0; --cursor) {
                const int cell = path[cursor - 1];
                if (cell < 0 ||
                    cell >= static_cast<int>(zone_by_cell.size())) {
                    continue;
                }
                if (cell < static_cast<int>(door_mask.size()) &&
                    door_mask[static_cast<std::size_t>(cell)] != 0) {
                    continue;
                }
                from_zone = zone_by_cell[static_cast<std::size_t>(cell)];
                if (from_zone >= 0) break;
            }
            int to_zone = -1;
            for (std::size_t cursor = step + 1; cursor < path.size(); ++cursor) {
                const int cell = path[cursor];
                if (cell < 0 ||
                    cell >= static_cast<int>(zone_by_cell.size())) {
                    continue;
                }
                if (cell < static_cast<int>(door_mask.size()) &&
                    door_mask[static_cast<std::size_t>(cell)] != 0) {
                    continue;
                }
                to_zone = zone_by_cell[static_cast<std::size_t>(cell)];
                if (to_zone >= 0) break;
            }
            if (from_zone >= 0 && to_zone >= 0 && from_zone != to_zone) {
                approaches.push_back({
                    static_cast<int>(agent), portal, from_zone, to_zone,
                    static_cast<int>(step)});
            }
            break;
        }
    }
    return approaches;
}

// Reassign only the existing fractional priority ranks owned by agents that
// approach the same portal. One direction receives the high ranks for this
// candidate; adjacent seeds flip the phase. Within a direction, the nearest
// agent drains first, producing a same-direction platoon without changing the
// semantic integer priority class or penalising a legal portal move.
inline std::vector<PortalApproach> phase_portal_group(
        std::vector<PortalApproach> group, std::uint32_t seed) {
    std::vector<std::pair<int, int>> directions;
    for (const PortalApproach& approach : group) {
        directions.push_back({approach.from_zone, approach.to_zone});
    }
    std::sort(directions.begin(), directions.end());
    directions.erase(std::unique(directions.begin(), directions.end()),
                     directions.end());
    const std::size_t phase =
        (static_cast<std::uint64_t>(seed) +
         static_cast<std::uint32_t>(group.front().portal)) % directions.size();
    const std::pair<int, int> preferred = directions[phase];
    std::stable_sort(group.begin(), group.end(),
                     [&](const PortalApproach& left,
                         const PortalApproach& right) {
        const bool left_preferred =
            std::make_pair(left.from_zone, left.to_zone) == preferred;
        const bool right_preferred =
            std::make_pair(right.from_zone, right.to_zone) == preferred;
        if (left_preferred != right_preferred) return !left_preferred;
        if (left.distance != right.distance) {
            return left.distance > right.distance;
        }
        return left.agent > right.agent;
    });
    return group;
}

inline std::vector<int> portal_phase_perm(
        const std::vector<int>& base,
        const std::vector<PortalApproach>& approaches,
        std::uint32_t seed) {
    if (!is_valid_permutation(base) || approaches.empty()) return base;
    std::vector<PortalApproach> ordered = approaches;
    std::stable_sort(ordered.begin(), ordered.end(),
                     [](const PortalApproach& left,
                        const PortalApproach& right) {
        if (left.portal != right.portal) return left.portal < right.portal;
        return left.agent < right.agent;
    });
    std::vector<int> result = base;
    std::vector<unsigned char> assigned(base.size(), 0);
    for (std::size_t begin = 0; begin < ordered.size();) {
        std::size_t end = begin + 1;
        while (end < ordered.size() &&
               ordered[end].portal == ordered[begin].portal) ++end;
        std::vector<PortalApproach> group;
        for (std::size_t index = begin; index < end; ++index) {
            const int agent = ordered[index].agent;
            if (agent < 0 || agent >= static_cast<int>(base.size())) continue;
            if (assigned[static_cast<std::size_t>(agent)] != 0) continue;
            assigned[static_cast<std::size_t>(agent)] = 1;
            group.push_back(ordered[index]);
        }
        if (!group.empty()) {
            group = phase_portal_group(std::move(group), seed);
            std::vector<int> ranks;
            for (const PortalApproach& approach : group) {
                ranks.push_back(base[static_cast<std::size_t>(approach.agent)]);
            }
            std::sort(ranks.begin(), ranks.end());
            for (std::size_t index = 0; index < group.size(); ++index) {
                result[static_cast<std::size_t>(group[index].agent)] = ranks[index];
            }
        }
        begin = end;
    }
    return result;
}

inline std::vector<std::pair<int, int>> portal_assignment_pairs(
        const std::vector<PortalApproach>& approaches) {
    std::vector<std::pair<int, int>> assignments;
    assignments.reserve(approaches.size());
    for (const PortalApproach& approach : approaches) {
        if (approach.agent < 0 || approach.portal < 0) continue;
        assignments.emplace_back(approach.agent, approach.portal);
    }
    std::sort(assignments.begin(), assignments.end());
    assignments.erase(
        std::unique(assignments.begin(), assignments.end()), assignments.end());
    return assignments;
}

// L1 over sparse one-hot (agent, portal) assignments. A reassignment removes
// one old coordinate and adds one new coordinate, so it contributes two. This
// treats portal ids as categorical labels instead of geometric distances.
inline long long portal_assignment_l1(
        const std::vector<PortalApproach>& base,
        const std::vector<PortalApproach>& candidate) {
    const std::vector<std::pair<int, int>> base_pairs =
        portal_assignment_pairs(base);
    const std::vector<std::pair<int, int>> candidate_pairs =
        portal_assignment_pairs(candidate);
    std::size_t base_index = 0;
    std::size_t candidate_index = 0;
    long long distance = 0;
    while (base_index < base_pairs.size() ||
           candidate_index < candidate_pairs.size()) {
        if (candidate_index == candidate_pairs.size() ||
            (base_index < base_pairs.size() &&
             base_pairs[base_index] < candidate_pairs[candidate_index])) {
            ++base_index;
            ++distance;
        } else if (base_index == base_pairs.size() ||
                   candidate_pairs[candidate_index] < base_pairs[base_index]) {
            ++candidate_index;
            ++distance;
        } else {
            ++base_index;
            ++candidate_index;
        }
    }
    return distance;
}

// --- framework-free replay glue ---------------------------------------------

// Framework map convention: map[loc] != 0 == obstacle (arena_types.h:59-63
// evidence block); the arena wants walk[loc] == 1 for WALKABLE.
inline std::vector<std::uint8_t> walk_from_map(const std::vector<int>& map) {
    std::vector<std::uint8_t> walk(map.size(), 0);
    for (std::size_t i = 0; i < map.size(); ++i) {
        walk[i] = (map[i] == 0) ? 1 : 0;
    }
    return walk;
}

// Framework Action enum values match the arena's by design (arena_types.h);
// NA (4) is not a commitable op and clamps to W, exactly as the arena
// harness itself would clamp it.
inline arena::Action to_arena_action(int framework_action) {
    switch (framework_action) {
        case 0: return arena::Action::FW;
        case 1: return arena::Action::CR;
        case 2: return arena::Action::CCR;
        default: return arena::Action::W;
    }
}

struct TaskChainValue {
    long long tasks_done = 0;
    long long errands_done = 0;
};

struct AnytimeValue {
    TaskChainValue committed;
    TaskChainValue p90;
    TaskChainValue horizon;
    long long task_area_p90 = 0;
    long long errand_area_p90 = 0;
    bool p90_complete = false;
    bool final_complete = false;
    TaskChainValue near_commit;
    long long task_area_near_commit = 0;
    long long errand_area_near_commit = 0;
    bool near_commit_complete = false;
    long long door_overload_area = 0;
    long long door_opposing_area = 0;
    long long door_demand_square = 0;
    int door_peak_queue = 0;
    long long door_queue_hold_area = 0;
    long long door_occupancy_area = 0;
    long long door_wait_area = 0;
};

struct AnytimeUpperBound {
    TaskChainValue p90;
    TaskChainValue horizon;
};

struct ProgressiveHorizons {
    int p90_distance = 0;
    std::vector<int> steps;
};

constexpr int kAdaptiveMinHorizon = 16;
constexpr int kAdaptiveMaxHorizon = 128;
constexpr int kProgressiveBatchSize = 128;
constexpr int kProgressiveActivationIters = 256;
constexpr int kProgressiveIncumbentHorizon = 32;
constexpr int kProgressiveIncumbentCandidates = 256;
constexpr int kProgressiveIntermediateCandidates = 64;
constexpr int kProgressiveFinalCandidates = 32;
constexpr int kPortalRouteOnlyStride = 2;
constexpr long long kProgressiveWindowUs = 1000000;
constexpr long long kProgressiveReserveUs = 100000;

// The framework asks for a short committed prefix (room currently supplies
// four actions), but anytime candidates are evaluated beyond that prefix.
// Keeping these horizons separate is essential: clamping search to the commit
// block makes every alternative-door route observationally identical.
inline int deep_search_horizon_cap(int commit_steps) {
    static_cast<void>(commit_steps);
    return kAdaptiveMaxHorizon;
}

// Adaptive depth belongs only to speculative candidates. The incumbent block
// is the no-writeback fallback and must retain the planner's original horizon;
// otherwise merely enabling the refiner changes executor input even when no
// candidate is admitted.
inline int incumbent_rollout_steps(
        int baseline_steps, const ProgressiveHorizons& candidate_horizons) {
    static_cast<void>(candidate_horizons);
    return std::max(0, baseline_steps);
}

// Causal evaluation and production adoption have different horizons.  The
// executor may install only the short communication prefix, while a deferred
// route lease needs paired evidence that the changed agent actually completes
// its next service.  A fleet p90 distance is not such a certificate, so replay
// the full available service window and fail closed if completion is absent.
inline int executor_service_eval_steps(
        int commit_steps, int service_window_steps, int available_steps) {
    if (available_steps <= 0) return 0;
    const int requested = std::max(commit_steps, service_window_steps);
    return std::min(available_steps, std::max(0, requested));
}

template <typename ActionType>
inline std::vector<std::vector<ActionType>> committed_prefix(
        const std::vector<std::vector<ActionType>>& block,
        int commit_steps) {
    const std::size_t prefix_size = static_cast<std::size_t>(
        std::max(0, commit_steps));
    std::vector<std::vector<ActionType>> result;
    result.reserve(block.size());
    for (const std::vector<ActionType>& actions : block) {
        const std::size_t end = std::min(prefix_size, actions.size());
        result.emplace_back(actions.begin(), actions.begin() + end);
    }
    return result;
}

// A staged-executor receipt proves only the prefix that was previewed. Fail
// closed to the incumbent on shape/length mismatch, and never leak an
// unpreviewed speculative suffix into the production executor.
template <typename ActionType>
inline std::vector<std::vector<ActionType>> executor_admitted_block(
        const std::vector<std::vector<ActionType>>& candidate,
        const std::vector<std::vector<ActionType>>& incumbent,
        int preview_steps) {
    if (preview_steps <= 0 || candidate.size() != incumbent.size()) {
        return incumbent;
    }
    std::vector<std::vector<ActionType>> admitted;
    admitted.reserve(candidate.size());
    for (std::size_t agent = 0; agent < candidate.size(); ++agent) {
        const std::size_t steps = std::min(
            static_cast<std::size_t>(preview_steps), incumbent[agent].size());
        if (candidate[agent].size() < steps) return incumbent;
        admitted.emplace_back(candidate[agent].begin(),
                              candidate[agent].begin() + steps);
    }
    return admitted;
}

inline long long progressive_window_budget_us(int time_limit_ms) {
    const long long requested_us =
        static_cast<long long>(std::max(0, time_limit_ms)) * 1000;
    return std::min(requested_us, kProgressiveWindowUs);
}

inline bool progressive_requested(int total_candidates) {
    return total_candidates > kProgressiveActivationIters;
}

// Preserve a clean causal comparison inside the candidate set: even ids vary
// only the physical portal route, while odd ids jointly vary route + priority.
// Without route-only candidates every detour is confounded by a priority swap.
inline bool portal_route_only_candidate(int candidate_id) {
    return candidate_id >= 0 &&
           candidate_id % kPortalRouteOnlyStride == 0;
}

inline int nearest_rank_percentile(std::vector<int> values, int percentile) {
    values.erase(std::remove_if(values.begin(), values.end(),
                                [](int value) { return value <= 0; }),
                 values.end());
    if (values.empty()) return 0;
    std::sort(values.begin(), values.end());
    const int bounded = std::max(1, std::min(100, percentile));
    const std::size_t rank =
        (static_cast<std::size_t>(bounded) * values.size() + 99) / 100;
    return values[rank - 1];
}

inline int ceil_scaled(int value, int numerator, int denominator) {
    if (value <= 0 || numerator <= 0 || denominator <= 0) return 0;
    const long long product = static_cast<long long>(value) * numerator;
    return static_cast<int>((product + denominator - 1) / denominator);
}

inline ProgressiveHorizons p90_progressive_horizons(
        const std::vector<int>& distances, int configured_cap) {
    ProgressiveHorizons result;
    const int cap = std::max(
        1, std::min(kAdaptiveMaxHorizon, configured_cap));
    result.p90_distance = nearest_rank_percentile(distances, 90);
    if (cap < kAdaptiveMinHorizon) {
        result.steps.push_back(cap);
        return result;
    }
    const int floor = std::min(kAdaptiveMinHorizon, cap);
    const int p90 = result.p90_distance;
    const int raw[] = {
        p90,
        ceil_scaled(p90, 3, 2),
        ceil_scaled(p90, 2, 1),
    };
    for (int value : raw) {
        const int step = std::max(floor, std::min(cap, value));
        if (result.steps.empty() || result.steps.back() != step) {
            result.steps.push_back(step);
        }
    }
    return result;
}

// The fixed H32/K256 arm is the structural incumbent for the adaptive search.
// Adaptive checkpoints are extension targets, never independent t0 rollouts.
inline std::vector<int> progressive_stage_steps(
        const ProgressiveHorizons& adaptive) {
    if (adaptive.steps.empty()) return {};
    const int final_steps = adaptive.steps.back();
    if (final_steps <= 0) return {};
    std::vector<int> stages = {
        std::min(kProgressiveIncumbentHorizon, final_steps)};
    for (int steps : adaptive.steps) {
        const int bounded = std::min(steps, final_steps);
        if (bounded > stages.back()) stages.push_back(bounded);
    }
    return stages;
}

inline std::vector<int> progressive_stage_deltas(
        const std::vector<int>& stages) {
    std::vector<int> deltas;
    int completed = 0;
    for (int target : stages) {
        if (target <= completed) continue;
        deltas.push_back(target - completed);
        completed = target;
    }
    return deltas;
}

inline int progressive_total_work(const std::vector<int>& stages) {
    const std::vector<int> deltas = progressive_stage_deltas(stages);
    return std::accumulate(deltas.begin(), deltas.end(), 0);
}

// Candidate identity is a pure function of the stage, never of elapsed wall
// time. The first rail is K256, intermediate extensions are K64, and the final
// validation is K32. A one-stage executor-reachable search keeps the complete
// K256 rail because it has no speculative extension stage.
inline int progressive_candidate_limit(int stage_index,
                                       int stage_count,
                                       int available) {
    if (stage_index < 0 || stage_index >= stage_count || available <= 0) {
        return 0;
    }
    int limit = kProgressiveIntermediateCandidates;
    if (stage_index == 0) {
        limit = kProgressiveIncumbentCandidates;
    } else if (stage_index + 1 == stage_count) {
        limit = kProgressiveFinalCandidates;
    }
    return std::min(available, limit);
}

// Partial fork-join output must never enter ranking. This converts deadline
// variance from "a different candidate subset" into an incumbent fallback.
inline bool progressive_batch_complete(int requested, int completed) {
    return requested > 0 && requested == completed;
}

inline bool should_publish_anytime_candidates(int stage_steps,
                                              int final_steps,
                                              int complete_candidates) {
    return final_steps > 0 && stage_steps >= final_steps &&
           complete_candidates > 0;
}

inline std::vector<int> candidate_ids(int first_id, int count) {
    if (first_id < 0 || count <= 0) return {};
    std::vector<int> ids(static_cast<std::size_t>(count));
    std::iota(ids.begin(), ids.end(), first_id);
    return ids;
}

inline bool should_start_progressive_stage(long long remaining_us,
                                           long long previous_stage_us,
                                           long long reserve_us) {
    if (remaining_us <= reserve_us) return false;
    if (previous_stage_us <= 0) return true;
    const long long predicted =
        previous_stage_us + (previous_stage_us + 3) / 4;
    return remaining_us >= reserve_us + predicted;
}

constexpr std::uint64_t kHashOffset = 1469598103934665603ULL;
constexpr std::uint64_t kHashPrime = 1099511628211ULL;
constexpr std::uint64_t kHashRowSeparator = 0x9e3779b97f4a7c15ULL;

inline std::uint64_t mix_hash(std::uint64_t current, std::uint64_t value) {
    return (current ^ value) * kHashPrime;
}

inline bool task_chain_better(const TaskChainValue& candidate,
                              const TaskChainValue& incumbent) {
    if (candidate.tasks_done != incumbent.tasks_done) {
        return candidate.tasks_done > incumbent.tasks_done;
    }
    return candidate.errands_done > incumbent.errands_done;
}

inline bool task_chain_not_worse(const TaskChainValue& candidate,
                                 const TaskChainValue& incumbent) {
    return !task_chain_better(incumbent, candidate);
}

inline bool door_capacity_better(const AnytimeValue& candidate,
                                 const AnytimeValue& incumbent) {
    if (candidate.door_overload_area != incumbent.door_overload_area) {
        return candidate.door_overload_area < incumbent.door_overload_area;
    }
    if (candidate.door_opposing_area != incumbent.door_opposing_area) {
        return candidate.door_opposing_area < incumbent.door_opposing_area;
    }
    if (candidate.door_occupancy_area != incumbent.door_occupancy_area) {
        return candidate.door_occupancy_area <
               incumbent.door_occupancy_area;
    }
    if (candidate.door_wait_area != incumbent.door_wait_area) {
        return candidate.door_wait_area < incumbent.door_wait_area;
    }
    if (candidate.door_queue_hold_area != incumbent.door_queue_hold_area) {
        return candidate.door_queue_hold_area < incumbent.door_queue_hold_area;
    }
    if (candidate.door_demand_square != incumbent.door_demand_square) {
        return candidate.door_demand_square < incumbent.door_demand_square;
    }
    return candidate.door_peak_queue < incumbent.door_peak_queue;
}

inline bool door_capacity_not_worse(const AnytimeValue& candidate,
                                    const AnytimeValue& incumbent) {
    return candidate.door_overload_area <= incumbent.door_overload_area &&
           candidate.door_opposing_area <= incumbent.door_opposing_area &&
           candidate.door_occupancy_area <=
               incumbent.door_occupancy_area &&
           candidate.door_wait_area <= incumbent.door_wait_area &&
           candidate.door_queue_hold_area <=
               incumbent.door_queue_hold_area &&
           candidate.door_demand_square <= incumbent.door_demand_square &&
           candidate.door_peak_queue <= incumbent.door_peak_queue;
}

inline bool anytime_upper_rank_better(
        const AnytimeUpperBound& candidate,
        const AnytimeUpperBound& incumbent) {
    if (task_chain_better(candidate.p90, incumbent.p90)) return true;
    if (task_chain_better(incumbent.p90, candidate.p90)) return false;
    return task_chain_better(candidate.horizon, incumbent.horizon);
}

// Admission is intentionally conservative: the candidate must reach both
// checkpoints, strictly improve the p90 task-chain, preserve the final
// task-chain, and never move predicted pressure into another door-capacity
// component. Door pressure is a safety rail, never an alternate objective:
// a capacity-only gain cannot justify replacing the incumbent.
inline bool anytime_admissible(const AnytimeValue& candidate,
                               const AnytimeValue& incumbent) {
    if (!candidate.p90_complete || !candidate.final_complete) return false;
    if (!task_chain_not_worse(candidate.committed, incumbent.committed)) {
        return false;
    }
    if (!task_chain_better(candidate.p90, incumbent.p90) ||
        !task_chain_not_worse(candidate.horizon, incumbent.horizon)) {
        return false;
    }
    return door_capacity_not_worse(candidate, incumbent);
}

inline bool anytime_rank_better(const AnytimeValue& candidate,
                                const AnytimeValue& incumbent,
                                AdmissionRankMode mode) {
    if (mode == AdmissionRankMode::kNearCommit &&
        candidate.near_commit_complete && incumbent.near_commit_complete) {
        if (candidate.task_area_near_commit !=
            incumbent.task_area_near_commit) {
            return candidate.task_area_near_commit >
                   incumbent.task_area_near_commit;
        }
        if (candidate.errand_area_near_commit !=
            incumbent.errand_area_near_commit) {
            return candidate.errand_area_near_commit >
                   incumbent.errand_area_near_commit;
        }
    }
    if (candidate.p90.tasks_done != incumbent.p90.tasks_done) {
        return candidate.p90.tasks_done > incumbent.p90.tasks_done;
    }
    if (candidate.task_area_p90 != incumbent.task_area_p90) {
        return candidate.task_area_p90 > incumbent.task_area_p90;
    }
    if (candidate.p90.errands_done != incumbent.p90.errands_done) {
        return candidate.p90.errands_done > incumbent.p90.errands_done;
    }
    if (candidate.errand_area_p90 != incumbent.errand_area_p90) {
        return candidate.errand_area_p90 > incumbent.errand_area_p90;
    }
    if (task_chain_better(candidate.horizon, incumbent.horizon)) return true;
    if (task_chain_better(incumbent.horizon, candidate.horizon)) return false;
    return door_capacity_better(candidate, incumbent);
}

inline bool anytime_rank_better(const AnytimeValue& candidate,
                                const AnytimeValue& incumbent) {
    return anytime_rank_better(
        candidate, incumbent, admission_rank_mode());
}

inline int anytime_best_index(
        const AnytimeValue& incumbent,
        const std::vector<AnytimeValue>& candidates) {
    AnytimeValue best = incumbent;
    int best_index = -1;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (anytime_admissible(candidates[i], incumbent) &&
            anytime_rank_better(candidates[i], best)) {
            best = candidates[i];
            best_index = static_cast<int>(i);
        }
    }
    return best_index;
}

inline bool anytime_branch_can_beat(
        const AnytimeValue& incumbent,
        const AnytimeValue& partial,
        const AnytimeUpperBound& optimistic) {
    if (!task_chain_not_worse(partial.committed, incumbent.committed)) {
        return false;
    }
    if (!door_capacity_not_worse(partial, incumbent)) return false;
    const TaskChainValue& p90_upper =
        partial.p90_complete ? partial.p90 : optimistic.p90;
    if (!task_chain_better(p90_upper, incumbent.p90)) return false;
    const TaskChainValue& final_upper =
        partial.final_complete ? partial.horizon : optimistic.horizon;
    return task_chain_not_worse(final_upper, incumbent.horizon);
}

inline std::vector<int> safe_progressive_survivors(
        const AnytimeValue& incumbent,
        const std::vector<AnytimeValue>& partial_values,
        const std::vector<AnytimeUpperBound>& optimistic_values) {
    const std::size_t count = std::min(
        partial_values.size(), optimistic_values.size());
    std::vector<int> survivors;
    for (std::size_t index = 0; index < count; ++index) {
        if (!anytime_branch_can_beat(
                incumbent, partial_values[index], optimistic_values[index])) {
            continue;
        }
        survivors.push_back(static_cast<int>(index));
    }
    return survivors;
}

// Stable content hash for one candidate action block. Row lengths are mixed
// explicitly so {{FW}, {W}} cannot alias {{FW, W}}. This is diagnostic only:
// selection continues to compare the realized AnytimeValue directly.
template <class ActionT>
inline std::uint64_t candidate_block_hash(
        const std::vector<std::vector<ActionT>>& block) {
    std::uint64_t hash = kHashOffset;
    hash = mix_hash(hash, static_cast<std::uint64_t>(block.size()));
    for (const auto& row : block) {
        hash = mix_hash(hash, static_cast<std::uint64_t>(row.size()));
        for (ActionT action : row) {
            hash = mix_hash(
                hash, static_cast<std::uint64_t>(
                          static_cast<std::int64_t>(action)) + 1ULL);
        }
        hash = mix_hash(hash, kHashRowSeparator);
    }
    return hash;
}

inline std::uint64_t anytime_value_hash(const AnytimeValue& value) {
    std::uint64_t hash = kHashOffset;
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(value.committed.tasks_done));
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(value.committed.errands_done));
    hash = mix_hash(hash, static_cast<std::uint64_t>(value.p90.tasks_done));
    hash = mix_hash(hash, static_cast<std::uint64_t>(value.p90.errands_done));
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(value.horizon.tasks_done));
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(value.horizon.errands_done));
    hash = mix_hash(hash, static_cast<std::uint64_t>(value.task_area_p90));
    hash = mix_hash(hash, static_cast<std::uint64_t>(value.errand_area_p90));
    hash = mix_hash(hash, static_cast<std::uint64_t>(value.p90_complete));
    hash = mix_hash(hash, static_cast<std::uint64_t>(value.final_complete));
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(
                        value.near_commit.tasks_done));
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(
                        value.near_commit.errands_done));
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(
                        value.task_area_near_commit));
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(
                        value.errand_area_near_commit));
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(value.near_commit_complete));
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(value.door_overload_area));
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(value.door_opposing_area));
    hash = mix_hash(
        hash, static_cast<std::uint64_t>(value.door_occupancy_area));
    hash = mix_hash(
        hash, static_cast<std::uint64_t>(value.door_wait_area));
    hash = mix_hash(
        hash, static_cast<std::uint64_t>(value.door_queue_hold_area));
    hash = mix_hash(hash,
                    static_cast<std::uint64_t>(value.door_demand_square));
    return mix_hash(hash,
                    static_cast<std::uint64_t>(value.door_peak_queue));
}

inline std::size_t unique_hash_count(
        const std::vector<std::uint64_t>& hashes) {
    return std::unordered_set<std::uint64_t>(hashes.begin(), hashes.end())
        .size();
}

// Deterministic work ownership: candidate i always belongs to i % threads.
// Thread scheduling therefore cannot change seeds, candidates, or reduction
// order. Empty work creates no workers; excessive requests clamp to work size.
inline std::vector<std::vector<int>> strided_shards(int work_items,
                                                    int requested_threads) {
    if (work_items <= 0) return {};
    const int threads = std::min(work_items, std::max(1, requested_threads));
    std::vector<std::vector<int>> shards(static_cast<std::size_t>(threads));
    for (int item = 0; item < work_items; ++item) {
        shards[static_cast<std::size_t>(item % threads)].push_back(item);
    }
    return shards;
}

struct ParallelTimeSummary {
    long long worker_total_us = 0;
    long long worker_min_us = 0;
    long long worker_p50_us = 0;
    long long worker_p95_us = 0;
    long long worker_max_us = 0;
    double effective_cores = 0.0;
};

inline ParallelTimeSummary summarize_parallel_times(
        const std::vector<long long>& worker_times_us, long long wall_us) {
    ParallelTimeSummary summary;
    if (worker_times_us.empty()) return summary;
    std::vector<long long> sorted = worker_times_us;
    std::sort(sorted.begin(), sorted.end());
    summary.worker_total_us =
        std::accumulate(sorted.begin(), sorted.end(), 0LL);
    summary.worker_min_us = sorted.front();
    summary.worker_p50_us = sorted[(sorted.size() - 1) / 2];
    const std::size_t p95_rank = (95 * sorted.size() + 99) / 100;
    summary.worker_p95_us = sorted[p95_rank - 1];
    summary.worker_max_us = sorted.back();
    summary.effective_cores =
        wall_us > 0 ? static_cast<double>(summary.worker_total_us) /
                          static_cast<double>(wall_us)
                    : 0.0;
    return summary;
}

// Mirror default_executor.cpp's staging formula, including its diagnostic
// override, and clamp to the action block the planner actually produced.
inline int resolve_commit_depth(int plan_depth, int min_comm_ms,
                                int action_ms, int max_counter,
                                int override_depth) {
    if (plan_depth <= 0) return 0;
    const long long denominator =
        static_cast<long long>(action_ms) * max_counter;
    int requested = plan_depth;
    if (denominator > 0) {
        requested = static_cast<int>(min_comm_ms / denominator) + 1;
    }
    if (override_depth > 0) requested = override_depth;
    return std::min(plan_depth, std::max(1, requested));
}

inline std::vector<int> remaining_task_chain(
        const std::vector<int>& errands, int next_index) {
    if (next_index < 0 || next_index >= static_cast<int>(errands.size())) {
        return {};
    }
    return std::vector<int>(errands.begin() + next_index, errands.end());
}

struct TaskChainReplaySummary {
    TaskChainValue value;
    std::vector<int> completed_by_agent;
    std::vector<arena::AgentState> final_states;
};

inline std::vector<int> completed_errands_by_agent_at(
        const arena::RunTrace& trace,
        const std::vector<std::vector<int>>& chains,
        int checkpoint_ticks) {
    std::vector<int> completed(chains.size(), 0);
    if (checkpoint_ticks <= 0) return completed;
    for (const arena::SegmentRecord& segment : trace.segments) {
        if (segment.end_tick >= checkpoint_ticks || segment.agent < 0 ||
            segment.agent >= static_cast<int>(chains.size())) {
            continue;
        }
        const std::size_t agent = static_cast<std::size_t>(segment.agent);
        if (completed[agent] < static_cast<int>(chains[agent].size())) {
            ++completed[agent];
        }
    }
    return completed;
}

inline TaskChainReplaySummary summarize_task_chain_replay(
        const arena::RunTrace& trace,
        const std::vector<std::vector<int>>& chains) {
    TaskChainReplaySummary summary;
    summary.completed_by_agent.assign(chains.size(), 0);
    summary.final_states = trace.final_states;
    for (const arena::SegmentRecord& segment : trace.segments) {
        if (segment.agent >= 0 &&
            segment.agent < static_cast<int>(chains.size())) {
            ++summary.completed_by_agent[
                static_cast<std::size_t>(segment.agent)];
        }
    }
    summary.value.errands_done = trace.errands_done;
    for (std::size_t index = 0; index < chains.size(); ++index) {
        if (!chains[index].empty() &&
            summary.completed_by_agent[index] >=
                static_cast<int>(chains[index].size())) {
            ++summary.value.tasks_done;
        }
    }
    return summary;
}

struct CheckpointValue {
    TaskChainValue completed;
    long long task_area = 0;
    long long errand_area = 0;
};

inline CheckpointValue checkpoint_value(
        const arena::RunTrace& trace,
        const std::vector<std::vector<int>>& chains,
        int checkpoint_ticks) {
    CheckpointValue result;
    if (checkpoint_ticks <= 0) return result;
    std::vector<int> completed_by_agent(chains.size(), 0);
    for (const arena::SegmentRecord& segment : trace.segments) {
        if (segment.end_tick >= checkpoint_ticks || segment.agent < 0) continue;
        const std::size_t agent = static_cast<std::size_t>(segment.agent);
        if (agent >= chains.size() || chains[agent].empty()) continue;
        ++completed_by_agent[agent];
        ++result.completed.errands_done;
        result.errand_area += checkpoint_ticks - segment.end_tick;
        if (completed_by_agent[agent] ==
            static_cast<int>(chains[agent].size())) {
            ++result.completed.tasks_done;
            result.task_area += checkpoint_ticks - segment.end_tick;
        }
    }
    return result;
}

inline AnytimeValue completion_curve_value(
        const arena::RunTrace& trace,
        const std::vector<std::vector<int>>& chains,
        int evaluated_ticks, int commit_ticks,
        int p90_ticks, int final_ticks) {
    const int evaluated = std::max(0, evaluated_ticks);
    const int commit_limit = std::min(evaluated, std::max(0, commit_ticks));
    const int p90_limit = std::min(evaluated, std::max(0, p90_ticks));
    const int final_limit = std::min(evaluated, std::max(0, final_ticks));
    const int near_ticks = std::max(0, commit_ticks) * kNearCommitMultiplier;
    const int near_limit = std::min(evaluated, near_ticks);
    const CheckpointValue committed =
        checkpoint_value(trace, chains, commit_limit);
    const CheckpointValue p90 = checkpoint_value(trace, chains, p90_limit);
    const CheckpointValue horizon =
        checkpoint_value(trace, chains, final_limit);
    const CheckpointValue near_commit =
        checkpoint_value(trace, chains, near_limit);
    return AnytimeValue{
        committed.completed, p90.completed, horizon.completed,
        p90.task_area, p90.errand_area,
        evaluated >= std::max(0, p90_ticks),
        evaluated >= std::max(0, final_ticks),
        near_commit.completed, near_commit.task_area, near_commit.errand_area,
        evaluated >= near_ticks};
}

inline TaskChainValue optimistic_horizon_upper_bound(
        const arena::Grid& grid,
        const TaskChainReplaySummary& partial,
        const std::vector<std::vector<int>>& chains,
        int remaining_action_steps) {
    TaskChainValue upper = partial.value;
    const int budget = std::max(0, remaining_action_steps);
    const std::size_t count = std::min(
        chains.size(),
        std::min(partial.completed_by_agent.size(),
                 partial.final_states.size()));
    for (std::size_t agent = 0; agent < count; ++agent) {
        int completed = std::max(0, partial.completed_by_agent[agent]);
        if (completed >= static_cast<int>(chains[agent].size())) continue;
        int location = partial.final_states[agent].loc;
        int spent = 0;
        while (completed < static_cast<int>(chains[agent].size())) {
            const int goal = chains[agent][static_cast<std::size_t>(completed)];
            int lower_bound = 0;
            if (grid.cols > 0 && location >= 0 && goal >= 0) {
                lower_bound =
                    std::abs(location / grid.cols - goal / grid.cols) +
                    std::abs(location % grid.cols - goal % grid.cols);
            }
            if (spent + lower_bound > budget) break;
            spent += lower_bound;
            location = goal;
            ++completed;
            ++upper.errands_done;
        }
        if (!chains[agent].empty() &&
            completed >= static_cast<int>(chains[agent].size())) {
            ++upper.tasks_done;
        }
    }
    return upper;
}

// Encode the lexicographic objective (tasks_done, errands_done) in one integer
// for the existing Metropolis machinery. `total_remaining_errands + 1` is a
// snapshot-derived radix, so one additional task dominates every possible
// within-episode difference in intermediate errand progress.
inline long long encode_task_chain_value(const TaskChainValue& value,
                                         long long total_remaining_errands) {
    const long long radix = std::max<long long>(0, total_remaining_errands) + 1;
    return value.tasks_done * radix + value.errands_done;
}

inline TaskChainValue summarize_task_chains(
        const arena::RunTrace& trace,
        const std::vector<std::vector<int>>& chains) {
    return summarize_task_chain_replay(trace, chains).value;
}

inline TaskChainReplaySummary replay_task_chain_summary(
        const arena::Grid& grid,
        const std::vector<arena::AgentState>& starts,
        const std::vector<std::vector<arena::Action>>& block,
        const std::vector<std::vector<int>>& chains, int max_counter,
        int window_ticks, std::uint64_t seed,
        std::vector<long long>* stuck_out) {
    const arena::RunTrace trace = ae::replay_candidate_chains(
        grid, starts, block, chains, max_counter, window_ticks, seed);
    if (stuck_out != nullptr) {
        stuck_out->assign(trace.max_stuck_streak.begin(),
                          trace.max_stuck_streak.end());
    }
    return summarize_task_chain_replay(trace, chains);
}

inline TaskChainValue replay_task_chains(
        const arena::Grid& grid,
        const std::vector<arena::AgentState>& starts,
        const std::vector<std::vector<arena::Action>>& block,
        const std::vector<std::vector<int>>& chains, int max_counter,
        int window_ticks, std::uint64_t seed,
        std::vector<long long>* stuck_out) {
    return replay_task_chain_summary(
        grid, starts, block, chains, max_counter, window_ticks, seed,
        stuck_out).value;
}

// E(plan): replay the whole committed block through the arena executor model
// (multi-tick counters, conflict resolution, wedges) and return the realized
// completion count. `stuck_out` (optional) receives the per-agent
// max-stuck-streak of THIS replay for the next destroy selection.
inline long long replay_completions(
        const arena::Grid& grid,
        const std::vector<arena::AgentState>& starts,
        const std::vector<std::vector<arena::Action>>& block,
        const std::vector<int>& goals, int max_counter, int window_ticks,
        std::uint64_t seed, std::vector<long long>* stuck_out) {
    const arena::RunTrace tr = ae::replay_candidate(
        grid, starts, block, goals, max_counter, window_ticks, seed);
    if (stuck_out != nullptr) {
        stuck_out->assign(tr.max_stuck_streak.begin(),
                          tr.max_stuck_streak.end());
    }
    return tr.errands_done;
}

}  // namespace AnnealExec
}  // namespace DPFork
