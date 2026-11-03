#include "SotaPlanner.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <limits>
#include <numeric>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace sota {
namespace {
using Clock = std::chrono::steady_clock;

constexpr int kHardHorizonCap = 16;
constexpr int kSafeHorizonCap = 6;
constexpr int kAggressiveHorizonCap = 12;
constexpr int kLargeAgentLnsCutoff = 5000;
constexpr int kLnsMinAgents = 20;
constexpr int kLnsMaxAgents = 200;
constexpr int kTimeGuardSlackMs = 4;
constexpr double kHugePenalty = 1.0e8;

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

bool env_true(const char* name) {
    const char* raw = std::getenv(name);
    if (!raw) return false;
    std::string v = lower(raw);
    return v == "1" || v == "true" || v == "yes" || v == "on" || v == "enabled";
}

PlannerSubmissionMode mode_from_env() {
    const char* raw = std::getenv("LORR_SOTA_MODE");
    std::string v = raw ? lower(raw) : "";
    if (v == "safe" || v == "safe-conservative" || v == "conservative") return PlannerSubmissionMode::SafeConservative;
    if (v == "learned" || v == "learned-ranker" || v == "sillm" || v == "sillm-lite") return PlannerSubmissionMode::LearnedRanker;
    return PlannerSubmissionMode::AggressiveFlow;
}

PlannerDomainMode domain_from_context(const SotaContext* c, const SharedEnvironment* env) {
    std::string name = env ? lower(env->map_name) : "";
    if (name.find("warehouse") != std::string::npos || name.find("sort") != std::string::npos) return PlannerDomainMode::WarehouseLaneGuided;
    if (name.find("maze") != std::string::npos || name.find("room") != std::string::npos) return PlannerDomainMode::MazeRoomCorridor;
    if (name.find("boston") != std::string::npos || name.find("city") != std::string::npos || name.find("orz") != std::string::npos || name.find("iron") != std::string::npos || name.find("game") != std::string::npos) return PlannerDomainMode::CityGameRegionGuided;
    if (name.find("random") != std::string::npos) return PlannerDomainMode::RandomSimple;
    MapMorphology m = c ? c->graph_summary().morphology : MapMorphology::Unknown;
    if (m == MapMorphology::Warehouse) return PlannerDomainMode::WarehouseLaneGuided;
    if (m == MapMorphology::Maze || m == MapMorphology::Room) return PlannerDomainMode::MazeRoomCorridor;
    if (m == MapMorphology::City || m == MapMorphology::GameTerrain || m == MapMorphology::Mixed) return PlannerDomainMode::CityGameRegionGuided;
    if (m == MapMorphology::Random) return PlannerDomainMode::RandomSimple;
    return PlannerDomainMode::RandomSimple;
}

int move_delta(int orientation, int cols) {
    if (orientation == 0) return 1;
    if (orientation == 1) return cols;
    if (orientation == 2) return -1;
    if (orientation == 3) return -cols;
    return 0;
}

int turn_cw(int o) { return o < 0 ? 0 : (o + 1) & 3; }
int turn_ccw(int o) { return o < 0 ? 0 : (o + 3) & 3; }

bool in_bounds(const SharedEnvironment* env, int loc) {
    return env && loc >= 0 && loc < env->rows * env->cols;
}

bool map_passable(const SharedEnvironment* env, int loc) {
    return in_bounds(env, loc) && (loc >= static_cast<int>(env->map.size()) || env->map[loc] == 0);
}

int next_location_for_action(const State& s, Action a, const SharedEnvironment* env) {
    if (!env || s.location < 0) return s.location;
    if (a != Action::FW) return s.location;
    int loc = s.location + move_delta(s.orientation, env->cols);
    int row = s.location / std::max(1, env->cols);
    int col = s.location % std::max(1, env->cols);
    int nrow = loc / std::max(1, env->cols);
    int ncol = loc % std::max(1, env->cols);
    if (!in_bounds(env, loc)) return -1;
    if (std::abs(row - nrow) + std::abs(col - ncol) != 1) return -1;
    if (!map_passable(env, loc)) return -1;
    return loc;
}

int orientation_after(Action a, int orientation) {
    if (a == Action::CR) return turn_cw(orientation);
    if (a == Action::CCR) return turn_ccw(orientation);
    return orientation;
}

int manhattan(const SharedEnvironment* env, int a, int b) {
    if (!env || a < 0 || b < 0 || env->cols <= 0) return kUnreachableDistance;
    return std::abs(a / env->cols - b / env->cols) + std::abs(a % env->cols - b % env->cols);
}

int first_goal_for_agent(const SharedEnvironment* env, int agent) {
    if (!env || agent < 0 || agent >= static_cast<int>(env->goal_locations.size()) || env->goal_locations[agent].empty()) return -1;
    return env->goal_locations[agent].front().first;
}

int dynamic_occupancy_at(const SharedEnvironment* env, int loc, int except_agent = -1) {
    if (!env || loc < 0) return 0;
    const auto& states = env->system_states.empty() ? env->curr_states : env->system_states;
    int count = 0;
    for (int i = 0; i < static_cast<int>(states.size()); ++i) {
        if (i != except_agent && states[i].location == loc) ++count;
    }
    return count;
}

int direction_toward(const SharedEnvironment* env, int from, int to) {
    if (!env || from < 0 || to < 0 || env->cols <= 0) return -1;
    int fr = from / env->cols, fc = from % env->cols;
    int tr = to / env->cols, tc = to % env->cols;
    if (std::abs(tc - fc) >= std::abs(tr - fr)) return tc >= fc ? 0 : 2;
    return tr >= fr ? 1 : 3;
}

int adaptive_horizon(const SharedEnvironment* env, PlannerSubmissionMode mode) {
    if (!env) return 1;
    int denom = std::max(1, env->action_time * std::max(1, env->max_counter));
    int base = env->min_planner_communication_time / denom + 1;
    int slack = mode == PlannerSubmissionMode::SafeConservative ? 1 : 2;
    int cap = mode == PlannerSubmissionMode::SafeConservative ? kSafeHorizonCap : kAggressiveHorizonCap;
    if (mode == PlannerSubmissionMode::LearnedRanker) cap = kAggressiveHorizonCap;
    return std::max(1, std::min(kHardHorizonCap, std::min(cap, base + slack)));
}

struct LearnedRanker {
    bool requested = false;
    bool enabled = false;
    std::array<double,4> bias{{0.0, 0.0, 0.0, 0.0}};

    static LearnedRanker load(PlannerSubmissionMode mode) {
        LearnedRanker r;
        r.requested = (mode == PlannerSubmissionMode::LearnedRanker);
        if (!r.requested) return r;
        if (!env_true("LORR_SOTA_ENABLE_LEARNED_RANKER") || !env_true("LORR_SOTA_LEARNED_VALIDATED")) return r;
        const char* path = std::getenv("LORR_SOTA_SILLM_RANKER_PATH");
        if (!path || std::string(path).empty()) return r;
        std::ifstream in(path);
        if (!in) return r;
        std::string key;
        bool loaded = false;
        while (in >> key) {
            key = lower(key);
            if (key == "bias") {
                if (in >> r.bias[0] >> r.bias[1] >> r.bias[2] >> r.bias[3]) loaded = true;
            } else {
                double v = 0.0;
                if (!(in >> v)) break;
                if (key == "fw") r.bias[0] = v, loaded = true;
                else if (key == "cr") r.bias[1] = v, loaded = true;
                else if (key == "ccr") r.bias[2] = v, loaded = true;
                else if (key == "w") r.bias[3] = v, loaded = true;
            }
        }
        r.enabled = loaded;
        return r;
    }
};

int action_index(Action a) {
    if (a == Action::FW) return 0;
    if (a == Action::CR) return 1;
    if (a == Action::CCR) return 2;
    return 3;
}

Action action_by_index(int i) {
    static const std::array<Action,4> acts{{Action::FW, Action::CR, Action::CCR, Action::W}};
    return acts[std::max(0, std::min(3, i))];
}

long long edge_key(int from, int to) {
    return (static_cast<long long>(from) << 32) ^ static_cast<unsigned int>(to);
}

bool deadline_close(Clock::time_point deadline) {
    return Clock::now() + std::chrono::milliseconds(kTimeGuardSlackMs) >= deadline;
}


class ScopedStateView {
public:
    ScopedStateView(SharedEnvironment* env, const std::vector<State>& states) noexcept : env_(env) {
        if (!env_) return;
        use_system_ = !env_->system_states.empty();
        std::vector<State>& slot = use_system_ ? env_->system_states : env_->curr_states;
        saved_.swap(slot);
        slot = states;
        active_ = true;
    }
    ~ScopedStateView() noexcept {
        if (!active_ || !env_) return;
        std::vector<State>& slot = use_system_ ? env_->system_states : env_->curr_states;
        slot.swap(saved_);
    }
    ScopedStateView(const ScopedStateView&) = delete;
    ScopedStateView& operator=(const ScopedStateView&) = delete;
    const std::vector<State>& states() const noexcept {
        static const std::vector<State> empty;
        if (!env_) return empty;
        return use_system_ ? env_->system_states : env_->curr_states;
    }
private:
    SharedEnvironment* env_ = nullptr;
    bool use_system_ = false;
    bool active_ = false;
    std::vector<State> saved_;
};

struct PlannerScratch {
    std::shared_ptr<SotaContext> context;
    SharedEnvironment* env = nullptr;
    PlannerRunSummary* summary = nullptr;
    LearnedRanker learned;
    Clock::time_point deadline;
    std::vector<int> occupancy;
    std::vector<int> target_owner;
    std::vector<int> action_target;
    std::vector<unsigned char> fixed;
    std::vector<unsigned char> visiting;
    std::vector<Action> result;
    std::unordered_set<long long> fixed_edges;
    int agents = 0;
    int step = 0;
};

bool is_safe_action(Action a, const State& s, int agent, const PlannerScratch& scratch) {
    const SharedEnvironment* env = scratch.env;
    if (!env || agent < 0) return false;
    if (a == Action::NA) return false;
    if (s.delay.inDelay) return a == Action::W;
    if (a == Action::FW) {
        int to = next_location_for_action(s, a, env);
        if (to < 0) return false;
        if (scratch.context && !scratch.context->passable(to)) return false;
        int owner = to < static_cast<int>(scratch.target_owner.size()) ? scratch.target_owner[to] : -1;
        if (owner >= 0 && owner != agent) return false;
        if (scratch.fixed_edges.find(edge_key(to, s.location)) != scratch.fixed_edges.end()) return false;
    }
    return true;
}

SillmLiteFeatures make_features(int agent_id, const State& state, int target, SharedEnvironment* env, const SotaContext* c, const std::vector<int>* occupancy = nullptr) {
    auto occupancy_at = [&](int loc) {
        if (occupancy && loc >= 0 && loc < static_cast<int>(occupancy->size())) {
            int owner = (*occupancy)[loc];
            return (owner >= 0 && owner != agent_id) ? 1 : 0;
        }
        return dynamic_occupancy_at(env, loc, agent_id);
    };
    SillmLiteFeatures f;
    f.agent_id = agent_id;
    f.location = state.location;
    f.target = target;
    f.target_direction = direction_toward(env, state.location, target);
    f.orientation = state.orientation;
    f.counter = state.counter.count;
    if (env && agent_id >= 0 && agent_id < static_cast<int>(env->staged_actions.size())) f.staged_queue_depth = static_cast<int>(env->staged_actions[agent_id].size());
    f.local_occupancy = occupancy_at(state.location);
    if (c && state.location >= 0) {
        f.bottleneck_id = c->corridor_id(state.location);
        const GuidanceCell& g = c->guidance(state.location);
        f.dynamic_guidance_direction = g.preferred_direction;
        f.dynamic_metering_score = g.metering_score;
        if (target >= 0) {
            int rid = c->region_id(target);
            const auto& regs = c->regions();
            if (rid >= 0 && rid < static_cast<int>(regs.size()) && regs[rid].free_cells > 0) {
                f.target_region_density = double(regs[rid].dynamic_occupancy) / double(regs[rid].free_cells);
            }
        }
    }
    if (env && state.location >= 0 && env->cols > 0) {
        int center_r = state.location / env->cols;
        int center_c = state.location % env->cols;
        int idx = 0;
        for (int dr = -2; dr <= 2; ++dr) {
            for (int dc = -2; dc <= 2; ++dc) {
                int r = center_r + dr, col = center_c + dc;
                int loc = r * env->cols + col;
                int value = 1;
                if (r >= 0 && r < env->rows && col >= 0 && col < env->cols && map_passable(env, loc)) value = occupancy_at(loc) ? 2 : 0;
                f.local_patch[idx++] = value;
            }
        }
    }
    f.delay_bits[0] = state.delay.inDelay ? 1 : 0;
    f.delay_bits[1] = state.counter.count > 0 ? 1 : 0;
    f.delay_bits[2] = state.current_action != Action::NA ? 1 : 0;
    f.delay_bits[3] = (env && agent_id >= 0 && agent_id < static_cast<int>(env->system_states.size()) && env->system_states[agent_id].delay.inDelay) ? 1 : 0;
    return f;
}

ActionRankingDebug rank_actions_internal(int agent_id,
                                         const State& state,
                                         int target,
                                         SharedEnvironment* env,
                                         const std::shared_ptr<SotaContext>& context,
                                         PlannerRunSummary* summary,
                                         const LearnedRanker* learned,
                                         const std::vector<int>* occupancy = nullptr,
                                         const std::vector<int>* target_owner = nullptr) {
    ActionRankingDebug debug;
    const SotaContext* c = context && context->ready() ? context.get() : nullptr;
    SillmLiteFeatures features;
    if (learned && learned->enabled) features = make_features(agent_id, state, target, env, c, occupancy);
    std::array<std::pair<double, Action>,4> scored;
    for (int i = 0; i < 4; ++i) {
        Action a = action_by_index(i);
        int next_loc = (a == Action::FW) ? next_location_for_action(state, a, env) : state.location;
        int next_ori = orientation_after(a, state.orientation);
        double score = 0.0;
        if (a == Action::FW && next_loc < 0) score += kHugePenalty;
        if (a == Action::W && target >= 0 && state.location != target) score += 4.0;
        if (a == Action::CR || a == Action::CCR) score += 0.6;
        if (state.counter.count > 0 || state.current_action != Action::NA) score -= (a == state.current_action ? 1.2 : 0.0);
        if (target >= 0) {
            const bool exact_distance_ok = c && c->graph_summary().distance_mode == DistanceMode::SmallExact;
            int d = exact_distance_ok ? c->distance(next_loc, target) : manhattan(env, next_loc, target);
            if (d >= kUnreachableDistance) score += kHugePenalty * 0.5;
            else score += static_cast<double>(d);
            int desired = direction_toward(env, next_loc, target);
            if (desired >= 0) {
                if (next_ori != desired) score += 0.35;
                if (a == Action::FW && state.orientation == desired) score -= 0.35;
            }
        }
        int occ = occupancy && next_loc >= 0 && next_loc < static_cast<int>(occupancy->size()) ? (*occupancy)[next_loc] : dynamic_occupancy_at(env, next_loc, agent_id);
        if (a == Action::FW) score += 2.0 * occ;
        if (target_owner && next_loc >= 0 && next_loc < static_cast<int>(target_owner->size()) && (*target_owner)[next_loc] >= 0 && (*target_owner)[next_loc] != agent_id) score += kHugePenalty;
        if (c && next_loc >= 0) {
            const BottleneckFeature& b = c->bottleneck(next_loc);
            const GuidanceCell& g = c->guidance(next_loc);
            if (summary) summary->used_context_guidance = true;
            double domain_weight = 1.0;
            if (summary && summary->domain_mode == PlannerDomainMode::RandomSimple) domain_weight = 0.05;
            else if (summary && summary->domain_mode == PlannerDomainMode::MazeRoomCorridor) domain_weight = 1.6;
            else if (summary && summary->domain_mode == PlannerDomainMode::WarehouseLaneGuided) domain_weight = 1.25;
            else if (summary && summary->domain_mode == PlannerDomainMode::CityGameRegionGuided) domain_weight = 1.15;
            score += domain_weight * (3.0 * b.centrality + 2.0 * b.delay_sensitivity + 1.5 * g.metering_score);
            if (a == Action::FW && g.preferred_direction >= 0) {
                if (state.orientation == g.preferred_direction) score -= (summary && summary->domain_mode == PlannerDomainMode::WarehouseLaneGuided ? 1.1 : 0.45);
                else score += 0.4;
                if (summary) summary->used_dynamic_guidance = true;
            }
            int current_corridor = c->corridor_id(state.location);
            int next_corridor = c->corridor_id(next_loc);
            if (a == Action::FW && current_corridor >= 0 && next_corridor < 0) score -= 1.25; // reward clearing bottlenecks.
            if (a == Action::FW && next_corridor >= 0 && state.delay.inDelay) score += 2.0;
            int rid = c->region_id(next_loc);
            const auto& regs = c->regions();
            if (rid >= 0 && rid < static_cast<int>(regs.size()) && regs[rid].free_cells > 0) {
                score += 3.0 * double(regs[rid].dynamic_occupancy) / double(regs[rid].free_cells);
                if (regs[rid].dynamic_delayed > 0) score += 0.6 * regs[rid].dynamic_delayed;
            }
            int target_rid = c->region_id(target);
            if (target_rid >= 0 && target_rid < static_cast<int>(regs.size()) && regs[target_rid].free_cells > 0) {
                score += 1.25 * double(regs[target_rid].dynamic_occupancy) / double(regs[target_rid].free_cells);
                if (a == Action::FW && regs[target_rid].dynamic_delayed > 0) score += 0.25 * regs[target_rid].dynamic_delayed;
            }
        }
        if (learned && learned->enabled) {
            score -= learned->bias[i];
            if (summary) {
                summary->learned_ranker_used = true;
                ++summary->advisory_rankings_used;
            }
            debug.learned_prior_used = true;
        }
        scored[i] = {score, a};
        debug.scores[i] = score;
    }
    std::stable_sort(scored.begin(), scored.end(), [](const auto& l, const auto& r) { return l.first < r.first; });
    for (int i = 0; i < 4; ++i) debug.actions[i] = scored[i].second;
    if (next_location_for_action(state, Action::FW, env) < 0) debug.safety_filtered = true;
    return debug;
}

bool claim_action(int agent, Action action, PlannerScratch& scratch) {
    const State& state = scratch.env->system_states.empty() ? scratch.env->curr_states[agent] : scratch.env->system_states[agent];
    int target = action == Action::FW ? next_location_for_action(state, action, scratch.env) : state.location;
    if (action == Action::FW && target < 0) return false;
    const int from = agent < static_cast<int>(scratch.env->system_states.size()) ? scratch.env->system_states[agent].location : -1;
    scratch.result[agent] = action;
    scratch.action_target[agent] = target;
    scratch.fixed[agent] = 1;
    if (action == Action::FW && from >= 0 && target >= 0) scratch.fixed_edges.insert(edge_key(from, target));
    if (target >= 0 && target < static_cast<int>(scratch.target_owner.size())) scratch.target_owner[target] = agent;
    return true;
}

bool resolve_agent(int agent, PlannerScratch& scratch, int depth) {
    if (agent < 0 || agent >= scratch.agents) return true;
    if (scratch.fixed[agent]) return true;
    if (scratch.visiting[agent]) return claim_action(agent, Action::W, scratch);
    if (deadline_close(scratch.deadline)) {
        if (scratch.summary) scratch.summary->hit_time_guard = true;
        return claim_action(agent, Action::W, scratch);
    }
    scratch.visiting[agent] = 1;
    const State& state = scratch.env->system_states.empty() ? scratch.env->curr_states[agent] : scratch.env->system_states[agent];
    int target = first_goal_for_agent(scratch.env, agent);
    if (target < 0) target = state.location;
    ActionRankingDebug ranking = rank_actions_internal(agent, state, target, scratch.env, scratch.context, scratch.summary, &scratch.learned, &scratch.occupancy, &scratch.target_owner);
    bool learned_prefers_fw = scratch.learned.enabled && scratch.learned.bias[0] >= scratch.learned.bias[1] && scratch.learned.bias[0] >= scratch.learned.bias[2] && scratch.learned.bias[0] >= scratch.learned.bias[3];
    bool learned_fw_unsafe = ranking.learned_prior_used && (ranking.actions[0] == Action::FW || learned_prefers_fw) && !is_safe_action(Action::FW, state, agent, scratch);
    if (learned_fw_unsafe && scratch.summary) ++scratch.summary->unsafe_learned_suggestions_rejected;
    const bool inherit = scratch.agents <= 3000;
    for (Action action : ranking.actions) {
        if (!is_safe_action(action, state, agent, scratch)) continue;
        int to = action == Action::FW ? next_location_for_action(state, action, scratch.env) : state.location;
        int blocker = -1;
        if (action == Action::FW && to >= 0 && to < static_cast<int>(scratch.occupancy.size())) blocker = scratch.occupancy[to];
        if (blocker >= 0 && blocker != agent && inherit && depth < 8) {
            if (!resolve_agent(blocker, scratch, depth + 1)) continue;
            // Recheck after inherited assignment.
            if (!is_safe_action(action, state, agent, scratch)) continue;
        } else if (blocker >= 0 && blocker != agent && action == Action::FW) {
            continue;
        }
        scratch.visiting[agent] = 0;
        return claim_action(agent, action, scratch);
    }
    scratch.visiting[agent] = 0;
    return claim_action(agent, Action::W, scratch);
}

std::vector<int> priority_order(const SharedEnvironment* env, const SotaContext* context, const PlannerRunSummary& summary) {
    int n = env ? env->num_of_agents : 0;
    const auto& states = env->system_states.empty() ? env->curr_states : env->system_states;
    const bool exact_distance_ok = context && context->graph_summary().distance_mode == DistanceMode::SmallExact;
    std::vector<std::pair<double,int>> keyed;
    keyed.reserve(n);
    for (int a = 0; a < n; ++a) {
        const State& sa = states[a];
        double p = 0.0;
        if (sa.counter.count > 0 || sa.current_action != Action::NA) p -= 100.0;
        if (sa.delay.inDelay) p += 50.0;
        if (context) {
            p -= 10.0 * context->bottleneck(sa.location).centrality;
            if (summary.domain_mode == PlannerDomainMode::MazeRoomCorridor) p -= context->corridor_id(sa.location) >= 0 ? 2.0 : 0.0;
        }
        int target = first_goal_for_agent(env, a);
        if (target >= 0) p += (context && exact_distance_ok) ? context->distance(sa.location, target) : manhattan(env, sa.location, target);
        keyed.push_back({p, a});
    }
    std::stable_sort(keyed.begin(), keyed.end(), [](const auto& l, const auto& r) { return l.first != r.first ? l.first < r.first : l.second < r.second; });
    std::vector<int> order;
    order.reserve(n);
    for (const auto& kv : keyed) order.push_back(kv.second);
    return order;
}

void run_hotspot_repair(PlannerScratch& scratch, std::vector<Action>& actions) {
    PlannerRunSummary& summary = *scratch.summary;
    if (summary.submission_mode == PlannerSubmissionMode::SafeConservative) return;
    const auto repair_deadline = std::min(scratch.deadline, Clock::now() + std::chrono::milliseconds(summary.submission_mode == PlannerSubmissionMode::AggressiveFlow ? 12 : 6));
    auto repair_time_expired = [&]() { return Clock::now() >= repair_deadline || deadline_close(scratch.deadline); };
    summary.lns_enabled = scratch.agents < kLargeAgentLnsCutoff;
    if (!summary.lns_enabled) {
        summary.lns_disabled_large_n = true;
        return;
    }
    summary.lns_attempted = true;
    std::vector<int> candidates;
    candidates.reserve(kLnsMaxAgents);
    const auto& states = scratch.env->system_states.empty() ? scratch.env->curr_states : scratch.env->system_states;
    for (int a = 0; a < scratch.agents && static_cast<int>(candidates.size()) < kLnsMaxAgents; ++a) {
        if (repair_time_expired()) { summary.lns_time_guard_hit = true; return; }
        int next = actions[a] == Action::FW ? next_location_for_action(states[a], Action::FW, scratch.env) : states[a].location;
        bool hot = false;
        if (scratch.context) {
            const BottleneckFeature& b = scratch.context->bottleneck(next);
            hot = b.centrality > 0.2f || b.delay_sensitivity > 0.2f || scratch.context->corridor_id(next) >= 0;
        }
        if (!hot && scratch.agents <= 200 && a < kLnsMinAgents) hot = true;
        if (hot) candidates.push_back(a);
    }
    summary.lns_agents_considered = static_cast<int>(candidates.size());
    if (static_cast<int>(candidates.size()) < kLnsMinAgents) return;
    std::unordered_set<int> candidate_set(candidates.begin(), candidates.end());
    std::vector<int> local_owner(scratch.target_owner.size(), -1);
    for (int a = 0; a < scratch.agents; ++a) {
        int to = scratch.action_target[a];
        if (to >= 0 && to < static_cast<int>(local_owner.size()) && candidate_set.find(a) == candidate_set.end()) local_owner[to] = a;
    }
    int repaired = 0;
    const int local_window = std::min(4, std::max(1, summary.planned_horizon));
    std::vector<std::unordered_map<int,int>> window_reservations(local_window);
    for (int a = 0; a < scratch.agents; ++a) {
        if (candidate_set.find(a) != candidate_set.end()) continue;
        int to = scratch.action_target[a];
        if (to >= 0) window_reservations[0][to] = a;
    }
    for (int a : candidates) {
        if (repair_time_expired()) { summary.lns_time_guard_hit = true; break; }
        State sim = states[a];
        int target = first_goal_for_agent(scratch.env, a);
        if (target < 0) target = sim.location;
        Action first_action = Action::NA;
        int first_target = -1;
        bool found_window = true;
        for (int t = 0; t < local_window; ++t) {
            ActionRankingDebug rank = rank_actions_internal(a, sim, target, scratch.env, scratch.context, &summary, &scratch.learned, &scratch.occupancy, nullptr);
            bool chosen = false;
            for (Action action : rank.actions) {
                int to = action == Action::FW ? next_location_for_action(sim, action, scratch.env) : sim.location;
                if (action == Action::FW && to < 0) continue;
                auto it = window_reservations[t].find(to);
                if (it != window_reservations[t].end() && it->second != a) continue;
                window_reservations[t][to] = a;
                if (t == 0) { first_action = action; first_target = to; }
                if (action == Action::FW && to >= 0) sim.location = to;
                sim.orientation = orientation_after(action, sim.orientation);
                sim.current_action = action;
                sim.counter.count = 0;
                chosen = true;
                break;
            }
            if (!chosen) { found_window = false; break; }
        }
        if (found_window && first_action != Action::NA) {
            actions[a] = first_action;
            scratch.action_target[a] = first_target;
            if (first_target >= 0 && first_target < static_cast<int>(local_owner.size())) local_owner[first_target] = a;
            ++repaired;
        }
    }
    summary.lns_agents_repaired = repaired;
}

} // namespace

const char* planner_submission_mode_name(PlannerSubmissionMode mode) {
    switch (mode) {
        case PlannerSubmissionMode::SafeConservative: return "safe-conservative";
        case PlannerSubmissionMode::AggressiveFlow: return "aggressive-flow";
        case PlannerSubmissionMode::LearnedRanker: return "learned-ranker";
    }
    return "unknown";
}

const char* planner_domain_mode_name(PlannerDomainMode mode) {
    switch (mode) {
        case PlannerDomainMode::MazeRoomCorridor: return "maze-room-corridor";
        case PlannerDomainMode::RandomSimple: return "random-simple";
        case PlannerDomainMode::WarehouseLaneGuided: return "warehouse-lane-guided";
        case PlannerDomainMode::CityGameRegionGuided: return "city-game-region-guided";
        case PlannerDomainMode::Unknown: return "unknown";
    }
    return "unknown";
}

bool SotaPlanner::initialize(int preprocess_time_limit, SharedEnvironment* env) noexcept {
    try {
        auto context = SotaContext::for_environment(env);
        ScopedTimer timer(context.get(), SotaComponent::Preprocess);
        return context->initialize(env, preprocess_time_limit);
    } catch (...) {
        return false;
    }
}

bool SotaPlanner::plan(int time_limit, Plan& plan, SharedEnvironment* env) noexcept {
    try {
        auto context = SotaContext::for_environment(env);
        if (!env || !context->ready()) return false;
        context->update_dynamic_state(env);
        ScopedTimer timer(context.get(), SotaComponent::Planner);
        last_run_ = PlannerRunSummary();
        last_run_.submission_mode = mode_from_env();
        last_run_.domain_mode = domain_from_context(context.get(), env);
        last_run_.agents = env->num_of_agents;
        last_run_.requested_horizon = adaptive_horizon(env, last_run_.submission_mode);
        last_run_.planned_horizon = last_run_.requested_horizon;
        if (env->num_of_agents >= kLargeAgentLnsCutoff) {
            last_run_.lns_disabled_large_n = true;
            last_run_.lns_enabled = false;
        } else {
            last_run_.lns_enabled = (last_run_.submission_mode != PlannerSubmissionMode::SafeConservative);
        }
        LearnedRanker learned = LearnedRanker::load(last_run_.submission_mode);
        last_run_.learned_ranker_requested = learned.requested;
        last_run_.learned_ranker_enabled = learned.enabled;

        const int n = std::max(0, env->num_of_agents);
        if (static_cast<int>(env->system_states.size()) < n && static_cast<int>(env->curr_states.size()) < n) return false;
        plan.actions.assign(n, std::vector<Action>());
        Clock::time_point deadline = Clock::now() + std::chrono::milliseconds(std::max(1, time_limit) - kTimeGuardSlackMs);
        if (time_limit <= kTimeGuardSlackMs) deadline = Clock::now();

        std::vector<State> simulated = env->system_states.empty() ? env->curr_states : env->system_states;
        if (static_cast<int>(simulated.size()) < n) simulated.resize(n);
        for (int h = 0; h < last_run_.planned_horizon; ++h) {
            if (deadline_close(deadline)) {
                last_run_.hit_time_guard = true;
                last_run_.planned_horizon = std::max(1, h);
                break;
            }
            ScopedStateView state_view(env, simulated);
            PlannerScratch scratch;
            scratch.context = context;
            scratch.env = env;
            scratch.summary = &last_run_;
            scratch.learned = learned;
            scratch.deadline = deadline;
            scratch.agents = n;
            scratch.step = h;
            scratch.occupancy.assign(env->rows * env->cols, -1);
            scratch.target_owner.assign(env->rows * env->cols, -1);
            scratch.action_target.assign(n, -1);
            scratch.fixed.assign(n, 0);
            scratch.visiting.assign(n, 0);
            scratch.result.assign(n, Action::W);
            const auto& states = state_view.states();
            for (int a = 0; a < n; ++a) {
                int loc = a < static_cast<int>(states.size()) ? states[a].location : -1;
                if (loc >= 0 && loc < static_cast<int>(scratch.occupancy.size()) && scratch.occupancy[loc] < 0) scratch.occupancy[loc] = a;
            }
            std::vector<int> order = priority_order(env, context.get(), last_run_);
            for (int agent : order) resolve_agent(agent, scratch, 0);
            run_hotspot_repair(scratch, scratch.result);
            for (int a = 0; a < n; ++a) {
                if (plan.actions[a].empty() && scratch.result[a] == Action::NA) {
                    scratch.result[a] = Action::W;
                    ++last_run_.fallback_actions;
                }
                plan.actions[a].push_back(scratch.result[a]);
                State& s = simulated[a];
                if (scratch.result[a] == Action::FW) {
                    int to = next_location_for_action(s, Action::FW, env);
                    if (to >= 0) s.location = to;
                }
                s.orientation = orientation_after(scratch.result[a], s.orientation);
                s.current_action = scratch.result[a];
                s.counter.count = 0;
                s.timestep += 1;
            }
        }
        for (int a = 0; a < n; ++a) {
            if (plan.actions[a].empty()) {
                plan.actions[a].push_back(Action::W);
                ++last_run_.empty_action_agents;
                ++last_run_.fallback_actions;
            }
        }
        context->telemetry().record_planner_summary(last_run_.planned_horizon, last_run_.lns_attempted, last_run_.lns_agents_considered, last_run_.learned_ranker_used, last_run_.hit_time_guard);
        return true;
    } catch (...) {
        return false;
    }
}

void SotaPlanner::observe_plan(const Plan& plan, SharedEnvironment* env) noexcept {
    try {
        long long empty = 0;
        for (const auto& actions : plan.actions) if (actions.empty()) ++empty;
        auto context = SotaContext::for_environment(env);
        context->telemetry().record_stale_plan_events(empty);
        context->telemetry().flush_if_enabled();
    } catch (...) {}
}

ActionRankingDebug SotaPlanner::rank_actions_for_test(int agent_id, const State& state, int target, SharedEnvironment* env) noexcept {
    try {
        auto context = SotaContext::for_environment(env);
        if (env && !context->ready()) context->initialize(env, 1000);
        PlannerRunSummary summary;
        summary.submission_mode = mode_from_env();
        summary.domain_mode = domain_from_context(context.get(), env);
        return rank_actions_internal(agent_id, state, target, env, context, &summary, nullptr, nullptr, nullptr);
    } catch (...) {
        ActionRankingDebug d;
        d.actions = {{Action::W, Action::CR, Action::CCR, Action::FW}};
        d.safety_filtered = true;
        return d;
    }
}

SillmLiteFeatures SotaPlanner::extract_sillm_features_for_test(int agent_id, const State& state, int target, SharedEnvironment* env) noexcept {
    try {
        auto context = SotaContext::for_environment(env);
        if (env && !context->ready()) context->initialize(env, 1000);
        return make_features(agent_id, state, target, env, context.get(), nullptr);
    } catch (...) {
        return SillmLiteFeatures();
    }
}

} // namespace sota
