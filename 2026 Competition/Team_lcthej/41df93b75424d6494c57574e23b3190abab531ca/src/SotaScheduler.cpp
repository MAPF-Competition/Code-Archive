#include "SotaScheduler.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace sota {
namespace {

constexpr int kInvalidTask = -1;
constexpr int kCostInfinity = kUnreachableDistance / 4;
constexpr int kSmallAgentLimit = 700;
constexpr int kMediumAgentLimit = 3000;
constexpr long long kSmallPairLimit = 160000LL;
constexpr int kMaxEdges = 350000;

bool env_flag_enabled(const char* name) {
    const char* value = std::getenv(name);
    if (!value) return false;
    std::string v(value);
    std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c){ return static_cast<char>(std::tolower(c)); });
    return v == "1" || v == "true" || v == "yes" || v == "on";
}

int current_time(const SharedEnvironment* env) { return env ? std::max(env->system_timestep, env->curr_timestep) : 0; }
int map_cells(const SharedEnvironment* env) { return (!env || env->rows <= 0 || env->cols <= 0) ? 0 : env->rows * env->cols; }
bool location_in_bounds(const SharedEnvironment* env, int loc) { return env && loc >= 0 && loc < map_cells(env); }
bool fallback_passable(const SharedEnvironment* env, int loc) { return location_in_bounds(env, loc) && loc < static_cast<int>(env->map.size()) && env->map[loc] == 0; }
int manhattan(const SharedEnvironment* env, int a, int b) {
    if (!location_in_bounds(env, a) || !location_in_bounds(env, b) || env->cols <= 0) return kCostInfinity;
    return std::abs(a / env->cols - b / env->cols) + std::abs(a % env->cols - b % env->cols);
}

bool context_passable(const std::shared_ptr<SotaContext>& ctx, const SharedEnvironment* env, int loc) {
    if (ctx && ctx->ready()) return ctx->passable(loc);
    return fallback_passable(env, loc);
}

int distance_or_fallback(const std::shared_ptr<SotaContext>& ctx, const SharedEnvironment* env, int a, int b, bool* used_context, bool allow_expensive = true) {
    if (!location_in_bounds(env, a) || !location_in_bounds(env, b)) return kCostInfinity;
    if (ctx && ctx->ready()) {
        const DistanceMode mode = ctx->graph_summary().distance_mode;
        if (allow_expensive || mode == DistanceMode::SmallExact) {
            const int d = ctx->distance(a, b);
            if (d < kUnreachableDistance) {
                if (used_context) *used_context = true;
                return d;
            }
            return kCostInfinity;
        }
    }
    return manhattan(env, a, b);
}

const State* agent_state(const SharedEnvironment* env, int agent) {
    if (!env || agent < 0) return nullptr;
    if (agent < static_cast<int>(env->curr_states.size()) && env->curr_states[agent].location >= 0) return &env->curr_states[agent];
    if (agent < static_cast<int>(env->system_states.size()) && env->system_states[agent].location >= 0) return &env->system_states[agent];
    if (agent < static_cast<int>(env->start_states.size()) && env->start_states[agent].location >= 0) return &env->start_states[agent];
    return nullptr;
}
int agent_location(const SharedEnvironment* env, int agent) { const State* s = agent_state(env, agent); return s ? s->location : -1; }

int desired_orientation(const SharedEnvironment* env, int from, int to) {
    if (!location_in_bounds(env, from) || !location_in_bounds(env, to) || from == to || env->cols <= 0) return -1;
    const int fr = from / env->cols, fc = from % env->cols, tr = to / env->cols, tc = to % env->cols;
    if (std::abs(tc - fc) >= std::abs(tr - fr)) return (tc >= fc) ? 0 : 2;
    return (tr >= fr) ? 1 : 3;
}

int turn_cost(const SharedEnvironment* env, int agent, int target) {
    const State* s = agent_state(env, agent);
    if (!s || s->orientation < 0 || s->location < 0 || s->location == target) return 0;
    const int desired = desired_orientation(env, s->location, target);
    if (desired < 0) return 0;
    const int diff = std::abs(desired - s->orientation) % 4;
    return std::min(diff, 4 - diff);
}

int remaining_counter_cost(const SharedEnvironment* env, int agent) {
    const State* s = agent_state(env, agent);
    if (!s) return 0;
    const int max_count = std::max(0, s->counter.maxCount);
    const int count = std::max(0, s->counter.count);
    if (count == 0 || max_count <= 0) return 0;
    return std::max(0, max_count - count);
}

bool task_done(const Task& t) { return t.t_completed >= 0 || t.idx_next_loc < 0 || t.idx_next_loc >= static_cast<int>(t.locations.size()); }
bool task_revealed(const SharedEnvironment* env, const Task& t) { return t.t_revealed >= 0 && t.t_revealed <= current_time(env); }

bool task_locations_valid(const SharedEnvironment* env, const std::shared_ptr<SotaContext>& ctx, const Task& t) {
    if (t.locations.empty()) return false;
    const int start = std::max(0, t.idx_next_loc);
    if (start >= static_cast<int>(t.locations.size())) return false;
    for (int i = start; i < static_cast<int>(t.locations.size()); ++i) {
        if (!context_passable(ctx, env, t.locations[i])) return false;
    }
    return true;
}

bool task_basic_valid(const SharedEnvironment* env, const std::shared_ptr<SotaContext>& ctx, int task_id, const Task& t) {
    (void)task_id;
    return env && !task_done(t) && task_revealed(env, t) && task_locations_valid(env, ctx, t);
}

bool can_preserve_for_agent(const SharedEnvironment* env, const std::shared_ptr<SotaContext>& ctx, int agent, int task_id) {
    if (!env || agent < 0 || agent >= env->num_of_agents || task_id < 0) return false;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end()) return false;
    const Task& t = it->second;
    if (!task_basic_valid(env, ctx, task_id, t)) return false;
    if (t.idx_next_loc > 0) return t.agent_assigned == agent;
    if (t.agent_assigned >= 0 && t.agent_assigned != agent) return false;
    return true;
}

bool can_new_assign(const SharedEnvironment* env, const std::shared_ptr<SotaContext>& ctx, int task_id, const Task& t) {
    if (!task_basic_valid(env, ctx, task_id, t)) return false;
    if (t.idx_next_loc > 0) return false;
    if (t.agent_assigned >= 0) return false;
    return true;
}

int task_age(const SharedEnvironment* env, const Task& t) { return std::max(0, current_time(env) - t.t_revealed); }

struct Deadline { std::chrono::steady_clock::time_point end; bool expired() const { return std::chrono::steady_clock::now() >= end; } };
Deadline make_deadline(int time_limit_ms) {
    const int guarded = std::max(1, time_limit_ms - (time_limit_ms >= 8 ? 2 : 0));
    return Deadline{std::chrono::steady_clock::now() + std::chrono::milliseconds(guarded)};
}

struct TaskInfo {
    int task_id = -1;
    int first_loc = -1;
    int chain_distance = 0;
    int revealed = 0;
    int age = 0;
    int region = -1;
    int corridor = -1;
    bool aged_escape = false;
};

struct AssignmentState {
    std::vector<int> schedule;
    std::vector<unsigned char> agent_busy;
    std::unordered_set<int> used_tasks;
    std::unordered_map<int, int> new_assignments_by_region;
    std::unordered_map<int, int> new_assignments_by_corridor;
    int preserved = 0;
    int invalid_removed = 0;
    int added = 0;
};

void mark_assignment(AssignmentState& st, int agent, int task_id, bool preserved) {
    if (agent < 0 || agent >= static_cast<int>(st.schedule.size()) || task_id < 0) return;
    if (st.schedule[agent] == task_id) return;
    if (st.schedule[agent] >= 0) st.used_tasks.erase(st.schedule[agent]);
    st.schedule[agent] = task_id;
    st.agent_busy[agent] = 1;
    st.used_tasks.insert(task_id);
    if (preserved) ++st.preserved;
    else ++st.added;
}

void normalize_schedule(const SharedEnvironment* env, const std::shared_ptr<SotaContext>& ctx, const std::vector<int>& incoming, AssignmentState& st) {
    const int n = std::max(0, env ? env->num_of_agents : 0);
    st.schedule.assign(n, kInvalidTask);
    st.agent_busy.assign(n, 0);
    st.used_tasks.clear();
    st.new_assignments_by_region.clear();
    st.new_assignments_by_corridor.clear();
    st.preserved = st.invalid_removed = st.added = 0;
    if (!env) return;

    for (const auto& kv : env->task_pool) {
        const int tid = kv.first;
        const Task& t = kv.second;
        if (!task_basic_valid(env, ctx, tid, t)) continue;
        if (t.idx_next_loc <= 0 || t.agent_assigned < 0 || t.agent_assigned >= n) continue;
        const int owner = t.agent_assigned;
        if (st.schedule[owner] == kInvalidTask && st.used_tasks.find(tid) == st.used_tasks.end()) mark_assignment(st, owner, tid, true);
    }

    if (static_cast<int>(env->curr_task_schedule.size()) == n) {
        for (int a = 0; a < n; ++a) {
            const int tid = env->curr_task_schedule[a];
            if (tid < 0 || st.schedule[a] >= 0) continue;
            if (st.used_tasks.find(tid) != st.used_tasks.end()) { ++st.invalid_removed; continue; }
            if (can_preserve_for_agent(env, ctx, a, tid)) mark_assignment(st, a, tid, true);
            else ++st.invalid_removed;
        }
    }

    for (int a = 0; a < n; ++a) {
        const int tid = (a < static_cast<int>(incoming.size())) ? incoming[a] : kInvalidTask;
        if (tid < 0) continue;
        if (st.schedule[a] >= 0) { if (st.schedule[a] != tid) ++st.invalid_removed; continue; }
        if (st.used_tasks.find(tid) != st.used_tasks.end()) { ++st.invalid_removed; continue; }
        if (can_preserve_for_agent(env, ctx, a, tid)) mark_assignment(st, a, tid, true);
        else ++st.invalid_removed;
    }
}

std::vector<int> free_agents(const SharedEnvironment* env, const AssignmentState& st) {
    std::vector<int> agents;
    if (!env) return agents;
    agents.reserve(env->num_of_agents);
    for (int a = 0; a < env->num_of_agents; ++a) {
        if (a < static_cast<int>(st.agent_busy.size()) && st.agent_busy[a]) continue;
        if (agent_location(env, a) < 0) continue;
        agents.push_back(a);
    }
    return agents;
}

int chain_distance(const SharedEnvironment* env, const std::shared_ptr<SotaContext>& ctx, const Task& t, bool* used_context, bool allow_expensive_distance) {
    int c = 0;
    const int start = std::max(0, t.idx_next_loc);
    for (int i = start; i + 1 < static_cast<int>(t.locations.size()); ++i) {
        const int d = distance_or_fallback(ctx, env, t.locations[i], t.locations[i + 1], used_context, allow_expensive_distance);
        if (d >= kCostInfinity) return kCostInfinity;
        c += d;
        if (c >= kCostInfinity) return kCostInfinity;
    }
    return c;
}

std::vector<TaskInfo> collect_tasks(const SharedEnvironment* env, const std::shared_ptr<SotaContext>& ctx, const AssignmentState& st, bool* used_context, bool allow_expensive_distance) {
    std::vector<TaskInfo> tasks;
    if (!env) return tasks;
    tasks.reserve(env->task_pool.size());
    for (const auto& kv : env->task_pool) {
        const int tid = kv.first;
        const Task& t = kv.second;
        if (st.used_tasks.find(tid) != st.used_tasks.end()) continue;
        if (!can_new_assign(env, ctx, tid, t)) continue;
        const int first = t.locations[t.idx_next_loc];
        const int tail = chain_distance(env, ctx, t, used_context, allow_expensive_distance);
        if (tail >= kCostInfinity) continue;
        TaskInfo info;
        info.task_id = tid;
        info.first_loc = first;
        info.chain_distance = tail;
        info.revealed = t.t_revealed;
        info.age = task_age(env, t);
        info.region = (ctx && ctx->ready()) ? ctx->region_id(first) : -1;
        info.corridor = (ctx && ctx->ready()) ? ctx->corridor_id(first) : -1;
        info.aged_escape = info.age >= 600;
        tasks.push_back(info);
    }
    std::sort(tasks.begin(), tasks.end(), [](const TaskInfo& a, const TaskInfo& b) {
        if (a.aged_escape != b.aged_escape) return a.aged_escape > b.aged_escape;
        if (a.revealed != b.revealed) return a.revealed < b.revealed;
        return a.task_id < b.task_id;
    });
    return tasks;
}

std::unordered_map<int, int> corridor_occupancy(const SharedEnvironment* env, const std::shared_ptr<SotaContext>& ctx) {
    std::unordered_map<int, int> occ;
    if (!env || !ctx || !ctx->ready()) return occ;
    const auto& states = !env->system_states.empty() ? env->system_states : env->curr_states;
    for (const State& s : states) { const int cid = ctx->corridor_id(s.location); if (cid >= 0) ++occ[cid]; }
    return occ;
}

std::unordered_map<int, int> region_occupancy(const SharedEnvironment* env, const std::shared_ptr<SotaContext>& ctx) {
    std::unordered_map<int, int> occ;
    if (!env || !ctx || !ctx->ready()) return occ;
    const auto& states = !env->system_states.empty() ? env->system_states : env->curr_states;
    for (const State& s : states) { const int rid = ctx->region_id(s.location); if (rid >= 0) ++occ[rid]; }
    return occ;
}

struct DomainWeights {
    double path = 1.0, chain = 1.0, turn = 4.0, counter = 0.75, bottleneck = 12.0, density = 28.0, delay = 22.0, imbalance = 18.0, age = 0.35;
    bool doorway_limit = false, warehouse_locality = false, region_first = false, random_simple = false;
};

DomainWeights weights_for(MapMorphology morphology) {
    DomainWeights w;
    switch (morphology) {
        case MapMorphology::Maze:
        case MapMorphology::Room: w.bottleneck = 24.0; w.density = 34.0; w.delay = 32.0; w.imbalance = 24.0; w.doorway_limit = true; break;
        case MapMorphology::Warehouse: w.bottleneck = 16.0; w.density = 32.0; w.imbalance = 30.0; w.warehouse_locality = true; break;
        case MapMorphology::City:
        case MapMorphology::GameTerrain: w.bottleneck = 18.0; w.density = 26.0; w.imbalance = 34.0; w.region_first = true; break;
        case MapMorphology::Random: w.bottleneck = 5.0; w.density = 10.0; w.delay = 10.0; w.imbalance = 8.0; w.random_simple = true; break;
        default: break;
    }
    return w;
}

int directional_bucket(const SharedEnvironment* env, int loc, bool warehouse_by_col) {
    if (!location_in_bounds(env, loc)) return -1;
    const int bucket = std::max(8, std::min(64, std::max(env->rows, env->cols) / 12 + 1));
    return warehouse_by_col ? (loc % env->cols) / bucket : (loc / env->cols) / bucket;
}

double local_region_density(const std::shared_ptr<SotaContext>& ctx, const std::unordered_map<int, int>& dynamic_region_occupancy, int region, int pending_region_assignments) {
    if (!ctx || !ctx->ready() || region < 0 || region >= static_cast<int>(ctx->regions().size())) return 0.0;
    const RegionFeature& rf = ctx->regions()[region];
    if (rf.free_cells <= 0) return 0.0;
    const auto it = dynamic_region_occupancy.find(region);
    const int occupied = (it == dynamic_region_occupancy.end()) ? rf.dynamic_occupancy : it->second;
    return double(occupied + pending_region_assignments) / double(std::max(1, rf.free_cells));
}

double delay_risk(const SharedEnvironment* env, const std::shared_ptr<SotaContext>& ctx, const TaskInfo& task, int agent) {
    double risk = 0.0;
    if (ctx && ctx->ready() && context_passable(ctx, env, task.first_loc)) {
        risk += ctx->bottleneck(task.first_loc).delay_sensitivity;
        const int rid = task.region;
        if (rid >= 0 && rid < static_cast<int>(ctx->regions().size())) {
            const RegionFeature& rf = ctx->regions()[rid];
            if (rf.dynamic_occupancy > 0) risk += double(rf.dynamic_delayed) / double(rf.dynamic_occupancy);
        }
    }
    const State* s = agent_state(env, agent);
    if (s && s->delay.inDelay) risk += 1.0;
    return risk;
}

double bottleneck_load(const std::shared_ptr<SotaContext>& ctx, const std::unordered_map<int, int>& corridor_occ, const TaskInfo& task, int pending_corridor_assignments) {
    if (!ctx || !ctx->ready()) return 0.0;
    double load = 0.0;
    const BottleneckFeature& b = ctx->bottleneck(task.first_loc);
    load += static_cast<double>(b.centrality) / double(std::max(1, b.capacity));
    if (task.corridor >= 0) {
        const auto it = corridor_occ.find(task.corridor);
        const int current = (it == corridor_occ.end()) ? 0 : it->second;
        load += double(current + pending_corridor_assignments) / double(std::max(1, b.capacity));
    }
    return load;
}

double region_imbalance_penalty(const std::shared_ptr<SotaContext>& ctx, int source_region, int target_region, int pending_target_assignments, const DomainWeights& w) {
    if (!ctx || !ctx->ready() || target_region < 0 || target_region >= static_cast<int>(ctx->regions().size())) return 0.0;
    const RegionFeature& rf = ctx->regions()[target_region];
    if (rf.free_cells <= 0) return 0.0;
    double penalty = double(pending_target_assignments) / double(std::max(1, rf.free_cells));
    if (w.region_first && source_region >= 0 && source_region != target_region) penalty += 1.0;
    if (w.warehouse_locality && source_region >= 0 && source_region != target_region) penalty += 0.65;
    return penalty;
}

struct CostedEdge { double cost = 0.0; int agent = -1; int task_index = -1; };
struct CostContext {
    const SharedEnvironment* env = nullptr;
    std::shared_ptr<SotaContext> ctx;
    std::unordered_map<int, int> corridor_occ;
    std::unordered_map<int, int> region_occ;
    DomainWeights weights;
    bool* used_context = nullptr;
    bool allow_expensive_distance = true;
};

double schedule_cost(const CostContext& cc, const AssignmentState& st, int agent, const TaskInfo& task) {
    const int loc = agent_location(cc.env, agent);
    if (loc < 0) return double(kCostInfinity);
    const int path = distance_or_fallback(cc.ctx, cc.env, loc, task.first_loc, cc.used_context, cc.allow_expensive_distance);
    if (path >= kCostInfinity) return double(kCostInfinity);
    const int source_region = (cc.ctx && cc.ctx->ready()) ? cc.ctx->region_id(loc) : -1;
    const int pending_region = (task.region >= 0 && st.new_assignments_by_region.count(task.region)) ? st.new_assignments_by_region.at(task.region) : 0;
    const int pending_corridor = (task.corridor >= 0 && st.new_assignments_by_corridor.count(task.corridor)) ? st.new_assignments_by_corridor.at(task.corridor) : 0;

    const double path_term = cc.weights.path * double(path);
    const double chain_term = cc.weights.chain * double(task.chain_distance);
    const double turn_term = cc.weights.turn * double(turn_cost(cc.env, agent, task.first_loc));
    const double counter_term = cc.weights.counter * double(remaining_counter_cost(cc.env, agent));
    const double bottleneck_term = cc.weights.bottleneck * bottleneck_load(cc.ctx, cc.corridor_occ, task, pending_corridor);
    const double density_term = cc.weights.density * local_region_density(cc.ctx, cc.region_occ, task.region, pending_region);
    const double delay_term = cc.weights.delay * delay_risk(cc.env, cc.ctx, task, agent);
    const double imbalance_term = cc.weights.imbalance * region_imbalance_penalty(cc.ctx, source_region, task.region, pending_region, cc.weights);
    const double age_bonus = std::min(750.0, cc.weights.age * double(std::max(0, task.age)));
    double total = path_term + chain_term + turn_term + counter_term + bottleneck_term + density_term + delay_term + imbalance_term - age_bonus;

    if (cc.weights.warehouse_locality) {
        const int sb = directional_bucket(cc.env, loc, true), tb = directional_bucket(cc.env, task.first_loc, true);
        if (sb >= 0 && tb >= 0 && sb != tb) total += 8.0 * std::abs(sb - tb);
    }
    if (cc.weights.doorway_limit && cc.ctx && cc.ctx->ready()) {
        const GuidanceCell& g = cc.ctx->guidance(task.first_loc);
        if (g.is_door || cc.ctx->bottleneck(task.first_loc).articulation) total += 25.0 * double(1 + pending_region);
    }
    if (cc.weights.random_simple) total -= 0.5 * bottleneck_term;
    return std::max(0.0, total);
}

int candidate_k(int agents, int tasks) {
    if (agents <= 100) return std::min(tasks, 32);
    if (agents <= 700) return std::min(tasks, 20);
    if (agents <= 3000) return std::min(tasks, 12);
    return std::min(tasks, 8);
}

bool domain_capacity_allows(const CostContext& cc, const AssignmentState& st, const TaskInfo& task) {
    if (!cc.ctx || !cc.ctx->ready()) return true;
    const int rid = task.region;
    if (rid < 0 || rid >= static_cast<int>(cc.ctx->regions().size())) return true;
    const int pending = st.new_assignments_by_region.count(rid) ? st.new_assignments_by_region.at(rid) : 0;
    const RegionFeature& r = cc.ctx->regions()[rid];
    if (cc.weights.doorway_limit) return pending < std::max(1, std::min(6, r.free_cells / 24 + 1)) || task.aged_escape;
    if (cc.weights.warehouse_locality) return pending < std::max(3, std::min(32, r.free_cells / 18 + 2)) || task.aged_escape;
    return true;
}

void commit_new_assignment(AssignmentState& st, int agent, const TaskInfo& task) {
    mark_assignment(st, agent, task.task_id, false);
    if (task.region >= 0) ++st.new_assignments_by_region[task.region];
    if (task.corridor >= 0) ++st.new_assignments_by_corridor[task.corridor];
}

void assign_small_matching(const CostContext& cc, AssignmentState& st, const std::vector<int>& agents, const std::vector<TaskInfo>& tasks, const Deadline& deadline, SchedulerRunSummary& summary) {
    summary.mode = SchedulerAssignmentMode::SmallMatching;
    if (agents.empty() || tasks.empty()) return;
    std::vector<CostedEdge> edges;
    const int k = candidate_k(static_cast<int>(agents.size()), static_cast<int>(tasks.size()));
    edges.reserve(std::min(kMaxEdges, std::max(1, static_cast<int>(tasks.size()) * std::max(1, k))));
    for (int ti = 0; ti < static_cast<int>(tasks.size()); ++ti) {
        if ((ti & 7) == 0 && deadline.expired()) { summary.hit_time_guard = true; return; }
        std::vector<CostedEdge> best;
        best.reserve(k + 1);
        for (int a : agents) {
            if ((static_cast<int>(best.size()) & 31) == 0 && deadline.expired()) { summary.hit_time_guard = true; break; }
            if (a < 0 || a >= static_cast<int>(st.schedule.size()) || st.schedule[a] >= 0) continue;
            const double c = schedule_cost(cc, st, a, tasks[ti]);
            if (c >= double(kCostInfinity)) continue;
            CostedEdge e{c, a, ti};
            if (static_cast<int>(best.size()) < k) best.push_back(e);
            else {
                auto worst = std::max_element(best.begin(), best.end(), [](const CostedEdge& x, const CostedEdge& y){ return x.cost < y.cost; });
                if (worst != best.end() && e.cost < worst->cost) *worst = e;
            }
        }
        edges.insert(edges.end(), best.begin(), best.end());
        if (static_cast<int>(edges.size()) > kMaxEdges) break;
    }
    std::sort(edges.begin(), edges.end(), [](const CostedEdge& a, const CostedEdge& b) {
        if (a.cost != b.cost) return a.cost < b.cost;
        if (a.task_index != b.task_index) return a.task_index < b.task_index;
        return a.agent < b.agent;
    });
    std::vector<unsigned char> task_used(tasks.size(), 0);
    for (const CostedEdge& e : edges) {
        if (deadline.expired()) { summary.hit_time_guard = true; return; }
        if (e.agent < 0 || e.agent >= static_cast<int>(st.schedule.size())) continue;
        if (e.task_index < 0 || e.task_index >= static_cast<int>(tasks.size())) continue;
        if (st.schedule[e.agent] >= 0 || task_used[e.task_index]) continue;
        if (!domain_capacity_allows(cc, st, tasks[e.task_index])) continue;
        commit_new_assignment(st, e.agent, tasks[e.task_index]);
        task_used[e.task_index] = 1;
    }
}

struct SpatialBuckets { int bucket_size = 32, rows = 1, cols = 1; std::vector<std::vector<int>> task_indices; };
SpatialBuckets build_spatial_buckets(const SharedEnvironment* env, const std::vector<TaskInfo>& tasks) {
    SpatialBuckets b;
    if (!env || env->rows <= 0 || env->cols <= 0) return b;
    b.bucket_size = (env->rows * env->cols > 1000000) ? 64 : 32;
    b.rows = std::max(1, (env->rows + b.bucket_size - 1) / b.bucket_size);
    b.cols = std::max(1, (env->cols + b.bucket_size - 1) / b.bucket_size);
    b.task_indices.assign(b.rows * b.cols, {});
    for (int ti = 0; ti < static_cast<int>(tasks.size()); ++ti) {
        const int loc = tasks[ti].first_loc;
        if (!location_in_bounds(env, loc)) continue;
        const int br = (loc / env->cols) / b.bucket_size, bc = (loc % env->cols) / b.bucket_size;
        const int idx = br * b.cols + bc;
        if (idx >= 0 && idx < static_cast<int>(b.task_indices.size())) b.task_indices[idx].push_back(ti);
    }
    return b;
}

void assign_medium_buckets(const CostContext& cc, AssignmentState& st, const std::vector<int>& agents, const std::vector<TaskInfo>& tasks, const Deadline& deadline, SchedulerRunSummary& summary) {
    summary.mode = SchedulerAssignmentMode::MediumSpatialBuckets;
    if (agents.empty() || tasks.empty()) return;
    const SpatialBuckets buckets = build_spatial_buckets(cc.env, tasks);
    std::vector<unsigned char> task_used(tasks.size(), 0);
    const int max_ring = std::max(buckets.rows, buckets.cols);
    std::vector<int> ordered_agents = agents;
    std::sort(ordered_agents.begin(), ordered_agents.end(), [&](int lhs, int rhs) {
        const int lr = cc.ctx && cc.ctx->ready() ? cc.ctx->region_id(agent_location(cc.env, lhs)) : 0;
        const int rr = cc.ctx && cc.ctx->ready() ? cc.ctx->region_id(agent_location(cc.env, rhs)) : 0;
        return lr != rr ? lr < rr : lhs < rhs;
    });
    for (int a : ordered_agents) {
        if ((a & 31) == 0 && deadline.expired()) { summary.hit_time_guard = true; return; }
        if (a < 0 || a >= static_cast<int>(st.schedule.size()) || st.schedule[a] >= 0) continue;
        const int loc = agent_location(cc.env, a);
        if (!location_in_bounds(cc.env, loc)) continue;
        const int abr = (loc / cc.env->cols) / buckets.bucket_size, abc = (loc % cc.env->cols) / buckets.bucket_size;
        int best_ti = -1;
        double best_cost = double(kCostInfinity);
        for (int ring = 0; ring <= max_ring; ++ring) {
            if ((ring & 3) == 0 && deadline.expired()) { summary.hit_time_guard = true; return; }
            const int r0 = std::max(0, abr - ring), r1 = std::min(buckets.rows - 1, abr + ring);
            const int c0 = std::max(0, abc - ring), c1 = std::min(buckets.cols - 1, abc + ring);
            for (int br = r0; br <= r1; ++br) for (int bc = c0; bc <= c1; ++bc) {
                if (ring > 0 && br != r0 && br != r1 && bc != c0 && bc != c1) continue;
                const int bi = br * buckets.cols + bc;
                if (bi < 0 || bi >= static_cast<int>(buckets.task_indices.size())) continue;
                for (int ti : buckets.task_indices[bi]) {
                    if (ti < 0 || ti >= static_cast<int>(tasks.size()) || task_used[ti]) continue;
                    if (!domain_capacity_allows(cc, st, tasks[ti])) continue;
                    const double c = schedule_cost(cc, st, a, tasks[ti]);
                    if (c < best_cost) { best_cost = c; best_ti = ti; }
                }
            }
            if (best_ti >= 0 && best_cost <= double((ring + 2) * buckets.bucket_size * 3 + 80)) break;
        }
        if (best_ti >= 0) { commit_new_assignment(st, a, tasks[best_ti]); task_used[best_ti] = 1; }
    }
}

void assign_large_region_local(const CostContext& cc, AssignmentState& st, const std::vector<int>& agents, const std::vector<TaskInfo>& tasks, const Deadline& deadline, SchedulerRunSummary& summary) {
    summary.mode = SchedulerAssignmentMode::LargeRegionLocal;
    if (agents.empty() || tasks.empty()) return;
    std::unordered_map<int, std::vector<int>> tasks_by_region;
    std::vector<int> aged_global;
    tasks_by_region.reserve(tasks.size() * 2 + 1);
    for (int ti = 0; ti < static_cast<int>(tasks.size()); ++ti) { tasks_by_region[tasks[ti].region].push_back(ti); if (tasks[ti].aged_escape) aged_global.push_back(ti); }
    for (auto& kv : tasks_by_region) std::sort(kv.second.begin(), kv.second.end(), [&](int lhs, int rhs) { return tasks[lhs].age != tasks[rhs].age ? tasks[lhs].age > tasks[rhs].age : tasks[lhs].task_id < tasks[rhs].task_id; });
    std::vector<unsigned char> task_used(tasks.size(), 0);
    int check_counter = 0;
    for (int a : agents) {
        if (((++check_counter) & 63) == 0 && deadline.expired()) { summary.hit_time_guard = true; return; }
        if (a < 0 || a >= static_cast<int>(st.schedule.size()) || st.schedule[a] >= 0) continue;
        const int loc = agent_location(cc.env, a);
        const int ar = (cc.ctx && cc.ctx->ready()) ? cc.ctx->region_id(loc) : -1;
        int best_ti = -1;
        double best_cost = double(kCostInfinity);
        auto scan = [&](const std::vector<int>& candidates, int limit) {
            int seen = 0;
            for (int ti : candidates) {
                if (ti < 0 || ti >= static_cast<int>(tasks.size()) || task_used[ti]) continue;
                if (!domain_capacity_allows(cc, st, tasks[ti])) continue;
                const double c = schedule_cost(cc, st, a, tasks[ti]);
                if (c < best_cost) { best_cost = c; best_ti = ti; }
                if (++seen >= limit) break;
            }
        };
        auto local = tasks_by_region.find(ar);
        if (local != tasks_by_region.end()) scan(local->second, 12);
        scan(aged_global, 10);
        if (best_ti < 0) {
            for (const auto& kv : tasks_by_region) {
                if (deadline.expired()) { summary.hit_time_guard = true; return; }
                if (kv.first == ar) continue;
                if (cc.weights.region_first && kv.first >= 0 && ar >= 0 && std::abs(kv.first - ar) > 1) continue;
                scan(kv.second, 4);
                if (best_ti >= 0) break;
            }
        }
        if (best_ti >= 0) { commit_new_assignment(st, a, tasks[best_ti]); task_used[best_ti] = 1; }
    }
}

bool schedule_is_valid(const SharedEnvironment* env, const std::shared_ptr<SotaContext>& ctx, const std::vector<int>& schedule) {
    if (!env || static_cast<int>(schedule.size()) != env->num_of_agents) return false;
    std::unordered_map<int, int> owner;
    owner.reserve(schedule.size() * 2 + 1);
    for (int a = 0; a < static_cast<int>(schedule.size()); ++a) {
        const int tid = schedule[a];
        if (tid < 0) continue;
        auto it = env->task_pool.find(tid);
        if (it == env->task_pool.end()) return false;
        const Task& t = it->second;
        if (!task_basic_valid(env, ctx, tid, t)) return false;
        if (t.idx_next_loc > 0 && t.agent_assigned != a) return false;
        const auto old = owner.find(tid);
        if (old != owner.end() && old->second != a) return false;
        owner[tid] = a;
    }
    return true;
}

} // namespace

const char* scheduler_assignment_mode_name(SchedulerAssignmentMode mode) {
    switch (mode) {
        case SchedulerAssignmentMode::None: return "none";
        case SchedulerAssignmentMode::SmallMatching: return "small_matching";
        case SchedulerAssignmentMode::MediumSpatialBuckets: return "medium_spatial_buckets";
        case SchedulerAssignmentMode::LargeRegionLocal: return "large_region_local";
        case SchedulerAssignmentMode::TimeGuardOnly: return "time_guard_only";
        case SchedulerAssignmentMode::FallbackOnly: return "fallback_only";
    }
    return "unknown";
}

bool SotaScheduler::initialize(int preprocess_time_limit, SharedEnvironment* env) noexcept {
    try {
        auto c = SotaContext::for_environment(env);
        ScopedTimer timer(c.get(), SotaComponent::Preprocess);
        return c->initialize(env, preprocess_time_limit);
    } catch (...) { return false; }
}

bool SotaScheduler::plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env) noexcept {
    last_run_ = SchedulerRunSummary();
    if (env_flag_enabled("LORR_SOTA_SCHEDULER_DISABLE")) return false;
    if (!env || env->num_of_agents < 0) return false;
    try {
        auto ctx = SotaContext::for_environment(env);
        if (!ctx || !ctx->ready()) return false;
        ctx->update_dynamic_state(env);
        const Deadline deadline = make_deadline(time_limit);
        AssignmentState st;
        normalize_schedule(env, ctx, proposed_schedule, st);
        last_run_.assignments_preserved = st.preserved;
        last_run_.invalid_inputs_removed = st.invalid_removed;
        if (deadline.expired() || time_limit <= 1) {
            last_run_.mode = SchedulerAssignmentMode::TimeGuardOnly;
            last_run_.hit_time_guard = true;
            ctx->telemetry().record_timeout();
            proposed_schedule.swap(st.schedule);
            return schedule_is_valid(env, ctx, proposed_schedule);
        }
        bool used_context = false;
        std::vector<int> agents = free_agents(env, st);
        const long long estimated_pairs = static_cast<long long>(agents.size()) * static_cast<long long>(std::max<size_t>(1, env->task_pool.size()));
        const bool allow_expensive_distance = (ctx->graph_summary().distance_mode == DistanceMode::SmallExact) ||
            (env->num_of_agents <= 100 && estimated_pairs <= 5000);
        std::vector<TaskInfo> tasks = collect_tasks(env, ctx, st, &used_context, allow_expensive_distance);
        last_run_.agents_considered = static_cast<int>(agents.size());
        last_run_.tasks_considered = static_cast<int>(tasks.size());
        last_run_.used_context_distance = used_context;
        if (!agents.empty() && !tasks.empty()) {
            CostContext cc;
            cc.env = env;
            cc.ctx = ctx;
            cc.corridor_occ = corridor_occupancy(env, ctx);
            cc.region_occ = region_occupancy(env, ctx);
            cc.weights = weights_for(ctx->graph_summary().morphology);
            cc.used_context = &last_run_.used_context_distance;
            cc.allow_expensive_distance = allow_expensive_distance;
            const long long pairs = static_cast<long long>(agents.size()) * static_cast<long long>(tasks.size());
            if (env->num_of_agents <= kSmallAgentLimit && pairs <= kSmallPairLimit) assign_small_matching(cc, st, agents, tasks, deadline, last_run_);
            else if (env->num_of_agents <= kMediumAgentLimit) assign_medium_buckets(cc, st, agents, tasks, deadline, last_run_);
            else assign_large_region_local(cc, st, agents, tasks, deadline, last_run_);
        } else {
            last_run_.mode = SchedulerAssignmentMode::None;
        }
        if (last_run_.hit_time_guard) ctx->telemetry().record_timeout();
        last_run_.assignments_added = st.added;
        proposed_schedule.swap(st.schedule);
        return schedule_is_valid(env, ctx, proposed_schedule);
    } catch (...) {
        last_run_.mode = SchedulerAssignmentMode::FallbackOnly;
        return false;
    }
}

void SotaScheduler::observe_schedule(const std::vector<int>& proposed_schedule, SharedEnvironment* env) noexcept {
    try {
        auto c = SotaContext::for_environment(env);
        if (c && c->ready()) {
            c->telemetry().record_schedule_validation(env, proposed_schedule);
            c->telemetry().flush_if_enabled();
        }
    } catch (...) {}
}

} // namespace sota
