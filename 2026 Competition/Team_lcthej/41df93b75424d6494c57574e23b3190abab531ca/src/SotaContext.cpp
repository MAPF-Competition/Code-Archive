#include "SotaContext.h"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <numeric>
#include <queue>
#include <set>
#include <sstream>
#include <tuple>
#include <unordered_set>

namespace sota {
namespace {
constexpr int kSmallAllPairsFreeLimit = 1536;
constexpr int kMediumFreeLimit = 350000;
constexpr int kHugeAStarExpansionLimit = 250000;
constexpr int kTelemetrySampleLimit = 4096;

bool env_flag_enabled(const char* name) {
    const char* value = std::getenv(name);
    if (!value) return false;
    std::string v(value);
    std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c){ return static_cast<char>(std::tolower(c)); });
    return v == "1" || v == "true" || v == "yes" || v == "on";
}

bool contains_ci(std::string haystack, std::string needle) {
    std::transform(haystack.begin(), haystack.end(), haystack.begin(), [](unsigned char c){ return static_cast<char>(std::tolower(c)); });
    std::transform(needle.begin(), needle.end(), needle.begin(), [](unsigned char c){ return static_cast<char>(std::tolower(c)); });
    return haystack.find(needle) != std::string::npos;
}

int finite_distance(int v) { return v < 0 ? kUnreachableDistance : v; }
} // namespace

const char* component_name(SotaComponent c) {
    switch (c) {
        case SotaComponent::Scheduler: return "scheduler";
        case SotaComponent::Planner: return "planner";
        case SotaComponent::Executor: return "executor";
        case SotaComponent::ProcessNewPlan: return "process_new_plan";
        case SotaComponent::Preprocess: return "preprocess";
    }
    return "unknown";
}

const char* distance_mode_name(DistanceMode m) {
    switch (m) {
        case DistanceMode::Uninitialized: return "uninitialized";
        case DistanceMode::SmallExact: return "small_exact";
        case DistanceMode::LandmarkAStar: return "landmark_astar";
        case DistanceMode::HugeLocal: return "huge_local";
    }
    return "unknown";
}

const char* morphology_name(MapMorphology m) {
    switch (m) {
        case MapMorphology::Warehouse: return "warehouse";
        case MapMorphology::Maze: return "maze";
        case MapMorphology::Room: return "room";
        case MapMorphology::City: return "city";
        case MapMorphology::GameTerrain: return "game_terrain";
        case MapMorphology::Random: return "random";
        case MapMorphology::Mixed: return "mixed";
        case MapMorphology::Unknown: return "unknown";
    }
    return "unknown";
}

std::vector<Action> SotaAdvisoryBus::sanitize_ranking(const std::vector<Action>& ranking) const {
    std::vector<Action> out;
    out.reserve(4);
    const std::array<Action,4> allowed = {Action::FW, Action::CR, Action::CCR, Action::W};
    for (Action a : ranking) {
        if (std::find(allowed.begin(), allowed.end(), a) == allowed.end()) continue;
        if (std::find(out.begin(), out.end(), a) == out.end()) out.push_back(a);
    }
    for (Action a : allowed) if (std::find(out.begin(), out.end(), a) == out.end()) out.push_back(a);
    return out;
}

bool SotaAdvisoryBus::submit_action_ranking(const AdvisoryRanking& ranking) {
    if (ranking.agent_id < 0) return false;
    AdvisoryRanking copy = ranking;
    copy.action_ranking = sanitize_ranking(copy.action_ranking);
    if (copy.confidence < 0.0) copy.confidence = 0.0;
    if (copy.confidence > 1.0) copy.confidence = 1.0;
    std::lock_guard<std::mutex> lock(mutex_);
    rankings_.push_back(copy);
    if (rankings_.size() > 100000) rankings_.erase(rankings_.begin(), rankings_.begin() + static_cast<long long>(rankings_.size() - 100000));
    return true;
}

std::vector<AdvisoryRanking> SotaAdvisoryBus::snapshot_rankings() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return rankings_;
}

void SotaAdvisoryBus::clear_expired(int min_timestep) {
    std::lock_guard<std::mutex> lock(mutex_);
    rankings_.erase(std::remove_if(rankings_.begin(), rankings_.end(), [min_timestep](const AdvisoryRanking& r){ return r.timestep >= 0 && r.timestep < min_timestep; }), rankings_.end());
}

void SotaTelemetry::record_timing(SotaComponent component, long long elapsed_us) {
    if (elapsed_us < 0) elapsed_us = 0;
    std::lock_guard<std::mutex> lock(mutex_);
    TimingSummary& s = timings_[component];
    ++s.count;
    s.total_us += elapsed_us;
    s.max_us = std::max(s.max_us, elapsed_us);
    s.samples_us.push_back(elapsed_us);
    if (s.samples_us.size() > kTelemetrySampleLimit) s.samples_us.pop_front();
}

void SotaTelemetry::update_from_environment(const SharedEnvironment* env) {
    if (!env) return;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& kv : env->task_pool) {
        if (kv.second.t_completed >= 0) seen_completed_tasks_.insert(kv.first);
    }
    tasks_completed_ = std::max<long long>(tasks_completed_, static_cast<long long>(seen_completed_tasks_.size()));
    long long total_age = 0;
    long long count = 0;
    long long max_age = 0;
    for (const auto& kv : env->task_pool) {
        const Task& t = kv.second;
        if (t.t_completed >= 0) continue;
        long long age = std::max(0, env->system_timestep - t.t_revealed);
        total_age += age;
        max_age = std::max(max_age, age);
        ++count;
    }
    task_age_total_ += total_age;
    task_age_samples_ += count;
    max_task_age_ = std::max(max_task_age_, max_age);
}

void SotaTelemetry::record_schedule_validation(const SharedEnvironment* env, const std::vector<int>& proposed_schedule) {
    if (!env) return;
    std::unordered_map<int,int> owners;
    long long invalid = 0;
    for (int a = 0; a < static_cast<int>(proposed_schedule.size()); ++a) {
        int tid = proposed_schedule[a];
        if (tid < 0) continue;
        auto it = env->task_pool.find(tid);
        if (it == env->task_pool.end()) { ++invalid; continue; }
        const Task& t = it->second;
        if (t.t_completed >= 0 || t.idx_next_loc < 0 || t.idx_next_loc >= static_cast<int>(t.locations.size())) { ++invalid; continue; }
        if (t.idx_next_loc > 0 && t.agent_assigned != a) { ++invalid; continue; }
        auto old = owners.find(tid);
        if (old != owners.end() && old->second != a) ++invalid;
        else owners[tid] = a;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    invalid_schedule_count_ += invalid;
}

void SotaTelemetry::record_stop_commands(const SharedEnvironment* env, const std::vector<ExecutionCommand>& commands) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++executor_cycle_count_;
    for (int a = 0; a < static_cast<int>(commands.size()); ++a) {
        if (commands[a] == ExecutionCommand::GO) ++go_count_;
        else {
            ++stop_count_;
            if (env && a < static_cast<int>(env->system_states.size())) {
                const State& s = env->system_states[a];
                if (s.delay.inDelay) ++delayed_stop_count_;
                if (s.counter.count > 0 || s.current_action != Action::NA) ++mid_action_stop_count_;
            }
        }
    }
}

void SotaTelemetry::record_empty_staged_actions(const SharedEnvironment* env) {
    if (!env) return;
    long long empty = 0;
    for (const auto& staged : env->staged_actions) if (staged.empty()) ++empty;
    std::lock_guard<std::mutex> lock(mutex_);
    empty_staged_actions_ += empty;
}

void SotaTelemetry::record_timeout() { std::lock_guard<std::mutex> lock(mutex_); ++timeout_count_; }
void SotaTelemetry::record_stale_plan_events(long long events) { if (events > 0) { std::lock_guard<std::mutex> lock(mutex_); stale_plan_events_ += events; } }
void SotaTelemetry::record_executor_cycle() { std::lock_guard<std::mutex> lock(mutex_); ++executor_cycle_count_; }
void SotaTelemetry::record_bottleneck_queue(int corridor_id, int queue_length) { std::lock_guard<std::mutex> lock(mutex_); max_bottleneck_queue_[corridor_id] = std::max(max_bottleneck_queue_[corridor_id], queue_length); }
void SotaTelemetry::record_token_wait(int corridor_id, long long wait_ticks) { if (wait_ticks > 0) { std::lock_guard<std::mutex> lock(mutex_); token_wait_ticks_[corridor_id] += wait_ticks; } }
void SotaTelemetry::record_planner_summary(int planned_horizon, bool lns_used, int lns_agents, bool learned_used, bool hit_time_guard) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (planned_horizon < 0) planned_horizon = 0;
    ++planner_horizon_samples_;
    planner_horizon_total_ += planned_horizon;
    planner_horizon_max_ = std::max(planner_horizon_max_, static_cast<long long>(planned_horizon));
    if (lns_used) ++planner_lns_runs_;
    if (lns_agents > 0) planner_lns_agents_ += lns_agents;
    if (learned_used) ++planner_learned_ranking_uses_;
    if (hit_time_guard) ++planner_time_guard_hits_;
}
void SotaTelemetry::set_region_imbalance(double imbalance) { std::lock_guard<std::mutex> lock(mutex_); region_imbalance_ = std::isfinite(imbalance) ? imbalance : 0.0; }

double SotaTelemetry::percentile(std::deque<long long> samples, double q) {
    if (samples.empty()) return 0.0;
    std::sort(samples.begin(), samples.end());
    double pos = std::max(0.0, std::min(1.0, q)) * static_cast<double>(samples.size() - 1);
    size_t lo = static_cast<size_t>(std::floor(pos));
    size_t hi = static_cast<size_t>(std::ceil(pos));
    if (lo == hi) return static_cast<double>(samples[lo]);
    double w = pos - static_cast<double>(lo);
    return static_cast<double>(samples[lo]) * (1.0 - w) + static_cast<double>(samples[hi]) * w;
}

std::string SotaTelemetry::to_json_string() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ostringstream out;
    long long total_cmd = go_count_ + stop_count_;
    out << "{";
    out << "\"tasks_completed\":" << tasks_completed_ << ",";
    out << "\"invalid_schedule_count\":" << invalid_schedule_count_ << ",";
    out << "\"timeout_count\":" << timeout_count_ << ",";
    out << "\"go_count\":" << go_count_ << ",";
    out << "\"stop_count\":" << stop_count_ << ",";
    out << "\"stop_ratio\":" << (total_cmd ? double(stop_count_) / double(total_cmd) : 0.0) << ",";
    out << "\"delayed_stop_count\":" << delayed_stop_count_ << ",";
    out << "\"delay_stop_ratio\":" << (stop_count_ ? double(delayed_stop_count_) / double(stop_count_) : 0.0) << ",";
    out << "\"mid_action_stop_count\":" << mid_action_stop_count_ << ",";
    out << "\"mid_action_stop_ratio\":" << (stop_count_ ? double(mid_action_stop_count_) / double(stop_count_) : 0.0) << ",";
    out << "\"executor_cycle_count\":" << executor_cycle_count_ << ",";
    out << "\"stale_plan_events\":" << stale_plan_events_ << ",";
    out << "\"stale_plan_rate\":" << (executor_cycle_count_ ? double(stale_plan_events_) / double(executor_cycle_count_) : 0.0) << ",";
    out << "\"empty_staged_actions\":" << empty_staged_actions_ << ",";
    out << "\"task_age_avg\":" << (task_age_samples_ ? double(task_age_total_) / double(task_age_samples_) : 0.0) << ",";
    out << "\"task_age_max\":" << max_task_age_ << ",";
    out << "\"region_imbalance\":" << region_imbalance_ << ",";
    out << "\"planner_horizon_avg\":" << (planner_horizon_samples_ ? double(planner_horizon_total_) / double(planner_horizon_samples_) : 0.0) << ",";
    out << "\"planner_horizon_max\":" << planner_horizon_max_ << ",";
    out << "\"planner_lns_runs\":" << planner_lns_runs_ << ",";
    out << "\"planner_lns_agents\":" << planner_lns_agents_ << ",";
    out << "\"planner_learned_ranking_uses\":" << planner_learned_ranking_uses_ << ",";
    out << "\"planner_time_guard_hits\":" << planner_time_guard_hits_ << ",";
    out << "\"component_timing_us\":{";
    bool first = true;
    for (const auto& kv : timings_) {
        if (!first) out << ",";
        first = false;
        const TimingSummary& t = kv.second;
        out << "\"" << component_name(kv.first) << "\":{";
        out << "\"count\":" << t.count << ",";
        out << "\"avg\":" << (t.count ? double(t.total_us) / double(t.count) : 0.0) << ",";
        out << "\"p50\":" << percentile(t.samples_us, 0.50) << ",";
        out << "\"p95\":" << percentile(t.samples_us, 0.95) << ",";
        out << "\"max\":" << t.max_us << "}";
    }
    out << "},\"bottleneck_queues\":{";
    first = true;
    for (const auto& kv : max_bottleneck_queue_) { if (!first) out << ","; first = false; out << "\"" << kv.first << "\":" << kv.second; }
    out << "},\"token_wait_ticks\":{";
    first = true;
    for (const auto& kv : token_wait_ticks_) { if (!first) out << ","; first = false; out << "\"" << kv.first << "\":" << kv.second; }
    out << "}}";
    return out.str();
}

void SotaTelemetry::flush_if_enabled() const {
    const char* path = std::getenv("LORR_SOTA_TELEMETRY_PATH");
    if (!path || std::string(path).empty()) return;
    std::ofstream out(path, std::ios::trunc);
    if (out.is_open()) out << to_json_string() << std::endl;
}

ScopedTimer::ScopedTimer(SotaContext* context, SotaComponent component) : context_(context), component_(component), start_(std::chrono::steady_clock::now()) {}
ScopedTimer::~ScopedTimer() {
    if (!context_) return;
    auto end = std::chrono::steady_clock::now();
    long long us = std::chrono::duration_cast<std::chrono::microseconds>(end - start_).count();
    context_->telemetry().record_timing(component_, us);
}

SotaContext::SotaContext(std::string key) : key_(std::move(key)) {}

std::uint64_t SotaContext::map_hash(const SharedEnvironment* env) {
    if (!env) return 0;
    std::uint64_t h = 1469598103934665603ULL;
    auto mix = [&h](std::uint64_t v) { h ^= v; h *= 1099511628211ULL; };
    mix(static_cast<std::uint64_t>(env->rows));
    mix(static_cast<std::uint64_t>(env->cols));
    for (int cell : env->map) mix(static_cast<std::uint64_t>(cell + 7));
    return h;
}

std::string SotaContext::make_key(const SharedEnvironment* env) {
    if (!env) return "null";
    std::ostringstream out;
    out << env->rows << "x" << env->cols << ":" << env->map_name << ":" << map_hash(env);
    return out.str();
}

std::shared_ptr<SotaContext> SotaContext::for_environment(const SharedEnvironment* env) {
    static std::mutex registry_mutex;
    static std::unordered_map<std::string, std::shared_ptr<SotaContext>> registry;
    std::string key = make_key(env);
    std::lock_guard<std::mutex> lock(registry_mutex);
    auto it = registry.find(key);
    if (it != registry.end() && it->second) return it->second;
    std::shared_ptr<SotaContext> ctx(new SotaContext(key));
    registry[key] = ctx;
    return ctx;
}

bool SotaContext::initialize(const SharedEnvironment* env, int) noexcept {
    if (env_flag_enabled("LORR_SOTA_DISABLE")) return false;
    if (!env || env->rows <= 0 || env->cols <= 0 || static_cast<int>(env->map.size()) != env->rows * env->cols) return false;
    try {
        std::lock_guard<std::mutex> lock(mutex_);
        if (initialized_ && same_map(env)) return true;
        build_from_environment(env);
        initialized_ = true;
        telemetry_.flush_if_enabled();
        return true;
    } catch (...) {
        initialized_ = false;
        return false;
    }
}

bool SotaContext::ready() const { std::lock_guard<std::mutex> lock(mutex_); return initialized_; }
bool SotaContext::same_map(const SharedEnvironment* env) const { return env && key_ == make_key(env); }

void SotaContext::build_from_environment(const SharedEnvironment* env) {
    map_name_ = env->map_name;
    map_ = env->map;
    summary_ = GraphSummary();
    summary_.rows = env->rows;
    summary_.cols = env->cols;
    summary_.cells = env->rows * env->cols;
    build_passability_and_degrees();
    build_components();
    build_lowlink();
    build_bridge_components();
    extract_corridors_and_doors();
    classify_morphology();
    build_regions_and_hubs();
    build_bottlenecks_and_guidance();
    build_distance_oracle();
}

bool SotaContext::in_bounds(int location) const { return location >= 0 && location < summary_.cells; }

std::array<int,4> SotaContext::raw_neighbors(int location) const {
    if (!in_bounds(location) || summary_.cols <= 0) return {{-1,-1,-1,-1}};
    int r = location / summary_.cols, c = location % summary_.cols;
    return {{c + 1 < summary_.cols ? location + 1 : -1,
             r + 1 < summary_.rows ? location + summary_.cols : -1,
             c > 0 ? location - 1 : -1,
             r > 0 ? location - summary_.cols : -1}};
}

bool SotaContext::passable(int location) const { return in_bounds(location) && location < static_cast<int>(passable_.size()) && passable_[location]; }
int SotaContext::degree(int location) const { return in_bounds(location) && location < static_cast<int>(degree_.size()) ? degree_[location] : 0; }
int SotaContext::component_id(int location) const { return in_bounds(location) && location < static_cast<int>(component_id_.size()) ? component_id_[location] : -1; }
int SotaContext::region_id(int location) const { return in_bounds(location) && location < static_cast<int>(region_id_.size()) ? region_id_[location] : -1; }
int SotaContext::corridor_id(int location) const { return in_bounds(location) && location < static_cast<int>(corridor_id_.size()) ? corridor_id_[location] : -1; }

std::vector<int> SotaContext::neighbors(int location) const {
    std::vector<int> out;
    for (int nxt : raw_neighbors(location)) if (nxt >= 0 && passable(nxt)) out.push_back(nxt);
    return out;
}

void SotaContext::build_passability_and_degrees() {
    int n = summary_.cells;
    passable_.assign(n, 0); degree_.assign(n, 0); passable_index_.assign(n, -1); passable_locations_.clear();
    for (int i = 0; i < n; ++i) {
        if (i < static_cast<int>(map_.size()) && map_[i] == 0) {
            passable_[i] = 1;
            passable_index_[i] = static_cast<int>(passable_locations_.size());
            passable_locations_.push_back(i);
        }
    }
    summary_.passable_cells = static_cast<int>(passable_locations_.size());
    summary_.obstacle_cells = n - summary_.passable_cells;
    summary_.obstacle_ratio = n == 0 ? 0.0 : double(summary_.obstacle_cells) / double(n);
    int dead = 0, deg2 = 0, junction = 0;
    for (int loc : passable_locations_) {
        unsigned char d = 0;
        for (int nxt : raw_neighbors(loc)) if (nxt >= 0 && passable(nxt)) ++d;
        degree_[loc] = d;
        if (d <= 1) ++dead;
        if (d == 2) ++deg2;
        if (d >= 3) ++junction;
    }
    double free_count = std::max(1, summary_.passable_cells);
    summary_.dead_end_ratio = double(dead) / free_count;
    summary_.degree_two_ratio = double(deg2) / free_count;
    summary_.junction_ratio = double(junction) / free_count;
}

void SotaContext::build_components() {
    component_id_.assign(summary_.cells, -1); component_sizes_.clear();
    std::queue<int> q;
    int comp = 0, largest = 0;
    for (int loc : passable_locations_) {
        if (component_id_[loc] >= 0) continue;
        int count = 0;
        component_id_[loc] = comp; q.push(loc);
        while (!q.empty()) {
            int u = q.front(); q.pop(); ++count;
            for (int v : neighbors(u)) if (component_id_[v] < 0) { component_id_[v] = comp; q.push(v); }
        }
        component_sizes_.push_back(count);
        largest = std::max(largest, count);
        ++comp;
    }
    summary_.connected_components = comp;
    summary_.largest_component_size = largest;
}

std::uint64_t SotaContext::bridge_key(int a, int b) const {
    if (a > b) std::swap(a, b);
    return (static_cast<std::uint64_t>(static_cast<unsigned int>(a)) << 32) ^ static_cast<unsigned int>(b);
}

bool SotaContext::is_bridge_edge(int a, int b) const { return bridge_lookup_.find(bridge_key(a,b)) != bridge_lookup_.end(); }

void SotaContext::build_lowlink() {
    int n = summary_.cells;
    tin_.assign(n, -1); low_.assign(n, -1); articulation_.assign(n, 0); bridge_endpoint_.assign(n, 0);
    bridges_.clear(); bridge_lookup_.clear();
    struct Frame { int u; int parent; std::vector<int> ns; size_t i; int root_children; };
    std::vector<int> parent(n, -1);
    int timer = 0;
    for (int root : passable_locations_) {
        if (tin_[root] >= 0) continue;
        tin_[root] = low_[root] = timer++;
        std::vector<Frame> stack;
        stack.push_back(Frame{root, -1, neighbors(root), 0, 0});
        while (!stack.empty()) {
            Frame& f = stack.back();
            int u = f.u;
            if (f.i < f.ns.size()) {
                int v = f.ns[f.i++];
                if (v == f.parent) continue;
                if (tin_[v] < 0) {
                    parent[v] = u;
                    if (f.parent < 0) ++f.root_children;
                    tin_[v] = low_[v] = timer++;
                    stack.push_back(Frame{v, u, neighbors(v), 0, 0});
                } else {
                    low_[u] = std::min(low_[u], tin_[v]);
                }
                continue;
            }
            int p = f.parent;
            int root_children = f.root_children;
            stack.pop_back();
            if (p < 0) {
                if (root_children > 1) articulation_[u] = 1;
                continue;
            }
            low_[p] = std::min(low_[p], low_[u]);
            if (parent[p] >= 0 && low_[u] >= tin_[p]) articulation_[p] = 1;
            if (low_[u] > tin_[p]) {
                bridges_.push_back({p,u});
                bridge_lookup_[bridge_key(p,u)] = 1;
                bridge_endpoint_[p] = 1; bridge_endpoint_[u] = 1;
            }
        }
    }
    summary_.articulation_points = 0;
    for (unsigned char a : articulation_) if (a) ++summary_.articulation_points;
    summary_.bridges = static_cast<int>(bridges_.size());
}

void SotaContext::build_bridge_components() {
    bridge_component_id_.assign(summary_.cells, -1); bridge_component_sizes_.clear();
    int comp = 0;
    std::queue<int> q;
    for (int loc : passable_locations_) {
        if (bridge_component_id_[loc] >= 0) continue;
        int count = 0;
        bridge_component_id_[loc] = comp; q.push(loc);
        while (!q.empty()) {
            int u = q.front(); q.pop(); ++count;
            for (int v : neighbors(u)) {
                if (is_bridge_edge(u, v) || bridge_component_id_[v] >= 0) continue;
                bridge_component_id_[v] = comp; q.push(v);
            }
        }
        bridge_component_sizes_.push_back(count);
        ++comp;
    }
    summary_.bridge_connected_components = comp;
}

void SotaContext::extract_corridors_and_doors() {
    corridor_id_.assign(summary_.cells, -1); corridors_.clear(); doors_.clear();
    std::vector<unsigned char> seen(summary_.cells, 0);
    for (int loc : passable_locations_) {
        if (seen[loc] || degree_[loc] > 2) continue;
        CorridorFeature c; c.id = static_cast<int>(corridors_.size());
        std::queue<int> q; q.push(loc); seen[loc] = 1;
        std::set<int> endpoints;
        while (!q.empty()) {
            int u = q.front(); q.pop();
            corridor_id_[u] = c.id; c.cells.push_back(u); ++c.length;
            if (bridge_endpoint_[u]) c.risk += 1.0f;
            for (int v : neighbors(u)) {
                if (degree_[v] <= 2) {
                    if (!seen[v]) { seen[v] = 1; q.push(v); }
                } else endpoints.insert(v);
            }
        }
        if (!endpoints.empty()) {
            c.endpoint_a = *endpoints.begin();
            c.endpoint_b = endpoints.size() > 1 ? *std::next(endpoints.begin()) : *endpoints.begin();
        }
        c.capacity = 1;
        c.risk += std::min(1.0f, static_cast<float>(c.length) / 10.0f);
        corridors_.push_back(c);
    }
    for (int loc : passable_locations_) {
        if (articulation_[loc] || bridge_endpoint_[loc] || (corridor_id_[loc] >= 0 && degree_[loc] <= 2)) {
            DoorFeature d; d.location = loc; d.component_id = component_id_[loc]; d.score = 1.0f + (articulation_[loc] ? 2.0f : 0.0f) + (bridge_endpoint_[loc] ? 2.0f : 0.0f);
            doors_.push_back(d);
        }
    }
    summary_.corridors = static_cast<int>(corridors_.size());
    summary_.doors = static_cast<int>(doors_.size());
}

int SotaContext::select_preferred_direction(int location) const {
    if (!in_bounds(location)) return -1;
    int r = location / std::max(1, summary_.cols);
    int c = location % std::max(1, summary_.cols);
    if (summary_.morphology == MapMorphology::Warehouse) return (r % 2 == 0) ? ((r / 2) % 2 == 0 ? 0 : 2) : ((c / 2) % 2 == 0 ? 1 : 3);
    return -1;
}

void SotaContext::classify_morphology() {
    if (contains_ci(map_name_, "warehouse") || contains_ci(map_name_, "fulfill") || contains_ci(map_name_, "sort")) summary_.morphology = MapMorphology::Warehouse;
    else if (contains_ci(map_name_, "maze")) summary_.morphology = MapMorphology::Maze;
    else if (contains_ci(map_name_, "room")) summary_.morphology = MapMorphology::Room;
    else if (contains_ci(map_name_, "random")) summary_.morphology = MapMorphology::Random;
    else if (contains_ci(map_name_, "boston") || contains_ci(map_name_, "city")) summary_.morphology = MapMorphology::City;
    else if (contains_ci(map_name_, "orz") || contains_ci(map_name_, "game") || contains_ci(map_name_, "iron") || contains_ci(map_name_, "harvest") || contains_ci(map_name_, "scene")) summary_.morphology = MapMorphology::GameTerrain;
    else if (summary_.degree_two_ratio > 0.45) summary_.morphology = MapMorphology::Maze;
    else if (summary_.doors > std::max(4, summary_.passable_cells / 100)) summary_.morphology = MapMorphology::Room;
    else summary_.morphology = MapMorphology::Random;
}

void SotaContext::build_regions_and_hubs() {
    int block = summary_.cells <= 4096 ? 16 : (summary_.cells <= 150000 ? 32 : 64);
    int rr_count = std::max(1, (summary_.rows + block - 1) / block);
    int cc_count = std::max(1, (summary_.cols + block - 1) / block);
    region_id_.assign(summary_.cells, -1); regions_.assign(rr_count * cc_count, RegionFeature());
    for (int rr = 0; rr < rr_count; ++rr) for (int cc = 0; cc < cc_count; ++cc) {
        int id = rr * cc_count + cc; RegionFeature& r = regions_[id];
        r.id = id; r.row_min = rr * block; r.row_max = std::min(summary_.rows, r.row_min + block); r.col_min = cc * block; r.col_max = std::min(summary_.cols, r.col_min + block);
    }
    for (int loc : passable_locations_) {
        int id = (loc / summary_.cols / block) * cc_count + (loc % summary_.cols / block);
        region_id_[loc] = id; ++regions_[id].free_cells;
        if (degree_[loc] >= 3) {
            float score = static_cast<float>(degree_[loc]) + (articulation_[loc] ? 3.0f : 0.0f) + (bridge_endpoint_[loc] ? 2.0f : 0.0f);
            if (score > regions_[id].hub_score) { regions_[id].hub_score = score; regions_[id].hub_location = loc; }
        }
    }
    summary_.regions = static_cast<int>(regions_.size());
}

void SotaContext::build_bottlenecks_and_guidance() {
    bottlenecks_.assign(summary_.cells, BottleneckFeature());
    guidance_.assign(summary_.cells, GuidanceCell());
    for (int loc : passable_locations_) {
        BottleneckFeature b;
        b.articulation = articulation_[loc] != 0; b.bridge_endpoint = bridge_endpoint_[loc] != 0; b.corridor_id = corridor_id_[loc];
        b.capacity = b.corridor_id >= 0 ? 1 : std::max(1, static_cast<int>(degree_[loc]));
        b.centrality = (b.articulation ? 4.0f : 0.0f) + (b.bridge_endpoint ? 3.0f : 0.0f) + (b.corridor_id >= 0 ? 1.5f : 0.0f) + (degree_[loc] >= 3 ? 1.0f : 0.0f);
        b.delay_sensitivity = std::min(10.0f, b.centrality) / 10.0f * (degree_[loc] <= 2 ? 1.75f : 1.25f);
        bottlenecks_[loc] = b;
        GuidanceCell g; g.region_id = region_id_[loc]; g.preferred_direction = select_preferred_direction(loc); g.metering_score = b.delay_sensitivity; g.is_door = b.articulation || b.bridge_endpoint; g.is_warehouse_lane = summary_.morphology == MapMorphology::Warehouse && degree_[loc] == 2; g.is_intersection = degree_[loc] >= 3;
        guidance_[loc] = g;
        if (g.is_warehouse_lane) ++summary_.warehouse_lane_cells;
        if (g.is_intersection) ++summary_.warehouse_intersections;
    }
}

std::vector<int> SotaContext::bfs_distances(int source, int expansion_limit) const {
    std::vector<int> dist(summary_.cells, kUnreachableDistance);
    if (!passable(source)) return dist;
    std::queue<int> q; q.push(source); dist[source] = 0;
    int expansions = 0;
    while (!q.empty()) {
        int u = q.front(); q.pop();
        if (expansion_limit >= 0 && ++expansions > expansion_limit) break;
        for (int v : neighbors(u)) if (dist[v] == kUnreachableDistance) { dist[v] = dist[u] + 1; q.push(v); }
    }
    return dist;
}

int SotaContext::manhattan(int a, int b) const {
    if (!in_bounds(a) || !in_bounds(b) || summary_.cols <= 0) return kUnreachableDistance;
    return std::abs(a / summary_.cols - b / summary_.cols) + std::abs(a % summary_.cols - b % summary_.cols);
}

int SotaContext::heuristic(int location, int target) const {
    int h = manhattan(location, target);
    for (const auto& table : landmark_distances_) {
        if (location < static_cast<int>(table.size()) && target < static_cast<int>(table.size()) && table[location] < kUnreachableDistance && table[target] < kUnreachableDistance) h = std::max(h, std::abs(table[location] - table[target]));
    }
    return finite_distance(h);
}

int SotaContext::approximate_huge_distance(int source, int target) const {
    if (!passable(source) || !passable(target)) return kUnreachableDistance;
    if (component_id_[source] != component_id_[target]) return kUnreachableDistance;
    return manhattan(source, target) + (region_id_[source] == region_id_[target] ? 0 : 32);
}

int SotaContext::astar_distance(int source, int target, int expansion_limit) const {
    if (!passable(source) || !passable(target)) return kUnreachableDistance;
    if (source == target) return 0;
    if (component_id_[source] != component_id_[target]) return kUnreachableDistance;
    struct Node { int f, g, loc; bool operator<(const Node& o) const { return f != o.f ? f > o.f : g < o.g; } };
    std::priority_queue<Node> open;
    std::unordered_map<int,int> best; best.reserve(4096);
    best[source] = 0; open.push({heuristic(source, target), 0, source});
    int expansions = 0;
    while (!open.empty()) {
        Node cur = open.top(); open.pop();
        auto it = best.find(cur.loc);
        if (it == best.end() || it->second != cur.g) continue;
        if (cur.loc == target) return cur.g;
        if (++expansions > expansion_limit) return approximate_huge_distance(source, target);
        for (int nxt : neighbors(cur.loc)) {
            int ng = cur.g + 1;
            auto old = best.find(nxt);
            if (old != best.end() && old->second <= ng) continue;
            best[nxt] = ng;
            open.push({ng + heuristic(nxt, target), ng, nxt});
        }
    }
    return kUnreachableDistance;
}

void SotaContext::build_distance_oracle() {
    all_pairs_distances_.clear(); landmark_distances_.clear(); landmark_locations_.clear(); source_distance_cache_.clear(); source_cache_lru_.clear();
    if (summary_.passable_cells <= kSmallAllPairsFreeLimit) {
        summary_.distance_mode = DistanceMode::SmallExact;
        all_pairs_distances_.reserve(summary_.passable_cells);
        for (int source : passable_locations_) all_pairs_distances_.push_back(bfs_distances(source));
        return;
    }
    summary_.distance_mode = summary_.passable_cells <= kMediumFreeLimit ? DistanceMode::LandmarkAStar : DistanceMode::HugeLocal;
    source_cache_limit_ = summary_.passable_cells <= kMediumFreeLimit ? 32 : 8;
    auto nearest = [this](int r, int c) {
        int best = passable_locations_.empty() ? -1 : passable_locations_.front(), best_d = kUnreachableDistance;
        for (int loc : passable_locations_) {
            int d = std::abs(loc / summary_.cols - r) + std::abs(loc % summary_.cols - c);
            if (d < best_d) { best_d = d; best = loc; }
        }
        return best;
    };
    if (!passable_locations_.empty()) {
        std::vector<int> seeds = {nearest(0,0), nearest(0,std::max(0, summary_.cols-1)), nearest(std::max(0, summary_.rows-1),0), nearest(std::max(0, summary_.rows-1), std::max(0, summary_.cols-1))};
        for (int s : seeds) if (s >= 0 && std::find(landmark_locations_.begin(), landmark_locations_.end(), s) == landmark_locations_.end()) landmark_locations_.push_back(s);
        for (int lm : landmark_locations_) landmark_distances_.push_back(bfs_distances(lm));
    }
}

int SotaContext::distance(int source, int target) const noexcept {
    try {
        if (!passable(source) || !passable(target)) return kUnreachableDistance;
        if (source == target) return 0;
        if (component_id_[source] != component_id_[target]) return kUnreachableDistance;
        if (summary_.distance_mode == DistanceMode::SmallExact) {
            int idx = passable_index_[source];
            if (idx >= 0 && idx < static_cast<int>(all_pairs_distances_.size())) return finite_distance(all_pairs_distances_[idx][target]);
            return kUnreachableDistance;
        }
        if (summary_.distance_mode == DistanceMode::LandmarkAStar) {
            std::lock_guard<std::mutex> lock(distance_mutex_);
            auto it = source_distance_cache_.find(source);
            if (it == source_distance_cache_.end()) {
                std::vector<int> d = bfs_distances(source);
                int answer = finite_distance(d[target]);
                source_distance_cache_[source] = std::move(d);
                source_cache_lru_.push_back(source);
                while (source_distance_cache_.size() > source_cache_limit_ && !source_cache_lru_.empty()) { int old = source_cache_lru_.front(); source_cache_lru_.pop_front(); if (old != source) source_distance_cache_.erase(old); }
                return answer;
            }
            return finite_distance(it->second[target]);
        }
        return astar_distance(source, target, kHugeAStarExpansionLimit);
    } catch (...) { return kUnreachableDistance; }
}

void SotaContext::update_dynamic_state(const SharedEnvironment* env) noexcept {
    if (!env) return;
    try {
        std::lock_guard<std::mutex> lock(mutex_);
        telemetry_.update_from_environment(env);
        for (auto& r : regions_) { r.dynamic_occupancy = 0; r.dynamic_delayed = 0; }
        std::vector<int> corridor_queue(corridors_.size(), 0);
        const auto& states = env->system_states.empty() ? env->curr_states : env->system_states;
        for (const State& s : states) {
            int loc = s.location;
            if (!passable(loc)) continue;
            int rid = region_id_[loc];
            if (rid >= 0 && rid < static_cast<int>(regions_.size())) { ++regions_[rid].dynamic_occupancy; if (s.delay.inDelay) ++regions_[rid].dynamic_delayed; }
            int cid = corridor_id_[loc];
            if (cid >= 0 && cid < static_cast<int>(corridor_queue.size())) ++corridor_queue[cid];
        }
        double mean = 0.0; int count = 0;
        for (const RegionFeature& r : regions_) if (r.free_cells > 0) { mean += double(r.dynamic_occupancy) / double(r.free_cells); ++count; }
        mean = count ? mean / double(count) : 0.0;
        double var = 0.0;
        for (const RegionFeature& r : regions_) if (r.free_cells > 0) { double load = double(r.dynamic_occupancy) / double(r.free_cells); var += (load - mean) * (load - mean); }
        telemetry_.set_region_imbalance(count ? std::sqrt(var / double(count)) : 0.0);
        for (int i = 0; i < static_cast<int>(corridor_queue.size()); ++i) telemetry_.record_bottleneck_queue(i, corridor_queue[i]);
    } catch (...) {}
}

const BottleneckFeature& SotaContext::bottleneck(int location) const {
    static const BottleneckFeature empty;
    if (!in_bounds(location) || location >= static_cast<int>(bottlenecks_.size())) return empty;
    return bottlenecks_[location];
}

const GuidanceCell& SotaContext::guidance(int location) const {
    static const GuidanceCell empty;
    if (!in_bounds(location) || location >= static_cast<int>(guidance_.size())) return empty;
    return guidance_[location];
}

} // namespace sota
