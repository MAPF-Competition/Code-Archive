#include "SotaExecutor.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdlib>
#include <cmath>
#include <deque>
#include <limits>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace sota {
namespace {

constexpr int kNoToken = std::numeric_limits<int>::min();
constexpr int kStagnationThreshold = 8;
constexpr int kTokenStarvationTicks = 14;
constexpr int kMaxQueuedPlanActions = 64;

bool env_flag_enabled(const char* name)
{
    const char* value = std::getenv(name);
    if (!value) return false;
    std::string v(value);
    std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c){ return static_cast<char>(std::tolower(c)); });
    return v == "1" || v == "true" || v == "yes" || v == "on";
}

struct Deadline {
    std::chrono::steady_clock::time_point end;
    bool expired() const { return std::chrono::steady_clock::now() >= end; }
};

Deadline make_deadline(int time_limit_ms)
{
    const int guarded = std::max(1, time_limit_ms - (time_limit_ms >= 5 ? 1 : 0));
    return Deadline{std::chrono::steady_clock::now() + std::chrono::milliseconds(guarded)};
}

int map_cells(const SharedEnvironment* env)
{
    return (!env || env->rows <= 0 || env->cols <= 0) ? 0 : env->rows * env->cols;
}

bool in_bounds(const SharedEnvironment* env, int loc)
{
    return env && loc >= 0 && loc < map_cells(env);
}

bool passable(const std::shared_ptr<SotaContext>& ctx, const SharedEnvironment* env, int loc)
{
    if (!in_bounds(env, loc)) return false;
    if (ctx && ctx->ready()) return ctx->passable(loc);
    return loc < static_cast<int>(env->map.size()) && env->map[loc] == 0;
}

int forward_target(const SharedEnvironment* env, int loc, int orientation)
{
    if (!in_bounds(env, loc) || !env || env->cols <= 0) return -1;
    const int row = loc / env->cols;
    const int col = loc % env->cols;
    switch (orientation) {
        case 0: return col + 1 < env->cols ? loc + 1 : -1;
        case 1: return row + 1 < env->rows ? loc + env->cols : -1;
        case 2: return col > 0 ? loc - 1 : -1;
        case 3: return row > 0 ? loc - env->cols : -1;
        default: return -1;
    }
}

bool is_mid_action(const State& s)
{
    return s.counter.count > 0 && s.current_action != Action::NA;
}

Action normalized_front_action(const std::vector<Action>& staged, const State& s)
{
    if (is_mid_action(s)) return s.current_action;
    if (staged.empty()) return Action::W;
    return staged.front();
}

bool is_progress_action(Action a)
{
    return a == Action::FW || a == Action::CR || a == Action::CCR;
}

int direction_sign(const SharedEnvironment* env, int from, int to)
{
    if (!env || !in_bounds(env, from) || !in_bounds(env, to)) return 0;
    if (to == from + 1 || to == from + env->cols) return 1;
    if (to == from - 1 || to == from - env->cols) return -1;
    return to >= from ? 1 : -1;
}

struct CorridorTokenState {
    int direction = 0;
    int last_grant_timestep = -1;
    int wait_positive = 0;
    int wait_negative = 0;
    int force_direction = 0;
};

struct ExecutorState {
    bool initialized = false;
    int window_size = 4;
    int last_timestep = -1;
    int global_stagnation = 0;
    int recovery_bias = 1;
    std::vector<int> previous_locations;
    std::vector<int> previous_orientations;
    std::vector<State> predicted_states;
    std::unordered_map<int, std::deque<int>> cell_queues;
    std::unordered_map<int, CorridorTokenState> corridor_tokens;
    std::deque<double> delay_window;
    double recent_delay_rate = 0.0;
    int headway_cells = 0;
    long long stale_plan_events = 0;
    long long executor_cycles = 0;
    ExecutorRunSummary last_summary;
};

std::mutex& state_mutex()
{
    static std::mutex m;
    return m;
}

std::unordered_map<const SharedEnvironment*, ExecutorState>& state_registry()
{
    static std::unordered_map<const SharedEnvironment*, ExecutorState> states;
    return states;
}

ExecutorState& state_for(SharedEnvironment* env)
{
    std::lock_guard<std::mutex> lock(state_mutex());
    return state_registry()[env];
}

const ExecutorState* const_state_for(SharedEnvironment* env)
{
    std::lock_guard<std::mutex> lock(state_mutex());
    auto it = state_registry().find(env);
    return it == state_registry().end() ? nullptr : &it->second;
}

void erase_agent_from_queue(std::deque<int>& q, int agent)
{
    if (!q.empty() && q.front() == agent) {
        q.pop_front();
        return;
    }
    auto it = std::find(q.begin(), q.end(), agent);
    if (it != q.end()) q.erase(it);
}

int token_key_for_edge(const std::shared_ptr<SotaContext>& ctx, const SharedEnvironment* env, int from, int to)
{
    if (!ctx || !ctx->ready() || !in_bounds(env, from) || !in_bounds(env, to)) return kNoToken;
    const int from_c = ctx->corridor_id(from);
    const int to_c = ctx->corridor_id(to);
    if (from_c >= 0 && to_c >= 0 && from_c == to_c) return from_c;
    if (to_c >= 0) return to_c;
    if (from_c >= 0) return from_c;
    const GuidanceCell& gt = ctx->guidance(to);
    const GuidanceCell& gf = ctx->guidance(from);
    const BottleneckFeature& bt = ctx->bottleneck(to);
    if (gt.is_door || bt.articulation || bt.bridge_endpoint || (bt.capacity <= 1 && bt.centrality > 0.0f)) return -1 - to;
    if (gf.is_door) return -1 - from;
    return kNoToken;
}

int location_token_key(const std::shared_ptr<SotaContext>& ctx, const SharedEnvironment* env, int loc)
{
    if (!ctx || !ctx->ready() || !in_bounds(env, loc)) return kNoToken;
    const int cid = ctx->corridor_id(loc);
    if (cid >= 0) return cid;
    const GuidanceCell& g = ctx->guidance(loc);
    const BottleneckFeature& b = ctx->bottleneck(loc);
    if (g.is_door || b.articulation || b.bridge_endpoint || (b.capacity <= 1 && b.centrality > 0.0f)) return -1 - loc;
    return kNoToken;
}

bool edge_exits_token(const std::shared_ptr<SotaContext>& ctx, const SharedEnvironment* env, int from, int to, int key)
{
    if (key == kNoToken || !ctx || !ctx->ready()) return false;
    const int from_key = location_token_key(ctx, env, from);
    const int to_key = location_token_key(ctx, env, to);
    return from_key == key && to_key != key;
}

void update_delay_observer(ExecutorState& st, const SharedEnvironment* env)
{
    if (!env || env->num_of_agents <= 0) return;
    int delayed = 0;
    const auto& states = env->system_states.empty() ? env->curr_states : env->system_states;
    for (const State& s : states) if (s.delay.inDelay) ++delayed;
    st.delay_window.push_back(static_cast<double>(delayed) / static_cast<double>(std::max(1, env->num_of_agents)));
    while (st.delay_window.size() > 64) st.delay_window.pop_front();
    double total = 0.0;
    for (double v : st.delay_window) total += v;
    st.recent_delay_rate = st.delay_window.empty() ? 0.0 : total / static_cast<double>(st.delay_window.size());
    st.headway_cells = st.recent_delay_rate > 0.08 ? 2 : (st.recent_delay_rate > 0.02 ? 1 : 0);
}

void ensure_state_shape(ExecutorState& st, const SharedEnvironment* env)
{
    const int n = std::max(0, env ? env->num_of_agents : 0);
    if (static_cast<int>(st.previous_locations.size()) != n) st.previous_locations.assign(n, -1);
    if (static_cast<int>(st.previous_orientations.size()) != n) st.previous_orientations.assign(n, -1);
    if (static_cast<int>(st.predicted_states.size()) != n) {
        if (env && static_cast<int>(env->system_states.size()) == n) st.predicted_states = env->system_states;
        else st.predicted_states.assign(n, State());
    }
}

long long sanitize_staged_actions(ExecutorState& st,
                                  const std::shared_ptr<SotaContext>& ctx,
                                  const SharedEnvironment* env,
                                  std::vector<std::vector<Action>>& staged_actions)
{
    if (!env) return 0;
    const int n = std::max(0, env->num_of_agents);
    if (static_cast<int>(staged_actions.size()) != n) staged_actions.resize(n);
    long long stale = 0;
    const auto& states = !env->system_states.empty() ? env->system_states : env->curr_states;
    for (int a = 0; a < n && a < static_cast<int>(states.size()); ++a) {
        auto& staged = staged_actions[a];
        while (!staged.empty() && (staged.front() == Action::W || staged.front() == Action::NA)) staged.erase(staged.begin());
        if (staged.size() > static_cast<size_t>(kMaxQueuedPlanActions)) {
            staged.resize(kMaxQueuedPlanActions);
            ++stale;
        }
        const State& s = states[a];
        if (!passable(ctx, env, s.location)) {
            if (!staged.empty()) { staged.clear(); ++stale; }
            continue;
        }
        if (!staged.empty()) {
            const Action front = staged.front();
            if (front == Action::FW) {
                const int target = forward_target(env, s.location, s.orientation);
                if (!passable(ctx, env, target)) {
                    staged.clear();
                    ++stale;
                    continue;
                }
            }
        }
        if (a < static_cast<int>(st.predicted_states.size()) && !is_mid_action(s)) {
            const State& p = st.predicted_states[a];
            if (p.location >= 0 && (p.location != s.location || p.orientation != s.orientation) && staged.size() > 1) {
                staged.resize(1);
                ++stale;
            }
        }
    }
    st.stale_plan_events += stale;
    return stale;
}

void append_plan_window(ExecutorState& st,
                        const SharedEnvironment* env,
                        const Plan& plan,
                        std::vector<std::vector<Action>>& staged_actions,
                        const Deadline& deadline,
                        const std::vector<unsigned char>& append_allowed)
{
    if (!env) return;
    const int n = std::max(0, env->num_of_agents);
    if (static_cast<int>(staged_actions.size()) != n) staged_actions.resize(n);
    const int horizon = std::max(1, std::min(st.window_size, kMaxQueuedPlanActions));
    const auto& actions = plan.actions;
    for (int a = 0; a < n; ++a) {
        if ((a & 255) == 0 && deadline.expired()) return;
        if (a >= static_cast<int>(actions.size())) continue;
        if (a >= static_cast<int>(append_allowed.size()) || !append_allowed[a]) continue;
        int appended = 0;
        for (Action action : actions[a]) {
            if (appended >= horizon) break;
            if (action == Action::NA || action == Action::W) { ++appended; continue; }
            if (staged_actions[a].size() < static_cast<size_t>(kMaxQueuedPlanActions)) staged_actions[a].push_back(action);
            ++appended;
        }
    }
}

State macro_apply(const std::shared_ptr<SotaContext>& ctx, const SharedEnvironment* env, State s, Action action)
{
    if (action == Action::FW) {
        const int target = forward_target(env, s.location, s.orientation);
        if (passable(ctx, env, target)) s.location = target;
    } else if (action == Action::CR) {
        s.orientation = (s.orientation + 1) % 4;
    } else if (action == Action::CCR) {
        s.orientation = (s.orientation + 3) % 4;
    }
    s.current_action = Action::NA;
    s.counter.count = 0;
    s.timestep += 1;
    return s;
}

void rebuild_cell_queues(ExecutorState& st,
                         const std::shared_ptr<SotaContext>& ctx,
                         const SharedEnvironment* env,
                         const std::vector<std::vector<Action>>& staged_actions)
{
    st.cell_queues.clear();
    if (!env) return;
    const int n = std::max(0, env->num_of_agents);
    const auto& states = !env->system_states.empty() ? env->system_states : env->curr_states;
    for (int a = 0; a < n && a < static_cast<int>(states.size()); ++a) {
        State s = states[a];
        if (!passable(ctx, env, s.location)) continue;
        st.cell_queues[s.location].push_back(a);
        const auto& staged = a < static_cast<int>(staged_actions.size()) ? staged_actions[a] : std::vector<Action>();
        int scanned = 0;
        for (Action action : staged) {
            if (++scanned > kMaxQueuedPlanActions) break;
            if (action == Action::FW) {
                const int target = forward_target(env, s.location, s.orientation);
                if (!passable(ctx, env, target)) break;
                st.cell_queues[target].push_back(a);
                s.location = target;
            } else if (action == Action::CR) {
                s.orientation = (s.orientation + 1) % 4;
            } else if (action == Action::CCR) {
                s.orientation = (s.orientation + 3) % 4;
            }
        }
    }
}

std::vector<State> predict_macro_states(const std::shared_ptr<SotaContext>& ctx,
                                        const SharedEnvironment* env,
                                        const std::vector<std::vector<Action>>& staged_actions,
                                        int horizon)
{
    const int n = std::max(0, env ? env->num_of_agents : 0);
    std::vector<State> predicted;
    if (env && static_cast<int>(env->system_states.size()) == n) predicted = env->system_states;
    else if (env && static_cast<int>(env->curr_states.size()) == n) predicted = env->curr_states;
    else predicted.assign(n, State());
    for (int a = 0; a < n; ++a) {
        const auto& staged = a < static_cast<int>(staged_actions.size()) ? staged_actions[a] : std::vector<Action>();
        const int limit = std::min<int>(std::min<int>(horizon, staged.size()), kMaxQueuedPlanActions);
        for (int i = 0; i < limit; ++i) predicted[a] = macro_apply(ctx, env, predicted[a], staged[i]);
    }
    return predicted;
}

int update_progress_and_queues(ExecutorState& st, const SharedEnvironment* env)
{
    if (!env) return 0;
    ensure_state_shape(st, env);
    const int n = std::max(0, env->num_of_agents);
    const auto& states = !env->system_states.empty() ? env->system_states : env->curr_states;
    int progress = 0;
    for (int a = 0; a < n && a < static_cast<int>(states.size()); ++a) {
        const int loc = states[a].location;
        const int ori = states[a].orientation;
        if (st.previous_locations[a] < 0) {
            st.previous_locations[a] = loc;
            st.previous_orientations[a] = ori;
            continue;
        }
        if (st.previous_locations[a] != loc) {
            auto it = st.cell_queues.find(st.previous_locations[a]);
            if (it != st.cell_queues.end()) erase_agent_from_queue(it->second, a);
            st.previous_locations[a] = loc;
            ++progress;
        }
        if (st.previous_orientations[a] != ori) {
            st.previous_orientations[a] = ori;
            ++progress;
        }
    }
    if (progress > 0) st.global_stagnation = 0;
    else ++st.global_stagnation;
    return progress;
}

struct AgentIntent {
    Action action = Action::W;
    int source = -1;
    int target = -1;
    int token_key = kNoToken;
    int token_direction = 0;
    bool has_action = false;
    bool delayed = false;
    bool mid_action = false;
    bool wants_fw = false;
    bool wants_progress = false;
    bool valid = false;
};


struct MotionBox {
    double x0 = 0.0;
    double y0 = 0.0;
    double x1 = 0.0;
    double y1 = 0.0;
    double size = 1.0;
};

struct RectD {
    double min_x = 0.0;
    double min_y = 0.0;
    double max_x = 0.0;
    double max_y = 0.0;
};

RectD swept_rect(const MotionBox& m)
{
    return RectD{std::min(m.x0, m.x1), std::min(m.y0, m.y1), std::max(m.x0, m.x1) + m.size, std::max(m.y0, m.y1) + m.size};
}

bool rects_overlap(const RectD& a, const RectD& b)
{
    return a.min_x < b.max_x && a.max_x > b.min_x && a.min_y < b.max_y && a.max_y > b.min_y;
}

bool interval_overlap(double d0, double dv, double lower, double upper, double& out_t0, double& out_t1)
{
    const double eps = 1e-7;
    if (std::abs(dv) < eps) {
        if (d0 > lower + eps && d0 < upper - eps) {
            out_t0 = 0.0;
            out_t1 = 1.0;
            return true;
        }
        return false;
    }
    double t0 = (lower - d0) / dv;
    double t1 = (upper - d0) / dv;
    if (t0 > t1) std::swap(t0, t1);
    const double teps = eps / std::abs(dv);
    out_t0 = std::max(0.0, t0 + teps);
    out_t1 = std::min(1.0, t1 - teps);
    return out_t0 <= out_t1;
}

bool moving_boxes_collide(const MotionBox& a, const MotionBox& b)
{
    if (!rects_overlap(swept_rect(a), swept_rect(b))) return false;
    const double d0x = a.x0 - b.x0;
    const double d0y = a.y0 - b.y0;
    const double dvx = (a.x1 - a.x0) - (b.x1 - b.x0);
    const double dvy = (a.y1 - a.y0) - (b.y1 - b.y0);
    double tx0 = 0.0, tx1 = 1.0, ty0 = 0.0, ty1 = 1.0;
    if (!interval_overlap(d0x, dvx, -a.size, b.size, tx0, tx1)) return false;
    if (!interval_overlap(d0y, dvy, -a.size, b.size, ty0, ty1)) return false;
    return std::max(tx0, ty0) <= std::min(tx1, ty1);
}

std::pair<double,double> real_xy(const SharedEnvironment* env, const State& s)
{
    if (!env || env->cols <= 0 || s.location < 0) return {0.0, 0.0};
    double x = static_cast<double>(s.location % env->cols);
    double y = static_cast<double>(s.location / env->cols);
    if (s.current_action == Action::FW && s.counter.maxCount > 0 && s.counter.count > 0) {
        const double frac = static_cast<double>(s.counter.count) / static_cast<double>(s.counter.maxCount);
        switch (s.orientation) {
            case 0: x += frac; break;
            case 1: y += frac; break;
            case 2: x -= frac; break;
            case 3: y -= frac; break;
            default: break;
        }
    }
    return {x, y};
}

MotionBox motion_box_for(const SharedEnvironment* env, const State& s, const AgentIntent& intent, bool go)
{
    auto start = real_xy(env, s);
    MotionBox box;
    box.x0 = box.x1 = start.first;
    box.y0 = box.y1 = start.second;
    if (!go || !intent.wants_fw) return box;
    int max_count = std::max(1, s.counter.maxCount);
    int next_count = s.counter.count + 1;
    double frac = static_cast<double>(std::min(next_count, max_count)) / static_cast<double>(max_count);
    if (!is_mid_action(s)) frac = 1.0 / static_cast<double>(max_count);
    if (next_count >= max_count) frac = 1.0;
    int base = s.location;
    if (s.current_action == Action::FW && s.counter.count > 0) {
        // Fraction is absolute progress along the current edge from the stored grid cell.
    }
    double x = static_cast<double>(base % std::max(1, env->cols));
    double y = static_cast<double>(base / std::max(1, env->cols));
    switch (s.orientation) {
        case 0: x += frac; break;
        case 1: y += frac; break;
        case 2: x -= frac; break;
        case 3: y -= frac; break;
        default: break;
    }
    box.x1 = x;
    box.y1 = y;
    return box;
}

void add_motion_to_bins(const MotionBox& motion, int agent, const SharedEnvironment* env, std::unordered_map<int, std::vector<int>>& bins)
{
    if (!env || env->rows <= 0 || env->cols <= 0) return;
    RectD r = swept_rect(motion);
    int c0 = std::max(0, static_cast<int>(std::floor(r.min_x)) - 1);
    int r0 = std::max(0, static_cast<int>(std::floor(r.min_y)) - 1);
    int c1 = std::min(env->cols - 1, static_cast<int>(std::ceil(r.max_x)) + 1);
    int r1 = std::min(env->rows - 1, static_cast<int>(std::ceil(r.max_y)) + 1);
    for (int rr = r0; rr <= r1; ++rr) {
        for (int cc = c0; cc <= c1; ++cc) bins[rr * env->cols + cc].push_back(agent);
    }
}

void apply_local_motion_safety_filter(const SharedEnvironment* env,
                                      const std::vector<State>& states,
                                      const std::vector<AgentIntent>& intents,
                                      std::vector<ExecutionCommand>& commands)
{
    const int n = static_cast<int>(commands.size());
    std::vector<MotionBox> motions(n);
    for (int a = 0; a < n; ++a) motions[a] = motion_box_for(env, states[a], intents[a], commands[a] == ExecutionCommand::GO);
    std::vector<int> order(n);
    for (int i = 0; i < n; ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](int lhs, int rhs) {
        const bool lm = intents[lhs].mid_action, rm = intents[rhs].mid_action;
        if (lm != rm) return lm;
        const bool lf = intents[lhs].wants_fw, rf = intents[rhs].wants_fw;
        if (lf != rf) return lf;
        return lhs < rhs;
    });
    std::unordered_map<int, std::vector<int>> bins;
    bins.reserve(n * 4 + 1);
    std::vector<unsigned char> accepted(n, 0);
    for (int a = 0; a < n; ++a) {
        if (commands[a] == ExecutionCommand::STOP) {
            accepted[a] = 1;
            add_motion_to_bins(motions[a], a, env, bins);
        }
    }
    std::vector<int> seen(n, 0);
    int token = 0;
    for (int a : order) {
        if (commands[a] != ExecutionCommand::GO) continue;
        const MotionBox& m = motions[a];
        RectD r = swept_rect(m);
        int c0 = std::max(0, static_cast<int>(std::floor(r.min_x)) - 1);
        int r0 = std::max(0, static_cast<int>(std::floor(r.min_y)) - 1);
        int c1 = std::min(env->cols - 1, static_cast<int>(std::ceil(r.max_x)) + 1);
        int r1 = std::min(env->rows - 1, static_cast<int>(std::ceil(r.max_y)) + 1);
        bool conflict = false;
        ++token;
        for (int rr = r0; rr <= r1 && !conflict; ++rr) {
            for (int cc = c0; cc <= c1 && !conflict; ++cc) {
                auto it = bins.find(rr * env->cols + cc);
                if (it == bins.end()) continue;
                for (int b : it->second) {
                    if (b == a || b < 0 || b >= n || !accepted[b] || seen[b] == token) continue;
                    seen[b] = token;
                    if (moving_boxes_collide(m, motions[b])) { conflict = true; break; }
                }
            }
        }
        if (conflict) {
            commands[a] = ExecutionCommand::STOP;
            motions[a] = motion_box_for(env, states[a], intents[a], false);
        }
        accepted[a] = 1;
        add_motion_to_bins(motions[a], a, env, bins);
    }
}


void cleanup_stopped_dependencies(const std::unordered_map<int,int>& current_owner,
                                  const std::vector<AgentIntent>& intents,
                                  std::vector<ExecutionCommand>& commands)
{
    const int n = static_cast<int>(commands.size());
    std::vector<std::vector<int>> followers(n);
    std::deque<int> newly_stopped;
    for (int a = 0; a < n; ++a) {
        if (commands[a] != ExecutionCommand::GO || !intents[a].wants_fw) continue;
        auto occ = current_owner.find(intents[a].target);
        if (occ == current_owner.end() || occ->second == a) continue;
        const int blocker = occ->second;
        if (blocker < 0 || blocker >= n || commands[blocker] != ExecutionCommand::GO || !intents[blocker].wants_fw) {
            commands[a] = ExecutionCommand::STOP;
            newly_stopped.push_back(a);
        } else {
            followers[blocker].push_back(a);
        }
    }
    while (!newly_stopped.empty()) {
        const int blocker = newly_stopped.front();
        newly_stopped.pop_front();
        if (blocker < 0 || blocker >= n) continue;
        for (int follower : followers[blocker]) {
            if (follower < 0 || follower >= n || commands[follower] != ExecutionCommand::GO) continue;
            commands[follower] = ExecutionCommand::STOP;
            newly_stopped.push_back(follower);
        }
    }
}

struct ResolveContext {
    ExecutorState& st;
    std::shared_ptr<SotaContext> ctx;
    SharedEnvironment* env = nullptr;
    const std::vector<State>* states = nullptr;
    std::vector<AgentIntent>* intents = nullptr;
    std::unordered_map<int,int>* current_owner = nullptr;
    std::unordered_map<int,int>* target_winner = nullptr;
    std::unordered_map<int,int>* token_occupancy = nullptr;
    std::unordered_map<int,int>* token_direction = nullptr;
    std::unordered_map<int,int>* intersection_winner = nullptr;
    std::vector<int> status;
    std::vector<unsigned char> decision;
    std::vector<unsigned char> resolves_to_leave;
    std::vector<int> cycle_agents;
    Deadline deadline;
};

bool tpg_queue_allows(const ResolveContext& rc, int agent, const AgentIntent& intent)
{
    if (intent.mid_action || !intent.wants_fw) return true;
    auto it = rc.st.cell_queues.find(intent.target);
    if (it == rc.st.cell_queues.end() || it->second.empty()) return true;
    return it->second.front() == agent;
}

bool token_allows(const ResolveContext& rc, const AgentIntent& intent)
{
    if (intent.token_key == kNoToken) return true;
    if (edge_exits_token(rc.ctx, rc.env, intent.source, intent.target, intent.token_key)) return true;
    auto dir_it = rc.token_direction->find(intent.token_key);
    const int dir = dir_it == rc.token_direction->end() ? 0 : dir_it->second;
    if (dir == 0) return true;
    return dir == intent.token_direction;
}

bool is_intersection_metered(const std::shared_ptr<SotaContext>& ctx, const SharedEnvironment* env, int loc)
{
    if (!ctx || !ctx->ready() || !in_bounds(env, loc)) return false;
    const GuidanceCell& g = ctx->guidance(loc);
    const BottleneckFeature& b = ctx->bottleneck(loc);
    return g.is_intersection || (b.centrality > 0.0f && ctx->degree(loc) >= 3);
}

bool headway_allows(const ResolveContext& rc, int agent)
{
    const AgentIntent& intent = (*rc.intents)[agent];
    if (!intent.wants_fw || intent.mid_action || rc.st.headway_cells <= 0) return true;
    if (!rc.ctx || !rc.ctx->ready()) return true;
    const bool risky = rc.ctx->corridor_id(intent.source) >= 0 || rc.ctx->corridor_id(intent.target) >= 0 || rc.ctx->bottleneck(intent.target).delay_sensitivity > 0.15f;
    if (!risky) return true;
    int probe = intent.target;
    for (int h = 0; h < rc.st.headway_cells; ++h) {
        probe = forward_target(rc.env, probe, (*rc.states)[agent].orientation);
        if (!in_bounds(rc.env, probe)) break;
        auto occ = rc.current_owner->find(probe);
        if (occ != rc.current_owner->end() && occ->second != agent) return false;
    }
    return true;
}

bool can_go_recursive(int agent, ResolveContext& rc)
{
    if (agent < 0 || agent >= static_cast<int>(rc.status.size())) return false;
    if (rc.status[agent] == 2) return rc.decision[agent] != 0;
    if (rc.status[agent] == 1) {
        rc.cycle_agents.push_back(agent);
        return false;
    }
    if ((agent & 255) == 0 && rc.deadline.expired()) return false;
    rc.status[agent] = 1;
    const AgentIntent& intent = (*rc.intents)[agent];
    bool allow = false;
    bool leaves_source = false;
    if (!intent.has_action || !intent.valid || intent.delayed) {
        allow = false;
    } else if (intent.action == Action::CR || intent.action == Action::CCR) {
        allow = true;
        leaves_source = false;
    } else if (intent.wants_fw) {
        auto winner_it = rc.target_winner->find(intent.target);
        if (winner_it != rc.target_winner->end() && winner_it->second != agent) {
            allow = false;
        } else if (!tpg_queue_allows(rc, agent, intent)) {
            allow = false;
        } else if (!token_allows(rc, intent)) {
            allow = false;
        } else if (!headway_allows(rc, agent)) {
            allow = false;
        } else {
            auto meter_it = rc.intersection_winner->find(intent.target);
            if (meter_it != rc.intersection_winner->end() && meter_it->second != agent) {
                allow = false;
            } else {
                auto occ = rc.current_owner->find(intent.target);
                if (occ == rc.current_owner->end() || occ->second == agent) {
                    allow = true;
                } else {
                    const int blocker = occ->second;
                    const AgentIntent& bi = (*rc.intents)[blocker];
                    if (blocker == agent || bi.delayed || !bi.wants_fw) {
                        allow = false;
                    } else if (can_go_recursive(blocker, rc) && rc.resolves_to_leave[blocker]) {
                        allow = true;
                    } else {
                        allow = false;
                    }
                }
            }
        }
        leaves_source = allow;
    }
    rc.status[agent] = 2;
    rc.decision[agent] = allow ? 1 : 0;
    rc.resolves_to_leave[agent] = leaves_source ? 1 : 0;
    return allow;
}

void choose_target_and_intersection_winners(const std::shared_ptr<SotaContext>& ctx,
                                            const SharedEnvironment* env,
                                            const std::vector<State>& states,
                                            const std::vector<AgentIntent>& intents,
                                            std::unordered_map<int,int>& target_winner,
                                            std::unordered_map<int,int>& intersection_winner,
                                            int recovery_bias)
{
    std::unordered_map<int, std::vector<int>> by_target;
    by_target.reserve(intents.size() * 2 + 1);
    for (int a = 0; a < static_cast<int>(intents.size()); ++a) {
        if (!intents[a].wants_fw || !intents[a].valid || intents[a].delayed) continue;
        by_target[intents[a].target].push_back(a);
    }
    auto better = [&](int lhs, int rhs) {
        if (lhs < 0) return false;
        if (rhs < 0) return true;
        const bool lm = intents[lhs].mid_action, rm = intents[rhs].mid_action;
        if (lm != rm) return lm;
        const bool lr = (lhs % 2 == (recovery_bias > 0 ? 0 : 1));
        const bool rr = (rhs % 2 == (recovery_bias > 0 ? 0 : 1));
        if (lr != rr) return lr;
        const int lc = lhs < static_cast<int>(states.size()) ? states[lhs].counter.count : 0;
        const int rc = rhs < static_cast<int>(states.size()) ? states[rhs].counter.count : 0;
        if (lc != rc) return lc > rc;
        return lhs < rhs;
    };
    for (auto& kv : by_target) {
        int best = -1;
        for (int a : kv.second) if (best < 0 || better(a, best)) best = a;
        if (best >= 0) target_winner[kv.first] = best;
        if (is_intersection_metered(ctx, env, kv.first) && best >= 0) intersection_winner[kv.first] = best;
    }
}

void preassign_token_directions(ExecutorState& st,
                                const std::shared_ptr<SotaContext>& ctx,
                                const SharedEnvironment* env,
                                const std::vector<AgentIntent>& intents,
                                const std::unordered_map<int,int>& token_occupancy,
                                std::unordered_map<int,int>& token_direction)
{
    std::unordered_map<int, std::pair<int,int>> demand;
    demand.reserve(intents.size());
    for (const AgentIntent& in : intents) {
        if (!in.wants_fw || in.token_key == kNoToken || !in.valid || in.delayed) continue;
        auto& d = demand[in.token_key];
        if (in.token_direction >= 0) ++d.first;
        else ++d.second;
    }
    for (const auto& kv : demand) {
        const int key = kv.first;
        const int pos = kv.second.first;
        const int neg = kv.second.second;
        CorridorTokenState& token = st.corridor_tokens[key];
        const int occupied = token_occupancy.count(key) ? token_occupancy.at(key) : 0;
        if (occupied == 0) {
            const bool pos_starved = token.wait_positive >= kTokenStarvationTicks;
            const bool neg_starved = token.wait_negative >= kTokenStarvationTicks;
            if (pos_starved != neg_starved) token.direction = pos_starved ? 1 : -1;
            else if (token.force_direction != 0) token.direction = token.force_direction;
            else if (token.direction == 0) token.direction = (pos >= neg) ? 1 : -1;
            else if ((token.direction > 0 && pos == 0 && neg > 0) || (token.direction < 0 && neg == 0 && pos > 0)) token.direction = -token.direction;
        }
        token_direction[key] = token.direction;
    }
    for (auto& kv : st.corridor_tokens) {
        const int key = kv.first;
        if (demand.find(key) == demand.end() && (!token_occupancy.count(key) || token_occupancy.at(key) == 0)) kv.second.direction = 0;
    }
    (void)ctx;
    (void)env;
}

void update_token_waits_and_metrics(ExecutorState& st,
                                    SotaTelemetry& telemetry,
                                    const std::vector<AgentIntent>& intents,
                                    const std::vector<ExecutionCommand>& commands,
                                    const std::unordered_map<int,int>& token_occupancy,
                                    int now)
{
    std::unordered_map<int, int> max_wait_by_token;
    for (int a = 0; a < static_cast<int>(intents.size()) && a < static_cast<int>(commands.size()); ++a) {
        const AgentIntent& in = intents[a];
        if (!in.wants_fw || in.token_key == kNoToken) continue;
        CorridorTokenState& token = st.corridor_tokens[in.token_key];
        if (commands[a] == ExecutionCommand::GO) {
            token.last_grant_timestep = now;
            if (in.token_direction >= 0) token.wait_positive = 0;
            else token.wait_negative = 0;
        } else {
            int& wait = in.token_direction >= 0 ? token.wait_positive : token.wait_negative;
            ++wait;
            max_wait_by_token[in.token_key] = std::max(max_wait_by_token[in.token_key], wait);
        }
    }
    for (auto& kv : st.corridor_tokens) {
        if ((!token_occupancy.count(kv.first) || token_occupancy.at(kv.first) == 0) && kv.second.wait_positive == 0 && kv.second.wait_negative == 0) kv.second.direction = 0;
    }
    for (const auto& kv : max_wait_by_token) telemetry.record_token_wait(kv.first, kv.second);
}

} // namespace

bool SotaExecutor::initialize(int preprocess_time_limit, SharedEnvironment* env) noexcept
{
    try {
        if (env_flag_enabled("LORR_SOTA_EXECUTOR_DISABLE")) return false;
        auto c = SotaContext::for_environment(env);
        ScopedTimer timer(c.get(), SotaComponent::Preprocess);
        if (!c->initialize(env, preprocess_time_limit)) return false;
        ExecutorState& st = state_for(env);
        ensure_state_shape(st, env);
        st.window_size = env ? std::max(1, env->min_planner_communication_time / std::max(1, env->action_time * std::max(1, env->max_counter)) + 1) : 4;
        st.window_size = std::min(st.window_size + 2, kMaxQueuedPlanActions);
        st.initialized = true;
        st.last_timestep = env ? env->system_timestep : -1;
        return true;
    } catch (...) { return false; }
}

bool SotaExecutor::process_new_plan(int sync_time_limit,
                                    Plan& plan,
                                    std::vector<std::vector<Action>>& staged_actions,
                                    std::vector<State>& predicted_states,
                                    SharedEnvironment* env) noexcept
{
    try {
        if (env_flag_enabled("LORR_SOTA_EXECUTOR_DISABLE")) return false;
        auto c = SotaContext::for_environment(env);
        if (!c || !c->ready() || !env || env->num_of_agents < 0) return false;
        ScopedTimer timer(c.get(), SotaComponent::ProcessNewPlan);
        c->update_dynamic_state(env);
        ExecutorState& st = state_for(env);
        ensure_state_shape(st, env);
        if (!st.initialized) {
            st.initialized = true;
            st.window_size = std::max(1, env->min_planner_communication_time / std::max(1, env->action_time * std::max(1, env->max_counter)) + 1);
        }
        const int n = std::max(0, env->num_of_agents);
        const Deadline deadline = make_deadline(sync_time_limit);
        const long long stale_before = st.stale_plan_events;
        std::vector<size_t> original_lengths(n, 0);
        for (int a = 0; a < n && a < static_cast<int>(staged_actions.size()); ++a) original_lengths[a] = staged_actions[a].size();
        sanitize_staged_actions(st, c, env, staged_actions);
        std::vector<unsigned char> append_allowed(n, 0);
        for (int a = 0; a < n; ++a) {
            append_allowed[a] = (a < static_cast<int>(staged_actions.size()) && staged_actions[a].size() == original_lengths[a]) ? 1 : 0;
        }
        append_plan_window(st, env, plan, staged_actions, deadline, append_allowed);
        sanitize_staged_actions(st, c, env, staged_actions);
        rebuild_cell_queues(st, c, env, staged_actions);
        predicted_states = predict_macro_states(c, env, staged_actions, st.window_size);
        st.predicted_states = predicted_states;
        const long long stale_delta = st.stale_plan_events - stale_before;
        st.last_summary.stale_plan_trims = static_cast<int>(std::min<long long>(stale_delta, std::numeric_limits<int>::max()));
        if (stale_delta > 0) c->telemetry().record_stale_plan_events(stale_delta);
        c->telemetry().record_empty_staged_actions(env);
        return static_cast<int>(predicted_states.size()) == env->num_of_agents;
    } catch (...) { return false; }
}

bool SotaExecutor::next_command(int exec_time_limit,
                                std::vector<ExecutionCommand>& agent_command,
                                SharedEnvironment* env) noexcept
{
    try {
        if (env_flag_enabled("LORR_SOTA_EXECUTOR_DISABLE")) return false;
        auto c = SotaContext::for_environment(env);
        if (!c || !c->ready() || !env || env->num_of_agents < 0) return false;
        c->update_dynamic_state(env);
        ExecutorState& st = state_for(env);
        ensure_state_shape(st, env);
        const int n = env->num_of_agents;
        agent_command.assign(n, ExecutionCommand::STOP);
        st.last_summary = ExecutorRunSummary();
        st.last_summary.agents = n;
        const Deadline deadline = make_deadline(exec_time_limit);
        if (deadline.expired()) {
            st.last_summary.hit_time_guard = true;
            c->telemetry().record_timeout();
            return true;
        }
        const auto& states_ref = !env->system_states.empty() ? env->system_states : env->curr_states;
        std::vector<State> states = states_ref;
        if (static_cast<int>(states.size()) != n) states.resize(n);
        update_delay_observer(st, env);
        update_progress_and_queues(st, env);
        if (st.global_stagnation > kStagnationThreshold) {
            st.recovery_bias = -st.recovery_bias;
            for (auto& kv : st.corridor_tokens) kv.second.force_direction = st.recovery_bias;
        }
        std::unordered_map<int,int> current_owner;
        current_owner.reserve(n * 2 + 1);
        std::unordered_map<int,int> token_occupancy;
        token_occupancy.reserve(n * 2 + 1);
        for (int a = 0; a < n; ++a) {
            if (!passable(c, env, states[a].location)) continue;
            if (current_owner.find(states[a].location) == current_owner.end()) current_owner[states[a].location] = a;
            const int key = location_token_key(c, env, states[a].location);
            if (key != kNoToken) ++token_occupancy[key];
        }
        std::vector<AgentIntent> intents(n);
        for (int a = 0; a < n; ++a) {
            if ((a & 255) == 0 && deadline.expired()) {
                st.last_summary.hit_time_guard = true;
                c->telemetry().record_timeout();
                break;
            }
            AgentIntent& in = intents[a];
            in.source = states[a].location;
            in.mid_action = is_mid_action(states[a]);
            in.delayed = states[a].delay.inDelay;
            const auto& staged = a < static_cast<int>(env->staged_actions.size()) ? env->staged_actions[a] : std::vector<Action>();
            in.action = normalized_front_action(staged, states[a]);
            in.has_action = is_progress_action(in.action) && (!staged.empty() || in.mid_action);
            in.wants_fw = in.action == Action::FW;
            in.wants_progress = is_progress_action(in.action);
            in.target = in.source;
            if (in.action == Action::FW) in.target = forward_target(env, in.source, states[a].orientation);
            in.valid = in.has_action && !in.delayed;
            if (in.wants_fw && !passable(c, env, in.target)) in.valid = false;
            if (in.wants_fw) {
                in.token_key = token_key_for_edge(c, env, in.source, in.target);
                in.token_direction = direction_sign(env, in.source, in.target);
            }
            if (in.delayed) ++st.last_summary.delayed_forced_stops;
        }
        std::unordered_map<int,int> token_direction;
        token_direction.reserve(token_occupancy.size() * 2 + 1);
        preassign_token_directions(st, c, env, intents, token_occupancy, token_direction);
        std::unordered_map<int,int> target_winner;
        std::unordered_map<int,int> intersection_winner;
        choose_target_and_intersection_winners(c, env, states, intents, target_winner, intersection_winner, st.recovery_bias);
        ResolveContext rc{st, c, env, &states, &intents, &current_owner, &target_winner, &token_occupancy, &token_direction, &intersection_winner, std::vector<int>(n, 0), std::vector<unsigned char>(n, 0), std::vector<unsigned char>(n, 0), {}, deadline};
        for (int a = 0; a < n; ++a) {
            if ((a & 255) == 0 && deadline.expired()) {
                st.last_summary.hit_time_guard = true;
                c->telemetry().record_timeout();
                break;
            }
            const bool go = can_go_recursive(a, rc);
            agent_command[a] = go ? ExecutionCommand::GO : ExecutionCommand::STOP;
        }
        apply_local_motion_safety_filter(env, states, intents, agent_command);
        cleanup_stopped_dependencies(current_owner, intents, agent_command);
        int max_queue = 0;
        for (const auto& kv : st.cell_queues) max_queue = std::max(max_queue, static_cast<int>(kv.second.size()));
        for (const auto& kv : token_occupancy) c->telemetry().record_bottleneck_queue(kv.first, kv.second);
        update_token_waits_and_metrics(st, c->telemetry(), intents, agent_command, token_occupancy, env->system_timestep);
        for (int a = 0; a < n; ++a) {
            if (agent_command[a] == ExecutionCommand::GO) {
                ++st.last_summary.go_commands;
                if (intents[a].mid_action) ++st.last_summary.mid_action_go;
            } else {
                ++st.last_summary.stop_commands;
                if (intents[a].mid_action) ++st.last_summary.mid_action_stop;
            }
            if (agent_command[a] == ExecutionCommand::STOP && intents[a].token_key != kNoToken && intents[a].wants_fw) ++st.last_summary.corridor_token_waits;
        }
        st.last_summary.max_queue_length = max_queue;
        st.executor_cycles++;
        st.last_timestep = env->system_timestep;
        c->telemetry().flush_if_enabled();
        return true;
    } catch (...) { return false; }
}

void SotaExecutor::observe_processed_plan(const std::vector<State>&, SharedEnvironment* env) noexcept
{
    try {
        auto c = SotaContext::for_environment(env);
        if (c && c->ready()) {
            c->telemetry().record_empty_staged_actions(env);
            c->telemetry().flush_if_enabled();
        }
    } catch (...) {}
}

void SotaExecutor::observe_commands(const std::vector<ExecutionCommand>& agent_command, SharedEnvironment* env) noexcept
{
    try {
        auto c = SotaContext::for_environment(env);
        if (c && c->ready()) {
            c->telemetry().record_stop_commands(env, agent_command);
            c->telemetry().flush_if_enabled();
        }
    } catch (...) {}
}

ExecutorRunSummary SotaExecutor::last_run_summary(SharedEnvironment* env) const noexcept
{
    try {
        const ExecutorState* st = const_state_for(env);
        return st ? st->last_summary : ExecutorRunSummary();
    } catch (...) { return ExecutorRunSummary(); }
}

} // namespace sota
