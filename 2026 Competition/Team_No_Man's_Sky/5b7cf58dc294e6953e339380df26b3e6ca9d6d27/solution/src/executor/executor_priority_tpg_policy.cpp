#include "executor_priority_tpg_policy.hpp"

#include <bridge/shared_env_bridge.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/position.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <numeric>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <vector>


// PRIORITY_TPG executor policy — PIBT-style на executor-стадии.
//
// Реализация описанного алгоритма из executor_priority_tpg_policy.hpp:
// каждый next_command(tick) пере-собирает таблицу резерваций с нуля,
// сортирует агентов по приоритету и greedy раздаёт GO/STOP. То же —
// в process_new_plan для window_size sub-tick'ов (даёт корректные
// predicted_states + trim staged_actions для следующего planning round'а).

namespace straple {
namespace priority_tpg_executor {

namespace {

constexpr uint64_t kGoldenRatioHash = 0x9E3779B97F4A7C15ULL;

// =====================================================================
// Verbose human-readable trace (LORR_VERBOSE_TRACE=path).
//
// Пишет в файл per-round и per-tick события в человеко-читаемом виде.
// Цель — на маленьких сценариях (simple-1/3/6, до 20 агентов) видеть
// глазами что planner получил, что вернул, что executor стейджит и какие
// GO/STOP решения. На больших сценариях per-agent log генерирует слишком
// много данных, поэтому per-agent логирование подавляется при N > cap
// (cap из LORR_VERBOSE_TRACE_AGENT_CAP, default 30) — оставляются только
// агрегаты round'а и тика.
//
// Default OFF — все verbose_log_* становятся no-op.
// =====================================================================
struct VerboseTrace {
    std::FILE *file = nullptr;
    bool enabled = false;
    int agent_cap = 30;

    static VerboseTrace &instance() {
        static VerboseTrace t;
        static bool inited = false;
        if (!inited) {
            inited = true;
            const char *p = std::getenv("LORR_VERBOSE_TRACE");
            if (p != nullptr && p[0] != '\0') {
                t.file = std::fopen(p, "w");
                t.enabled = (t.file != nullptr);
                if (t.file != nullptr) {
                    std::setvbuf(t.file, nullptr, _IOLBF, 0);
                }
            }
            const char *cap_env = std::getenv("LORR_VERBOSE_TRACE_AGENT_CAP");
            if (cap_env != nullptr && cap_env[0] != '\0') {
                try { t.agent_cap = std::max(1, std::stoi(cap_env)); }
                catch (...) {}
            }
        }
        return t;
    }
};

[[nodiscard]] inline bool verbose_enabled() {
    return VerboseTrace::instance().enabled;
}

inline std::FILE *verbose_file() {
    return VerboseTrace::instance().file;
}

[[nodiscard]] inline bool verbose_per_agent_enabled(int n) {
    return verbose_enabled() && n <= VerboseTrace::instance().agent_cap;
}

inline const char *action_name(Action a) {
    switch (a) {
        case Action::FW:  return "F";
        case Action::CR:  return "R";
        case Action::CCR: return "L";
        case Action::W:   return "W";
        case Action::NA:  return "_";
        default:          return "?";
    }
}

// Trim mode for staged_actions в конце process_new_plan.
// Default 0 — текущее поведение, trim до action_index (что MCP отыграл).
// 1 — conservative keep: при action_index==0 сохранять prev_staged_size.
// 2 — aggressive keep: max(action_index, prev_staged_size).
// 3 — no-trim: оставить ВСЁ что было после append (= prev + new plan).
//
// Эксперимент 2026-05-10: 1 регрессирует -48% на 8 картах (см.
// executor/improve.md §«Сессия 2026-05-10 — keep_prev_staged эксперимент»).
[[nodiscard]] int trim_mode() {
    static const int cached = []() {
        const char *p = std::getenv("LORR_EXECUTOR_TRIM_MODE");
        if (p == nullptr || p[0] == '\0') {
            // legacy env flag — превращает trim_mode=1.
            const char *legacy = std::getenv("LORR_EXECUTOR_KEEP_PREV_STAGED");
            if (legacy != nullptr && legacy[0] != '\0' &&
                    !(legacy[0] == '0' && legacy[1] == '\0') &&
                    legacy[0] != 'f' && legacy[0] != 'F' &&
                    legacy[0] != 'n' && legacy[0] != 'N') {
                return 1;
            }
            return 0;
        }
        try { return std::stoi(p); }
        catch (...) { return 0; }
    }();
    return cached;
}

[[nodiscard]] bool keep_prev_staged_enabled() {
    return trim_mode() != 0;
}

// LORR_EXECUTOR_PER_AGENT_WINDOW — для агентов у которых в прошлом раунде
// predicted_state не совпал с реальным system_state (т.е. predicted был
// "впереди реальности") capping staged_actions size до 1. Идея: planner
// строил план для predicted-state, который не совпадает с real → доверяем
// только первому action и просим перепланировку в следующем раунде.
// Для совпавших агентов используется полный window_size.
//
// Default OFF.
[[nodiscard]] bool per_agent_window_enabled() {
    static const bool cached = []() {
        const char *p = std::getenv("LORR_EXECUTOR_PER_AGENT_WINDOW");
        if (p == nullptr || p[0] == '\0') return false;
        if (p[0] == '0' && p[1] == '\0') return false;
        if (p[0] == 'f' || p[0] == 'F' || p[0] == 'n' || p[0] == 'N') return false;
        return true;
    }();
    return cached;
}

// LORR_EXECUTOR_PREDICT_AS_SYSTEM — overriding predicted_states to equal
// env->system_states (с обнулёнными counter/current_action/delay). Идея:
// planner вместо predicted_t = system_t + MCP_advances видит system_t — то
// есть планирует от РЕАЛЬНОЙ позиции, не от спекулятивно-продвинутой.
// Снимает «predicted ahead of real by ~window_size actions» mismatch,
// но даёт planner'у меньше lookahead.
//
// Default OFF. Эксперимент 1C-simplified.
[[nodiscard]] bool predict_as_system_enabled() {
    static const bool cached = []() {
        const char *p = std::getenv("LORR_EXECUTOR_PREDICT_AS_SYSTEM");
        if (p == nullptr || p[0] == '\0') return false;
        if (p[0] == '0' && p[1] == '\0') return false;
        if (p[0] == 'f' || p[0] == 'F' || p[0] == 'n' || p[0] == 'N') return false;
        return true;
    }();
    return cached;
}

// LORR_EXECUTOR_MCP_SWEEP_CHECK — после каждого MCP subtick прогонять
// predict_resolve (sweep-collision check как в ActionModel) и откатывать
// агентов чей requested motion был бы downgrade'нут до W. Делает predicted
// более «честным» — учитывает cross-traffic L-shape, in-flight pause и др.
// классы коллизий, которые cell-only MCP пропускает. Cost: O(N × bins) per
// subtick (значительно дороже стандартного MCP).
//
// Default OFF. Эксперимент 2026-05-10 (1B в executor/improve.md).
[[nodiscard]] bool mcp_sweep_check_enabled() {
    static const bool cached = []() {
        const char *p = std::getenv("LORR_EXECUTOR_MCP_SWEEP_CHECK");
        if (p == nullptr || p[0] == '\0') return false;
        if (p[0] == '0' && p[1] == '\0') return false;
        if (p[0] == 'f' || p[0] == 'F' || p[0] == 'n' || p[0] == 'N') return false;
        return true;
    }();
    return cached;
}

[[nodiscard]] int manhattan_dist(int loc_a, int loc_b, int cols) {
    if (cols <= 0) {
        return std::abs(loc_a - loc_b);
    }
    const int row_a = loc_a / cols;
    const int col_a = loc_a % cols;
    const int row_b = loc_b / cols;
    const int col_b = loc_b % cols;
    return std::abs(row_a - row_b) + std::abs(col_a - col_b);
}

// Distance from curr_loc (with orientation 0 для стабильного source_node)
// до goal_loc. Если use_hm — через HeuristicMatrix (учитывает obstacles).
// Иначе — Manhattan.
//
// HM гарантированно построен к моменту любого вызова distance_to_goal:
// initialize_policy() зовёт straple::init_from_shared_env() в начале
// (E-track bootstrap), на P/Combined он уже построен через
// MAPFPlanner::initialize. То есть guard'а не нужно.
[[nodiscard]] int distance_to_goal(int curr_loc, int goal_loc, int cols, bool use_hm) {
    if (!use_hm) {
        return manhattan_dist(curr_loc, goal_loc, cols);
    }
    const Position pos(static_cast<uint32_t>(curr_loc), 0);
    const uint32_t source_node = get_graph().get_node(pos);
    const uint32_t dist = get_hm().get(source_node, static_cast<uint32_t>(goal_loc));
    return static_cast<int>(std::min<uint32_t>(dist, std::numeric_limits<int>::max() / 4));
}

// Compute priority array. Higher priority value = process earlier. Используется
// и для process_new_plan (mcp simulation), и для next_command (физический tick).
// staged_size_provider — функция, которая возвращает оставшийся размер
// staged_actions для агента (в process_new_plan это `staged_actions[i].size() -
// action_index[i]`, в next_command — просто `env->staged_actions[i].size()`).
// curr_loc_provider — текущая location агента (system_state в next_command,
// текущий в симуляции в process_new_plan).
template <typename StagedSize, typename CurrLoc, typename CurrOri, typename FrontAct>
void compute_priorities(const SharedEnvironment *env,
        const std::vector<int> &blocked,
        const config::PriorityTpgConfig &cfg,
        StagedSize staged_size,
        CurrLoc curr_loc_fn,
        CurrOri curr_ori_fn,
        FrontAct front_act_fn,
        std::vector<int64_t> &priorities) {
    const int n = env->num_of_agents;
    priorities.assign(n, 0);
    const auto moves = straple::exec::orientation_moves(env);
    const int map_size = static_cast<int>(env->map.size());

    // Для chain_bonus нужен loc → agent_id reverse lookup. Скипаем если
    // bonus = 0.
    std::vector<int> loc_to_agent;
    if (cfg.chain_bonus > 0) {
        loc_to_agent.assign(map_size, -1);
        for (int i = 0; i < n; i++) {
            const int loc = curr_loc_fn(i);
            if (loc >= 0 && loc < map_size && loc_to_agent[loc] == -1) {
                loc_to_agent[loc] = i;
            }
        }
    }

    for (int i = 0; i < n; i++) {
        const int curr_loc = curr_loc_fn(i);
        int dist = std::numeric_limits<int>::max() / 4;
        if (i < static_cast<int>(env->goal_locations.size()) &&
                !env->goal_locations[i].empty()) {
            const int goal_loc = env->goal_locations[i].front().first;
            dist = distance_to_goal(curr_loc, goal_loc, env->cols, cfg.use_hm_distance);
        }
        const int staged_left = staged_size(i);
        const int blocked_count = (i < static_cast<int>(blocked.size())) ? blocked[i] : 0;
        const bool in_delay = env->system_states[i].delay.inDelay > 0;

        int64_t p = 0;
        p -= static_cast<int64_t>(cfg.dist_weight) * dist;
        p -= static_cast<int64_t>(cfg.staged_weight) * staged_left;
        p += static_cast<int64_t>(cfg.age_weight) * blocked_count;
        if (in_delay) {
            p -= static_cast<int64_t>(cfg.delay_weight);
        }
        // Chain bonus: если i хочет FW и впереди него агент-лидер с тем
        // же orientation и FW staged → cooperative chain. Повышаем
        // priority(i), чтобы он пошёл сразу за лидером (когда лидер
        // освободит cell в multi-pass fixpoint).
        if (cfg.chain_bonus > 0 && front_act_fn(i) == Action::FW) {
            const int curr_ori = curr_ori_fn(i);
            if (curr_ori >= 0 && curr_ori < 4) {
                const int next_loc = curr_loc + moves[curr_ori];
                if (next_loc >= 0 && next_loc < map_size) {
                    const int leader = loc_to_agent[next_loc];
                    if (leader >= 0 && leader != i &&
                            curr_ori_fn(leader) == curr_ori &&
                            front_act_fn(leader) == Action::FW) {
                        p += static_cast<int64_t>(cfg.chain_bonus);
                    }
                }
            }
        }
        priorities[i] = p;
    }
}

// Encode directed edge (from, to) для taken_edge unordered_set. 2 location'а
// влезают в 64 bits (location ≤ rows*cols, обычно < 4M).
[[nodiscard]] inline uint64_t edge_key(int from_loc, int to_loc) {
    return (static_cast<uint64_t>(static_cast<uint32_t>(from_loc)) << 32) |
            static_cast<uint64_t>(static_cast<uint32_t>(to_loc));
}

// =====================================================================
// Predictive collision resolve.
//
// Цель: до отдачи GO/STOP в next_command прогнать на копии состояний те же
// проверки, что делает src/ActionModel.cpp::step (BoxMotion sweep collision
// + recursive dependency resolution), и для агентов, у которых ActionModel
// downgrade'нул бы F→W, сразу выдать STOP. Тогда симулятор получит уже
// согласованные actions и `numPlannerErrors == 0` by construction.
//
// Логика 1-в-1 повторяет приватные внутренности ActionModel — там она в
// anonymous namespace и не экспортируется, поэтому переписана локально.
// _agent_size фиксирован = 1.0 (соответствует agentSize в example_problems).
// =====================================================================

constexpr float kPredictAgentSize = 1.0f;

struct PredictBoxMotion {
    float x0, y0, x1, y1, size;
};

struct PredictRect {
    float min_x, min_y, max_x, max_y;
};

[[nodiscard]] inline PredictRect make_swept_rect(const PredictBoxMotion &m) {
    PredictRect r;
    r.min_x = std::min(m.x0, m.x1);
    r.min_y = std::min(m.y0, m.y1);
    r.max_x = std::max(m.x0, m.x1) + m.size;
    r.max_y = std::max(m.y0, m.y1) + m.size;
    return r;
}

[[nodiscard]] inline bool rects_overlap(const PredictRect &a, const PredictRect &b) {
    return (a.min_x < b.max_x && a.max_x > b.min_x &&
            a.min_y < b.max_y && a.max_y > b.min_y);
}

[[nodiscard]] inline bool motion_swept_bounds_valid(
        const PredictBoxMotion &m, int rows, int cols) {
    const PredictRect r = make_swept_rect(m);
    return r.min_x >= 0.0f && r.min_y >= 0.0f &&
            r.max_x <= static_cast<float>(cols) &&
            r.max_y <= static_cast<float>(rows);
}

[[nodiscard]] inline bool intersect_open_linear_interval(
        float d0, float dv, float lower, float upper, float &out_t0, float &out_t1) {
    const float eps = 1e-6f;
    if (dv > -eps && dv < eps) {
        if (d0 > lower + eps && d0 < upper - eps) {
            out_t0 = 0.0f;
            out_t1 = 1.0f;
            return true;
        }
        return false;
    }
    float t0 = (lower - d0) / dv;
    float t1 = (upper - d0) / dv;
    if (t0 > t1) {
        std::swap(t0, t1);
    }
    const float teps = eps / std::fabs(dv);
    t0 += teps;
    t1 -= teps;
    out_t0 = std::max(0.0f, t0);
    out_t1 = std::min(1.0f, t1);
    return out_t0 <= out_t1;
}

[[nodiscard]] inline bool moving_boxes_collide(
        const PredictBoxMotion &a, const PredictBoxMotion &b) {
    const PredictRect ra = make_swept_rect(a);
    const PredictRect rb = make_swept_rect(b);
    if (!rects_overlap(ra, rb)) {
        return false;
    }
    const float d0x = a.x0 - b.x0;
    const float d0y = a.y0 - b.y0;
    const float dvx = (a.x1 - a.x0) - (b.x1 - b.x0);
    const float dvy = (a.y1 - a.y0) - (b.y1 - b.y0);
    float tx0 = 0.0f, tx1 = 1.0f, ty0 = 0.0f, ty1 = 1.0f;
    if (!intersect_open_linear_interval(d0x, dvx, -a.size, b.size, tx0, tx1)) {
        return false;
    }
    if (!intersect_open_linear_interval(d0y, dvy, -a.size, b.size, ty0, ty1)) {
        return false;
    }
    return std::max(tx0, ty0) <= std::min(tx1, ty1);
}

[[nodiscard]] inline bool motion_hits_hard_obstacle(
        const PredictBoxMotion &motion,
        const std::vector<int> &env_map, int rows, int cols) {
    const PredictRect sweep = make_swept_rect(motion);
    const int c0 = std::max(0, static_cast<int>(std::floor(sweep.min_x)));
    const int r0 = std::max(0, static_cast<int>(std::floor(sweep.min_y)));
    const int c1 = std::min(cols - 1, static_cast<int>(std::ceil(sweep.max_x) - 1));
    const int r1 = std::min(rows - 1, static_cast<int>(std::ceil(sweep.max_y) - 1));
    for (int r = r0; r <= r1; r++) {
        for (int c = c0; c <= c1; c++) {
            const int loc = r * cols + c;
            if (loc < 0 || static_cast<size_t>(loc) >= env_map.size()) {
                continue;
            }
            if (env_map[static_cast<size_t>(loc)] != 1) {
                continue;
            }
            PredictBoxMotion obstacle;
            obstacle.x0 = obstacle.x1 = static_cast<float>(c);
            obstacle.y0 = obstacle.y1 = static_cast<float>(r);
            obstacle.size = 1.0f;
            if (moving_boxes_collide(motion, obstacle)) {
                return true;
            }
        }
    }
    return false;
}

// Применяет действие к состоянию (как ActionModelWithRotate::result_state).
// Имитирует counter mechanic: F с count=0 → count=1, location stays;
// count == max → location moves, count → 0; W при count>0 + action=FW в prev
// → пауза (count, action preserved).
[[nodiscard]] inline State predict_result_state(
        const State &prev, Action action, const std::array<int, 4> &moves) {
    State next = prev;
    next.timestep = prev.timestep + 1;
    Action executed = action;
    if (prev.counter.count > 0 && prev.current_action != Action::NA) {
        if (action == Action::W) {
            return next;
        }
        executed = prev.current_action;
    }
    if (executed == Action::FW) {
        if (next.counter.tick()) {
            next.location = prev.location + moves[prev.orientation];
            next.current_action = Action::NA;
        } else {
            next.current_action = Action::FW;
        }
    } else if (executed == Action::CR) {
        if (next.counter.tick()) {
            next.orientation = (prev.orientation + 1) % 4;
            next.current_action = Action::NA;
        } else {
            next.current_action = Action::CR;
        }
    } else if (executed == Action::CCR) {
        if (next.counter.tick()) {
            int o = (prev.orientation - 1) % 4;
            if (o == -1) {
                o = 3;
            }
            next.orientation = o;
            next.current_action = Action::NA;
        } else {
            next.current_action = Action::CCR;
        }
    }
    return next;
}

// Real (continuous) position для коллизионного box'а. count/maxCount задаёт
// fractional offset вдоль orientation для in-flight FW; rotations and idle
// staty in-cell.
[[nodiscard]] inline std::pair<float, float> predict_real_location(
        const State &s, int cols) {
    const int row = s.location / cols;
    const int col = s.location % cols;
    float x = static_cast<float>(col);
    float y = static_cast<float>(row);
    if (s.current_action == Action::FW && s.counter.maxCount > 0 && s.counter.count > 0) {
        const float frac = static_cast<float>(s.counter.count) /
                static_cast<float>(s.counter.maxCount);
        switch (s.orientation) {
            case 0: x += frac; break; // east
            case 1: y += frac; break; // south
            case 2: x -= frac; break; // west
            case 3: y -= frac; break; // north
            default: break;
        }
    }
    return {x, y};
}

enum PredictResolveStatus : char {
    PRS_UNSEEN = 0,
    PRS_VISITING = 1,
    PRS_DONE = 2
};

struct PredictCtx {
    int n;
    int rows;
    int cols;
    const std::vector<int> *env_map;
    const std::vector<State> *prev_states;
    const std::vector<Action> *requested_actions;
    const std::vector<PredictBoxMotion> *requested_motions;
    const std::vector<PredictBoxMotion> *wait_motions;
    const std::vector<char> *requested_valid;
    const std::vector<char> *wait_valid;
    const std::unordered_map<int, std::vector<int>> *current_bins;
    float neighbor_margin;
    std::vector<char> *status;
    std::vector<char> *has_decision;
    std::vector<char> *chose_requested;
    std::vector<PredictBoxMotion> *decided_motions;
};

void predict_collect_neighbors(int agent_id,
        const PredictBoxMotion &motion, PredictCtx &ctx,
        std::vector<int> &out, std::vector<int> &seen, int &seen_token) {
    out.clear();
    PredictRect expanded = make_swept_rect(motion);
    expanded.min_x -= ctx.neighbor_margin;
    expanded.min_y -= ctx.neighbor_margin;
    expanded.max_x += ctx.neighbor_margin;
    expanded.max_y += ctx.neighbor_margin;
    const int c0 = std::max(0, static_cast<int>(std::floor(expanded.min_x)));
    const int r0 = std::max(0, static_cast<int>(std::floor(expanded.min_y)));
    const int c1 = std::min(ctx.cols - 1,
            static_cast<int>(std::ceil(expanded.max_x) - 1));
    const int r1 = std::min(ctx.rows - 1,
            static_cast<int>(std::ceil(expanded.max_y) - 1));
    seen_token++;
    for (int r = r0; r <= r1; r++) {
        for (int c = c0; c <= c1; c++) {
            const int loc = r * ctx.cols + c;
            auto it = ctx.current_bins->find(loc);
            if (it == ctx.current_bins->end()) {
                continue;
            }
            for (int j : it->second) {
                if (j == agent_id) {
                    continue;
                }
                if (seen[j] == seen_token) {
                    continue;
                }
                seen[j] = seen_token;
                out.push_back(j);
            }
        }
    }
}

bool predict_resolve_recursive(int agent_id, PredictCtx &ctx,
        std::vector<int> &seen, int &seen_token);

bool predict_try_commit(int agent_id, bool use_requested, PredictCtx &ctx,
        std::vector<int> &neighbors, std::vector<int> &seen, int &seen_token) {
    const auto &validity = use_requested ? *ctx.requested_valid : *ctx.wait_valid;
    if (!validity[agent_id]) {
        return false;
    }
    const auto &motion_i = use_requested ? (*ctx.requested_motions)[agent_id]
                                         : (*ctx.wait_motions)[agent_id];
    predict_collect_neighbors(agent_id, motion_i, ctx, neighbors, seen, seen_token);
    for (int j : neighbors) {
        if ((*ctx.has_decision)[j]) {
            if (moving_boxes_collide(motion_i, (*ctx.decided_motions)[j])) {
                return false;
            }
            continue;
        }
        // directional dependency: i depends on j only if i's motion collides
        // with j staying in place (wait motion).
        if (!(use_requested && (*ctx.wait_valid)[j] &&
                moving_boxes_collide(motion_i, (*ctx.wait_motions)[j]))) {
            continue;
        }
        if ((*ctx.status)[j] == PRS_VISITING) {
            return false; // cycle — give up requested
        }
        predict_resolve_recursive(j, ctx, seen, seen_token);
        if (!(*ctx.has_decision)[j]) {
            return false;
        }
        if (moving_boxes_collide(motion_i, (*ctx.decided_motions)[j])) {
            return false;
        }
    }
    (*ctx.has_decision)[agent_id] = 1;
    (*ctx.chose_requested)[agent_id] = use_requested ? 1 : 0;
    (*ctx.decided_motions)[agent_id] = motion_i;
    return true;
}

bool predict_resolve_recursive(int agent_id, PredictCtx &ctx,
        std::vector<int> &seen, int &seen_token) {
    if ((*ctx.has_decision)[agent_id]) {
        return (*ctx.chose_requested)[agent_id] != 0;
    }
    if ((*ctx.status)[agent_id] == PRS_VISITING) {
        return false;
    }
    (*ctx.status)[agent_id] = PRS_VISITING;
    std::vector<int> neighbors;
    neighbors.reserve(16);
    bool moved = predict_try_commit(agent_id, true, ctx, neighbors, seen, seen_token);
    if (!moved) {
        (void)predict_try_commit(agent_id, false, ctx, neighbors, seen, seen_token);
    }
    if (!(*ctx.has_decision)[agent_id]) {
        // Fallback: standing-still fallback (wait motion is always valid).
        (*ctx.has_decision)[agent_id] = 1;
        (*ctx.chose_requested)[agent_id] = 0;
        (*ctx.decided_motions)[agent_id] = (*ctx.wait_motions)[agent_id];
    }
    (*ctx.status)[agent_id] = PRS_DONE;
    return (*ctx.chose_requested)[agent_id] != 0;
}

// Главная функция predictive resolve. Возвращает вектор `chose_requested`:
// chose_requested[i] = 1 если intended[i] был принят, 0 если ActionModel
// downgrade'нул его до W. Если intended[i] == W → chose_requested[i] = 0
// (но это не downgrade — просто wait был и остался wait).
//
// На вход принимает текущие system_states и предполагаемые действия
// (intended). Не модифицирует никакие глобальные структуры.
void predict_resolve(SharedEnvironment *env,
        const std::vector<State> &prev_states,
        const std::vector<Action> &intended_actions,
        std::vector<char> &out_chose_requested) {
    const int n = static_cast<int>(prev_states.size());
    const int rows = env->rows;
    const int cols = env->cols;
    const auto moves = straple::exec::orientation_moves(env);
    const float agent_size = kPredictAgentSize;

    out_chose_requested.assign(n, 0);
    if (n <= 0 || rows <= 0 || cols <= 0) {
        return;
    }

    std::vector<State> requested_states(n);
    std::vector<State> wait_states(n);
    std::vector<PredictBoxMotion> requested_motions(n);
    std::vector<PredictBoxMotion> wait_motions(n);
    std::vector<char> requested_valid(n, 1);
    std::vector<char> wait_valid(n, 1);

    for (int i = 0; i < n; i++) {
        requested_states[i] = predict_result_state(prev_states[i], intended_actions[i], moves);
        wait_states[i] = predict_result_state(prev_states[i], Action::W, moves);
        const auto pr = predict_real_location(prev_states[i], cols);
        const auto rr = predict_real_location(requested_states[i], cols);
        const auto wr = predict_real_location(wait_states[i], cols);
        requested_motions[i] = PredictBoxMotion{pr.first, pr.second, rr.first, rr.second, agent_size};
        wait_motions[i] = PredictBoxMotion{pr.first, pr.second, wr.first, wr.second, agent_size};

        if (requested_states[i].location < 0 ||
                requested_states[i].location >= rows * cols) {
            requested_valid[i] = 0;
        }
        if (wait_states[i].location < 0 ||
                wait_states[i].location >= rows * cols) {
            wait_valid[i] = 0;
        }
        if (requested_valid[i] &&
                (!motion_swept_bounds_valid(requested_motions[i], rows, cols) ||
                 motion_hits_hard_obstacle(requested_motions[i], env->map, rows, cols))) {
            requested_valid[i] = 0;
        }
        if (wait_valid[i] &&
                (!motion_swept_bounds_valid(wait_motions[i], rows, cols) ||
                 motion_hits_hard_obstacle(wait_motions[i], env->map, rows, cols))) {
            wait_valid[i] = 0;
        }
    }

    // Bin by current cell для neighbor lookup.
    std::unordered_map<int, std::vector<int>> current_bins;
    current_bins.reserve(static_cast<size_t>(n) * 4 + 1);
    for (int i = 0; i < n; i++) {
        const PredictBoxMotion cur{requested_motions[i].x0, requested_motions[i].y0,
                requested_motions[i].x0, requested_motions[i].y0, agent_size};
        const PredictRect r = make_swept_rect(cur);
        const int c0 = std::max(0, static_cast<int>(std::floor(r.min_x)));
        const int r0 = std::max(0, static_cast<int>(std::floor(r.min_y)));
        const int c1 = std::min(cols - 1, static_cast<int>(std::ceil(r.max_x) - 1));
        const int r1 = std::min(rows - 1, static_cast<int>(std::ceil(r.max_y) - 1));
        for (int rr = r0; rr <= r1; rr++) {
            for (int cc = c0; cc <= c1; cc++) {
                current_bins[rr * cols + cc].push_back(i);
            }
        }
    }

    std::vector<char> status(n, PRS_UNSEEN);
    std::vector<char> has_decision(n, 0);
    std::vector<char> chose_requested(n, 0);
    std::vector<PredictBoxMotion> decided_motions = wait_motions;

    PredictCtx ctx{n, rows, cols, &env->map, &prev_states, &intended_actions,
            &requested_motions, &wait_motions, &requested_valid, &wait_valid,
            &current_bins, 1.0f + agent_size,
            &status, &has_decision, &chose_requested, &decided_motions};

    std::vector<int> seen(n, -1);
    int seen_token = 0;
    for (int i = 0; i < n; i++) {
        predict_resolve_recursive(i, ctx, seen, seen_token);
    }

    for (int i = 0; i < n; i++) {
        out_chose_requested[i] = chose_requested[i];
    }
}

} // namespace


// External wrapper around anonymous predict_resolve — для использования
// из других executor'ов (MICRO_PLANNER финализатор).
void predict_resolve_external(
        SharedEnvironment *env,
        const std::vector<State> &prev_states,
        const std::vector<Action> &intended_actions,
        std::vector<char> &out_chose_requested) {
    predict_resolve(env, prev_states, intended_actions, out_chose_requested);
}


std::vector<int> &PriorityTpgExecutor::blocked_counters_state(int n) {
    if (static_cast<int>(blocked_counters_storage.size()) != n) {
        blocked_counters_storage.assign(n, 0);
    }
    return blocked_counters_storage;
}

void PriorityTpgExecutor::initialize(::Executor *host, int preprocess_time_limit) {
    ::Executor *executor = host;
    SharedEnvironment *env = executor->env;
    // window_size как у DEFAULT/SMART — нужен для process_new_plan mcp-симуляции.
    executor->window_size = env->min_planner_communication_time /
            (env->action_time * env->max_counter) + 1;
    if (executor->window_size < 1) {
        executor->window_size = 1;
    }
    executor->previous_locations.resize(env->num_of_agents, -1);
    // tpg тут не нужен (мы пере-собираем reservations каждый тик), но resize'им
    // ради совместимости с другими code-path'ами, которые могут читать
    // executor->tpg.size().
    executor->tpg.resize(env->map.size());

    // E-track HM bootstrap. На E-track src/MAPFPlanner.cpp /
    // src/TaskScheduler.cpp перезаписаны на stock и не вызывают наш
    // init_from_shared_env. Без bootstrap'а HM не построен — get_hm()
    // упадёт ASSERT 124. Здесь вызываем init_from_shared_env, который
    // строит graph + GG + HM в preprocess phase.
    //
    // На P/S/Combined-треках наш planner/scheduler уже вызвал
    // init_from_shared_env раньше — повторный вызов отсюда no-op
    // (idempotency guard внутри init_from_shared_env).
    if (env != nullptr && env->rows > 0 && env->cols > 0) {
        init_from_shared_env(env, preprocess_time_limit);
    }
}


std::vector<State> PriorityTpgExecutor::process_new_plan(
        ::Executor *host,
        int /*sync_time_limit*/,
        Plan &plan_struct,
        std::vector<std::vector<Action>> &staged_actions) {
    ::Executor *executor = host;
    SharedEnvironment *env = executor->env;
    ASSERT(static_cast<int>(env->system_states.size()) >= env->num_of_agents, 700,
            "priority_tpg::process_new_plan: system_states.size() < num_of_agents");
    ASSERT(static_cast<int>(staged_actions.size()) >= env->num_of_agents, 701,
            "priority_tpg::process_new_plan: staged_actions.size() < num_of_agents");
    ASSERT(static_cast<int>(plan_struct.actions.size()) >= env->num_of_agents, 702,
            "priority_tpg::process_new_plan: plan.size() < num_of_agents");

    if (executor->window_size <= 0) {
        executor->window_size = env->min_planner_communication_time /
                (env->action_time * env->max_counter) + 1;
        if (executor->window_size <= 0) {
            executor->window_size = 1;
        }
    }
    if (static_cast<int>(executor->predicted_states.size()) != env->num_of_agents) {
        executor->predicted_states = env->system_states;
    }
    if (static_cast<int>(executor->previous_locations.size()) < env->num_of_agents) {
        executor->previous_locations.resize(env->num_of_agents, -1);
    }
    for (int i = 0; i < env->num_of_agents; i++) {
        executor->previous_locations[i] = env->system_states[i].location;
    }

    const int n = env->num_of_agents;
    const auto &cfg = get_config().executor.priority_tpg;
    const auto moves = straple::exec::orientation_moves(env);
    const std::vector<std::vector<Action>> &plan = plan_struct.actions;
    if (plan.empty()) {
        return executor->predicted_states;
    }

    // ===== Verbose trace: planner-input snapshot =====
    if (verbose_enabled()) {
        LOG(EXEC, DEBUG,
                "\n========== process_new_plan ts=", env->system_timestep,
                " agents=", n, " window_size=", executor->window_size, " ==========");
        if (verbose_per_agent_enabled(n)) {
            LOG(EXEC, DEBUG, "[planner saw env->curr_states (= predicted from prev round)]:");
            for (int i = 0; i < n; i++) {
                const State &s = env->curr_states[i];
                LOG(EXEC, DEBUG, "  a", i, ": loc=", s.location, " ori=", s.orientation);
            }
            LOG(EXEC, DEBUG, "[real env->system_states]:");
            for (int i = 0; i < n; i++) {
                const State &s = env->system_states[i];
                LOG(EXEC, DEBUG, "  a", i, ": loc=", s.location, " ori=", s.orientation,
                        " cnt=", s.counter.count, "/", s.counter.maxCount,
                        " act=", action_name(s.current_action), " delay=", s.delay.inDelay);
            }
            LOG(EXEC, DEBUG, "[planner returned plan]:");
            for (int i = 0; i < n; i++) {
                std::ostringstream oss;
                oss << "  a" << i << ": [";
                for (size_t j = 0; j < plan[i].size(); j++) {
                    oss << (j > 0 ? "," : "") << action_name(plan[i][j]);
                }
                oss << "]";
                LOG(EXEC, DEBUG, oss.str());
            }
            LOG(EXEC, DEBUG, "[staged_actions BEFORE this round's append (leftover)]:");
            for (int i = 0; i < n; i++) {
                std::ostringstream oss;
                oss << "  a" << i << ": [";
                for (size_t j = 0; j < staged_actions[i].size(); j++) {
                    oss << (j > 0 ? "," : "") << action_name(staged_actions[i][j]);
                }
                oss << "]";
                LOG(EXEC, DEBUG, oss.str());
            }
        }
    }

    // Lazy HM: дозалить rows для текущих active targets из task_pool. Для
    // Precomputed/Manhattan kinds — no-op. Делаем перед mcp-симуляцией ниже,
    // чтобы compute_priorities видел свежий HM.
    if (cfg.use_hm_distance) {
        sync_hm_targets_from_shared_env(env);
    }

    // ============================================================
    // First pass: stage plan into staged_actions (как SMART:280-329).
    // Здесь мы НЕ строим tpg, потому что в next_command мы его не
    // используем — каждый physical tick будет per-tick rebuild.
    // ============================================================
    //
    // Сохраняем размер staged ДО append'а нового плана. Используется ниже
    // в trim-этапе и в per_agent_window cap.
    const bool keep_prev_staged = keep_prev_staged_enabled();
    std::vector<int> prev_staged_size(n, 0);
    for (int i = 0; i < n; i++) {
        prev_staged_size[i] = static_cast<int>(staged_actions[i].size());
    }
    for (int timestep = 0;
            timestep < static_cast<int>(plan[0].size()) && timestep < executor->window_size;
            timestep++) {
        for (int i = 0; i < n; i++) {
            const Action act = plan[i][timestep];
            if (act != Action::NA && act != Action::W) {
                staged_actions[i].push_back(act);
            }
        }
    }

    // Per-agent dynamic window cap (2B): для агентов где predicted ≠ real
    // в прошлом раунде, capping staged_actions[i].size() до prev_size+1
    // (чтобы взять только первое действие нового плана). Это ослабляет
    // "доверие" к плану от устаревшего predicted.
    if (per_agent_window_enabled()) {
        const int compared = std::min(static_cast<int>(env->curr_states.size()),
                static_cast<int>(env->system_states.size()));
        for (int i = 0; i < std::min(n, compared); i++) {
            const State &p = env->curr_states[i];
            const State &s = env->system_states[i];
            const bool pos_miss = (p.location != s.location ||
                    p.orientation != s.orientation);
            if (pos_miss) {
                const int cap = (i < static_cast<int>(prev_staged_size.size()) ? prev_staged_size[i] : 0) + 1;
                if (static_cast<int>(staged_actions[i].size()) > cap) {
                    staged_actions[i].resize(cap);
                }
            }
        }
    }

    // ============================================================
    // Second pass: window_size sub-tick'ов priority+greedy симуляции.
    //
    // На каждом sub-tick'е:
    //  - Считаем priority по env->system_states (initial) или curr_states
    //    (последующие subtick'и).
    //  - Sort по убыванию priority.
    //  - Iterate: для каждого агента — проверяем next FW в taken_cell /
    //    taken_edge. Если безопасно — applied (move + update reservations).
    //    Rotation/wait — applied всегда (don't move).
    //  - Trim staged_actions до отыгранных action_index.
    // ============================================================
    std::vector<int> action_index(n, 0);
    std::vector<State> curr_states = env->system_states;

    auto &blocked = blocked_counters_state(n);
    std::vector<int64_t> priorities;
    std::vector<int> order(n);

    const bool sweep_check = mcp_sweep_check_enabled();
    for (int t = 0; t < executor->window_size; t++) {
        // Snapshot before fixpoint — нужен для опционального rollback в
        // sweep-check ниже.
        std::vector<State> pre_subtick_states;
        std::vector<int> pre_subtick_action_index;
        if (sweep_check) {
            pre_subtick_states = curr_states;
            pre_subtick_action_index = action_index;
        }
        compute_priorities(
                env,
                blocked,
                cfg,
                [&](int i) {
                    return static_cast<int>(staged_actions[i].size()) - action_index[i];
                },
                [&](int i) { return curr_states[i].location; },
                [&](int i) { return curr_states[i].orientation; },
                [&](int i) -> Action {
                    if (action_index[i] >= static_cast<int>(staged_actions[i].size())) {
                        return Action::NA;
                    }
                    return staged_actions[i][action_index[i]];
                },
                priorities);

        std::iota(order.begin(), order.end(), 0);
        const uint64_t tick_seed = static_cast<uint64_t>(env->system_timestep) * kGoldenRatioHash + static_cast<uint64_t>(t);
        std::stable_sort(order.begin(), order.end(), [&](int lhs, int rhs) {
            if (priorities[lhs] != priorities[rhs]) {
                return priorities[lhs] > priorities[rhs];
            }
            if (cfg.random_tie_break) {
                const uint64_t hl = (static_cast<uint64_t>(lhs) * kGoldenRatioHash) ^ tick_seed;
                const uint64_t hr = (static_cast<uint64_t>(rhs) * kGoldenRatioHash) ^ tick_seed;
                return hl < hr;
            }
            return lhs < rhs;
        });

        // Стартовая инициализация резерваций — текущие позиции всех агентов.
        std::vector<int> taken_cell(executor->tpg.size(), -1);
        std::unordered_set<uint64_t> taken_edge;
        std::vector<char> committed_in_flight(n, 0);
        for (int i = 0; i < n; i++) {
            const int loc = curr_states[i].location;
            if (loc >= 0 && loc < static_cast<int>(taken_cell.size())) {
                if (taken_cell[loc] == -1) {
                    taken_cell[loc] = i;
                }
            }
        }
        // Counter mechanic: агент с counter ∈ (0, maxCount) внутри FW
        // primitive физически коммичен продолжить движение. Симулятор сам
        // двинет его, executor должен зарезервировать его next_loc, чтобы
        // другие агенты не пытались туда же. Эти reservations берутся
        // только из t=0 system_states; на subsequent subticks counter
        // обнуляется (мы сбрасываем counter/current_action в конце
        // process_new_plan), и in-flight инфы нет.
        if (t == 0) {
            for (int i = 0; i < n; i++) {
                const State &st = curr_states[i];
                if (st.counter.count <= 0 || st.counter.count >= st.counter.maxCount) {
                    continue;
                }
                if (st.current_action != Action::FW) {
                    continue;
                }
                if (st.orientation < 0 || st.orientation >= 4) {
                    continue;
                }
                const int next_loc = st.location + moves[st.orientation];
                if (next_loc < 0 || next_loc >= static_cast<int>(taken_cell.size())) {
                    continue;
                }
                taken_cell[next_loc] = i;
                taken_edge.insert(edge_key(st.location, next_loc));
                committed_in_flight[i] = 1;
            }
        }

        // Multi-pass fixpoint: после accept'ов в текущем iteration cells могут
        // освободиться → STOP'нутые ранее агенты получают retry. Continue
        // пока не сходимся (changed == false). Защита от livelock — лимит
        // на n iterations (worst case chain длины n).
        std::vector<char> done(n, 0);
        bool changed = true;
        int iter_guard = 0;
        const int max_passes = std::max(1, cfg.max_passes);
        while (changed && iter_guard < max_passes) {
            changed = false;
            iter_guard++;
            for (int i : order) {
                if (done[i]) {
                    continue;
                }
                if (committed_in_flight[i]) {
                    // In-flight FW primitive: cell уже зарезервирован, agent
                    // продолжит F. Применяем action_index++ если staged.front()=F.
                    if (action_index[i] < static_cast<int>(staged_actions[i].size()) &&
                            staged_actions[i][action_index[i]] == Action::FW &&
                            curr_states[i].orientation >= 0 &&
                            curr_states[i].orientation < 4) {
                        const int curr_loc = curr_states[i].location;
                        const int next_loc = curr_loc + moves[curr_states[i].orientation];
                        // Obstacle guard: planner и старый staged могут вести в
                        // стену (особенно когда staged стейлый из-за keep_prev).
                        // MCP без guard'а кладёт agent.location на obstacle →
                        // на след. planning round bridge::fill_robots_from_roll
                        // ассертит "agent cell is obstacle". Skip move if blocked.
                        const bool obstacle = next_loc >= 0 &&
                                next_loc < static_cast<int>(env->map.size()) &&
                                env->map[static_cast<size_t>(next_loc)] != 0;
                        if (next_loc >= 0 && next_loc < static_cast<int>(taken_cell.size())
                                && !obstacle) {
                            if (taken_cell[curr_loc] == i) {
                                taken_cell[curr_loc] = -1;
                            }
                            curr_states[i].location = next_loc;
                            action_index[i]++;
                        }
                    }
                    done[i] = 1;
                    changed = true;
                    continue;
                }
                if (action_index[i] >= static_cast<int>(staged_actions[i].size())) {
                    done[i] = 1;
                    continue;
                }
                const Action act = staged_actions[i][action_index[i]];
                const int curr_loc = curr_states[i].location;
                const int curr_ori = curr_states[i].orientation;

                if (act == Action::CR) {
                    curr_states[i].orientation = (curr_ori + 1) % 4;
                    action_index[i]++;
                    done[i] = 1;
                    changed = true;
                    continue;
                }
                if (act == Action::CCR) {
                    int new_ori = (curr_ori - 1) % 4;
                    if (new_ori == -1) {
                        new_ori = 3;
                    }
                    curr_states[i].orientation = new_ori;
                    action_index[i]++;
                    done[i] = 1;
                    changed = true;
                    continue;
                }
                // FW: проверяем cell + edge constraints.
                if (curr_ori < 0 || curr_ori >= 4) {
                    done[i] = 1;
                    continue;
                }
                const int next_loc = curr_loc + moves[curr_ori];
                if (next_loc < 0 || next_loc >= static_cast<int>(taken_cell.size())) {
                    done[i] = 1;
                    continue;
                }
                // Obstacle guard: см. блок 2026-05-07 в executor/improve.md.
                // Без него MCP может «отыграть» FW в стену (planner мог
                // вернуть невалидный F или старый staged стал стейл'ным после
                // keep_prev), curr_states.location окажется на obstacle и
                // на следующем planning round ассертится в bridge::
                // fill_robots_from_roll. done=1 (не retry) — obstacle никуда
                // не исчезнет в течение subticks.
                if (next_loc < static_cast<int>(env->map.size()) &&
                        env->map[static_cast<size_t>(next_loc)] != 0) {
                    done[i] = 1;
                    continue;
                }
                const bool cell_blocked = (taken_cell[next_loc] != -1 &&
                        taken_cell[next_loc] != i);
                const bool swap_blocked = cfg.enable_swap_check &&
                        taken_edge.count(edge_key(next_loc, curr_loc)) > 0;
                if (cell_blocked || swap_blocked) {
                    // Не помечаем done: на след. iteration cell может
                    // освободиться (если блокировщик уйдёт).
                    continue;
                }
                // Move accepted.
                if (taken_cell[curr_loc] == i) {
                    taken_cell[curr_loc] = -1;
                }
                taken_cell[next_loc] = i;
                taken_edge.insert(edge_key(curr_loc, next_loc));
                curr_states[i].location = next_loc;
                action_index[i]++;
                done[i] = 1;
                changed = true;
            }
        }

        // ===== Optional sweep-collision check (1B) =====
        // После cell-based fixpoint прогоняем predict_resolve (та же логика
        // что в next_command). Агентов чей requested motion downgrade'нул
        // бы ActionModel в W — откатываем (curr_states + action_index
        // возвращаются в pre-state). Committed_in_flight не откатываем —
        // симулятор их движет независимо от MCP.
        if (sweep_check) {
            std::vector<Action> intended(n, Action::W);
            for (int i = 0; i < n; i++) {
                if (action_index[i] > pre_subtick_action_index[i]) {
                    const int idx = action_index[i] - 1;
                    if (idx >= 0 && idx < static_cast<int>(staged_actions[i].size())) {
                        intended[i] = staged_actions[i][idx];
                    }
                }
            }
            std::vector<char> chose;
            predict_resolve(env, pre_subtick_states, intended, chose);
            for (int i = 0; i < n; i++) {
                if (intended[i] == Action::W) continue;
                if (committed_in_flight[i]) continue;
                if (!chose.empty() && !chose[i]) {
                    curr_states[i] = pre_subtick_states[i];
                    action_index[i] = pre_subtick_action_index[i];
                }
            }
        }
    }

    // Trim staged_actions согласно trim_mode():
    //   0 — default: resize до action_index (что MCP отыграл).
    //   1 — conservative: при action_index==0 сохранить prev_staged_size.
    //   2 — aggressive:   max(action_index, prev_staged_size).
    //   3 — no-trim:      оставить весь staged как есть (после append).
    // Все варианты валидны для validate_staged_actions_prefix:
    // staged ⊂ prev_staged + plan (мы добавили только plan'ные actions
    // в first pass).
    const int mode = trim_mode();
    for (int i = 0; i < n; i++) {
        int target = action_index[i];
        if (mode != 0 && i < static_cast<int>(prev_staged_size.size())) {
            switch (mode) {
                case 1:
                    if (action_index[i] == 0) target = prev_staged_size[i];
                    break;
                case 2:
                    target = std::max(target, prev_staged_size[i]);
                    break;
                case 3:
                    target = static_cast<int>(staged_actions[i].size());
                    break;
            }
        }
        if (target < static_cast<int>(staged_actions[i].size())) {
            staged_actions[i].resize(target);
        }
    }

    // Reset per-tick bookkeeping — same что у SMART:504-508 / DEFAULT:203-208.
    // Убираем "in-flight" движение чтобы планировщик следующего раунда видел
    // чистый predicted_state.
    for (int i = 0; i < n; i++) {
        straple::exec::clear_transient(curr_states[i]);
    }

    if (predict_as_system_enabled()) {
        // 1C: predicted = system (planner видит РЕАЛЬНЫЕ позиции, не
        // спекулятивно-продвинутые). Не влияет на staged_actions —
        // simulator всё равно их применяет к реальным позициям.
        curr_states = env->system_states;
        for (int i = 0; i < n; i++) {
            straple::exec::clear_transient(curr_states[i]);
        }
    }

    executor->predicted_states = std::move(curr_states);

    // ===== Verbose trace: process_new_plan result =====
    if (verbose_enabled()) {
        if (verbose_per_agent_enabled(n)) {
            LOG(EXEC, DEBUG, "[staged_actions AFTER trim]:");
            for (int i = 0; i < n; i++) {
                std::ostringstream oss;
                oss << "  a" << i << ": [";
                for (size_t j = 0; j < staged_actions[i].size(); j++) {
                    oss << (j > 0 ? "," : "") << action_name(staged_actions[i][j]);
                }
                oss << "]  action_index=" << action_index[i];
                if (keep_prev_staged && i < static_cast<int>(prev_staged_size.size())) {
                    oss << " prev_size=" << prev_staged_size[i];
                }
                LOG(EXEC, DEBUG, oss.str());
            }
            LOG(EXEC, DEBUG, "[predicted_states (going to env->curr_states for next planner round)]:");
            for (int i = 0; i < n; i++) {
                const State &s = executor->predicted_states[i];
                LOG(EXEC, DEBUG, "  a", i, ": loc=", s.location, " ori=", s.orientation);
            }
        } else {
            int empty = 0;
            int total_size = 0;
            int total_action_index = 0;
            for (int i = 0; i < n; i++) {
                if (staged_actions[i].empty()) empty++;
                total_size += static_cast<int>(staged_actions[i].size());
                total_action_index += action_index[i];
            }
            LOG(EXEC, DEBUG,
                    "[summary] staged_empty=", empty, " total_staged=", total_size,
                    " total_action_index=", total_action_index,
                    " avg_staged=", n > 0 ? (double)total_size / n : 0.0);
        }
    }

    return executor->predicted_states;
}


void PriorityTpgExecutor::next_command(
        ::Executor *host,
        int /*exec_time_limit*/,
        std::vector<ExecutionCommand> &agent_command) {
    ::Executor *executor = host;
    SharedEnvironment *env = executor->env;
    ASSERT(static_cast<int>(env->system_states.size()) >= env->num_of_agents, 710,
            "priority_tpg::next_command: system_states.size() < num_of_agents");
    ASSERT(static_cast<int>(agent_command.size()) >= env->num_of_agents, 711,
            "priority_tpg::next_command: agent_command.size() < num_of_agents");

    const int n = env->num_of_agents;
    const auto &cfg = get_config().executor.priority_tpg;
    const auto moves = straple::exec::orientation_moves(env);

    auto &blocked = blocked_counters_state(n);

    // Update blocked_counters по факту движения за прошлый тик.
    for (int i = 0; i < n; i++) {
        const int prev_loc = (i < static_cast<int>(executor->previous_locations.size()))
                ? executor->previous_locations[i]
                : -1;
        const int curr_loc = env->system_states[i].location;
        const bool moved = (prev_loc >= 0 && prev_loc != curr_loc);
        const bool has_fw_staged = i < static_cast<int>(env->staged_actions.size()) &&
                !env->staged_actions[i].empty() &&
                env->staged_actions[i].front() == Action::FW;
        if (has_fw_staged) {
            if (moved) {
                blocked[i] = 0;
            } else {
                if (blocked[i] < std::numeric_limits<int>::max() / 2) {
                    blocked[i]++;
                }
            }
        } else {
            blocked[i] = 0;
        }
    }
    if (static_cast<int>(executor->previous_locations.size()) < n) {
        executor->previous_locations.resize(n, -1);
    }
    for (int i = 0; i < n; i++) {
        executor->previous_locations[i] = env->system_states[i].location;
    }

    // Compute priorities + sort.
    std::vector<int64_t> priorities;
    compute_priorities(
            env,
            blocked,
            cfg,
            [&](int i) {
                if (i >= static_cast<int>(env->staged_actions.size())) {
                    return 0;
                }
                return static_cast<int>(env->staged_actions[i].size());
            },
            [&](int i) { return env->system_states[i].location; },
            [&](int i) { return env->system_states[i].orientation; },
            [&](int i) -> Action {
                if (i >= static_cast<int>(env->staged_actions.size()) ||
                        env->staged_actions[i].empty()) {
                    return Action::NA;
                }
                return env->staged_actions[i].front();
            },
            priorities);

    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](int lhs, int rhs) {
        if (priorities[lhs] != priorities[rhs]) {
            return priorities[lhs] > priorities[rhs];
        }
        return lhs < rhs;
    });

    // Per-tick cell-based reservation fixpoint (priority order). Здесь
    // распределяем GO/STOP по приоритету: high-priority агенты получают
    // право двигаться первыми, low-priority STOP'ятся при cell-conflict.
    // Это даёт нам priority-aware initial decision; затем predictive resolve
    // ниже верифицирует через ActionModel sweep collision и STOP'ает любые
    // оставшиеся коллизии (cross-traffic, in-flight pause edge cases).
    const int map_size = static_cast<int>(env->map.size());
    std::vector<int> taken_cell(map_size, -1);
    std::unordered_set<uint64_t> taken_edge;
    std::vector<char> committed_in_flight(n, 0);
    for (int i = 0; i < n; i++) {
        const int loc = env->system_states[i].location;
        if (loc >= 0 && loc < map_size && taken_cell[loc] == -1) {
            taken_cell[loc] = i;
        }
    }
    for (int i = 0; i < n; i++) {
        const State &st = env->system_states[i];
        if (st.counter.count <= 0 || st.counter.count >= st.counter.maxCount) {
            continue;
        }
        if (st.current_action != Action::FW) {
            continue;
        }
        if (st.orientation < 0 || st.orientation >= 4) {
            continue;
        }
        const int next_loc = st.location + moves[st.orientation];
        if (next_loc < 0 || next_loc >= map_size) {
            continue;
        }
        taken_cell[next_loc] = i;
        taken_edge.insert(edge_key(st.location, next_loc));
        committed_in_flight[i] = 1;
    }

    for (int i = 0; i < n; i++) {
        agent_command[i] = committed_in_flight[i] ? ExecutionCommand::GO
                                                  : ExecutionCommand::STOP;
    }

    std::vector<char> done(n, 0);
    bool changed = true;
    int iter_guard = 0;
    const int max_passes = std::max(1, cfg.max_passes);
    while (changed && iter_guard < max_passes) {
        changed = false;
        iter_guard++;
        for (int i : order) {
            if (done[i]) {
                continue;
            }
            if (committed_in_flight[i]) {
                done[i] = 1;
                changed = true;
                continue;
            }
            const auto &staged = env->staged_actions[i];
            if (staged.empty()) {
                agent_command[i] = ExecutionCommand::STOP;
                done[i] = 1;
                continue;
            }
            const Action act = staged.front();
            if (act != Action::FW) {
                agent_command[i] = ExecutionCommand::GO;
                done[i] = 1;
                changed = true;
                continue;
            }
            const int curr_loc = env->system_states[i].location;
            const int curr_ori = env->system_states[i].orientation;
            if (curr_ori < 0 || curr_ori >= 4) {
                agent_command[i] = ExecutionCommand::STOP;
                done[i] = 1;
                continue;
            }
            const int next_loc = curr_loc + moves[curr_ori];
            if (next_loc < 0 || next_loc >= map_size) {
                agent_command[i] = ExecutionCommand::STOP;
                done[i] = 1;
                continue;
            }
            // Obstacle guard. Predict_resolve в финализаторе тоже это поймает
            // (motion_hits_hard_obstacle), но дешевле сразу STOP агента
            // здесь и не тратить subtick на attempt.
            if (next_loc < static_cast<int>(env->map.size()) &&
                    env->map[static_cast<size_t>(next_loc)] != 0) {
                agent_command[i] = ExecutionCommand::STOP;
                done[i] = 1;
                continue;
            }
            const bool cell_blocked = (taken_cell[next_loc] != -1 &&
                    taken_cell[next_loc] != i);
            const bool swap_blocked = cfg.enable_swap_check &&
                    taken_edge.count(edge_key(next_loc, curr_loc)) > 0;
            if (cell_blocked || swap_blocked) {
                continue;
            }
            if (taken_cell[curr_loc] == i) {
                taken_cell[curr_loc] = -1;
            }
            taken_cell[next_loc] = i;
            taken_edge.insert(edge_key(curr_loc, next_loc));
            agent_command[i] = ExecutionCommand::GO;
            done[i] = 1;
            changed = true;
        }
    }
    for (int i = 0; i < n; i++) {
        if (!done[i] && !committed_in_flight[i]) {
            agent_command[i] = ExecutionCommand::STOP;
        }
    }

    // Predictive collision resolve — finalizer. Cell-based fixpoint выше даёт
    // priority-aware initial GO/STOP но пропускает sweep-collision классы
    // (cross-traffic L-shape, head-on swap при swap_check=false, in-flight
    // pause с residentом в next_loc). predict_resolve копирует ту же
    // recursive resolve логику что ActionModel.step и за один проход
    // вычисляет cascading downgrade'ы: chose_requested[i]=0 значит
    // ActionModel понизил бы intended[i] до W. Просто STOP'аем таких — они
    // получат W в симуляторе, no error.
    std::vector<Action> intended(n, Action::W);
    for (int i = 0; i < n; i++) {
        Action a = Action::W;
        if (agent_command[i] == ExecutionCommand::GO &&
                i < static_cast<int>(env->staged_actions.size()) &&
                !env->staged_actions[i].empty()) {
            a = env->staged_actions[i].front();
        }
        if (env->system_states[i].delay.inDelay) {
            a = Action::W;
        }
        intended[i] = a;
    }
    std::vector<char> chose_requested;
    predict_resolve(env, env->system_states, intended, chose_requested);
    for (int i = 0; i < n; i++) {
        if (intended[i] != Action::W && !chose_requested[i]) {
            agent_command[i] = ExecutionCommand::STOP;
        }
    }

    // ===== Verbose trace: per-tick decision =====
    if (verbose_enabled()) {
        const int tick = env->system_timestep;
        if (verbose_per_agent_enabled(n)) {
            int go = 0, stop = 0;
            for (int i = 0; i < n; i++) {
                if (agent_command[i] == ExecutionCommand::GO) go++;
                else stop++;
            }
            LOG(EXEC, DEBUG, "[tick=", tick, "] GO=", go, " STOP=", stop);
            for (int i = 0; i < n; i++) {
                const State &s = env->system_states[i];
                const char *cmd = (agent_command[i] == ExecutionCommand::GO) ? "GO" : "STOP";
                Action sf = Action::NA;
                if (i < static_cast<int>(env->staged_actions.size()) &&
                        !env->staged_actions[i].empty()) {
                    sf = env->staged_actions[i].front();
                }
                int next_loc = -1;
                if (s.orientation >= 0 && s.orientation < 4) {
                    next_loc = s.location + moves[s.orientation];
                }
                LOG(EXEC, DEBUG,
                        "  a", i, ": ", cmd, " loc=", s.location, " ori=", s.orientation,
                        " cnt=", s.counter.count, "/", s.counter.maxCount,
                        " staged.front=", action_name(sf), " next_loc=", next_loc,
                        " resolved=", chose_requested.empty() ? -1 : (int)chose_requested[i],
                        " delay=", s.delay.inDelay);
            }
        } else {
            int go = 0, stop = 0;
            for (int i = 0; i < n; i++) {
                if (agent_command[i] == ExecutionCommand::GO) go++;
                else stop++;
            }
            LOG(EXEC, DEBUG, "[tick=", tick, " agg] GO=", go, " STOP=", stop);
        }
    }
}


bool PriorityTpgExecutor::mcp(
        ::Executor *host,
        int agent_id,
        std::vector<bool> & /*curr_decision*/,
        std::vector<ExecutionCommand> &agent_command) {
    ::Executor *executor = host;
    // PRIORITY_TPG не использует per-agent dispatch (next_command сам
    // итерирует priority order). Этот метод оставлен для совместимости
    // API: dispatch выставляет agent_command по уже принятому решению
    // в next_command.
    SharedEnvironment *env = executor->env;
    if (agent_id < 0 || agent_id >= static_cast<int>(agent_command.size())) {
        return false;
    }
    if (agent_command[agent_id] == ExecutionCommand::GO) {
        return true;
    }
    if (env->staged_actions[agent_id].empty()) {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }
    return false;
}

} // namespace priority_tpg_executor
} // namespace straple
