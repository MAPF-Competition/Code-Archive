#include "executor_priority_tpg_policy.hpp"

#include <bridge/shared_env_bridge.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/position.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>
#include <utils/parallel_for.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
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

// LORR_EXECUTOR_PREDICT_HORIZON — горизонт честной forward-projection для
// predicted_states (planner-facing hint, который уезжает в env->curr_states и от
// которого планировщик планирует в следующем раунде, см. bridge::planning_state).
//
// Default (unset / <=0): текущее поведение — predicted = эндпоинт window_size
// MCP-симуляции (second pass в process_new_plan). При H>0: predicted_states
// пересчитывается как env->system_states, прокрученные вперёд до H исполнимых
// (не-W/NA) plan-действий с тем же priority cell-reservation, что в next_command.
// Это РАЗВЯЗЫВАЕТ горизонт планер-входа от staging-окна: staged_actions (то, что
// executor реально коммитит под prefix-validation) НЕ меняется — двигается только
// soft-hint. Идея #3: дать планеру позицию, где агент реально окажется к
// следующему планинг-раунду, вместо window_size-проекции (часто рассинхрон,
// pos_miss 50-90%). См. readme/executor/execution_track_research.md (идея #3,
// «Открытые вопросы» #5).
//
// Default OFF (0).
[[nodiscard]] int predict_horizon_value() {
    static const int cached = []() {
        const char *p = std::getenv("LORR_EXECUTOR_PREDICT_HORIZON");
        if (p == nullptr || p[0] == '\0') {
            return 0;
        }
        try {
            return std::stoi(p);
        } catch (...) {
            return 0;
        }
    }();
    return cached;
}

// Conservative append (idea #4, EXEC-36): на staging first pass добавлять не
// весь window_size, а cap'нутое число действий — снижает агрессивность
// MCP-trim'а (корень 45% empty_staged: длинный append, который MCP не успевает
// «отыграть» в окне, режется в resize). env LORR_EXECUTOR_CONSERVATIVE_APPEND.
// Default 0 = OFF (append весь window_size, byte-identical). >0 = верхний
// предел числа staged-действий, добавляемых за раунд.
[[nodiscard]] int conservative_append_value() {
    static const int cached = []() {
        const char *p = std::getenv("LORR_EXECUTOR_CONSERVATIVE_APPEND");
        if (p == nullptr || p[0] == '\0') {
            return 0;
        }
        try {
            return std::stoi(p);
        } catch (...) {
            return 0;
        }
    }();
    return cached;
}

// LORR_EXECUTOR_PREDICT_BLOCKED_REAL (idea BT-4, «середина» #3): для агентов с
// blocked_count ≥ порога отдаём планеру РЕАЛЬНУЮ позицию (env->system_states)
// вместо спроецированной — планер раньше перепланирует застрявших, не ломая
// speculative-foresight для остальных (в отличие от zero-predict −98%). Default
// 0 = OFF (byte-identical).
[[nodiscard]] int predict_blocked_real_value() {
    static const int cached = []() {
        const char *p = std::getenv("LORR_EXECUTOR_PREDICT_BLOCKED_REAL");
        if (p == nullptr || p[0] == '\0') {
            return 0;
        }
        try {
            return std::stoi(p);
        } catch (...) {
            return 0;
        }
    }();
    return cached;
}

// LORR_EXECUTOR_MCP_EARLY_ABORT (idea EXEC-25): если MCP-симуляция не
// продвинула НИ ОДНОГО агента за 2 субтика подряд — прерываем оставшиеся
// субтики (все застряли, дальнейшие итерации бесполезны). Default OFF
// (byte-identical).
[[nodiscard]] bool mcp_early_abort_enabled() {
    static const bool cached = []() {
        const char *p = std::getenv("LORR_EXECUTOR_MCP_EARLY_ABORT");
        if (p == nullptr || p[0] == '\0') {
            return false;
        }
        if (p[0] == '0' && p[1] == '\0') {
            return false;
        }
        if (p[0] == 'f' || p[0] == 'F' || p[0] == 'n' || p[0] == 'N') {
            return false;
        }
        return true;
    }();
    return cached;
}

// Степень клетки = число проходимых ортогональных соседей (passable
// 4-neighbours). degree ≤ 2 → узкий проход/коридор/aisle; ≥ 3 → открытая зона.
// Чистая функция карты (env->map статичен в течение прогона), НЕ map-name
// dispatch. Используется flow-gate (idea #1) как observable-сигнал «структурная
// зона». Кэш строится один раз (один процесс = одна карта); size-guard
// перестраивает при смене карты. NB: кэш — process-global; flow-gate активен
// только когда executor-policy реально вызывается (mode=DEFAULT, обычно один
// executor-поток).
[[nodiscard]] const std::vector<uint8_t> &cell_degree_cache(const SharedEnvironment *env) {
    static std::vector<uint8_t> cache;
    const int map_size = static_cast<int>(env->map.size());
    if (map_size > 0 && static_cast<int>(cache.size()) == map_size) {
        return cache;
    }
    const int cols = env->cols;
    cache.assign(static_cast<size_t>(std::max(0, map_size)), 0);
    for (int loc = 0; loc < map_size; loc++) {
        if (env->map[static_cast<size_t>(loc)] != 0) {
            continue;
        }
        const int row = cols > 0 ? loc / cols : 0;
        int degree = 0;
        if (cols > 0) {
            // East (+1) / West (-1): сосед должен остаться в той же строке.
            const int east = loc + 1;
            if (east < map_size && east / cols == row &&
                    env->map[static_cast<size_t>(east)] == 0) {
                degree++;
            }
            const int west = loc - 1;
            if (west >= 0 && west / cols == row &&
                    env->map[static_cast<size_t>(west)] == 0) {
                degree++;
            }
            // South (+cols) / North (-cols).
            const int south = loc + cols;
            if (south < map_size && env->map[static_cast<size_t>(south)] == 0) {
                degree++;
            }
            const int north = loc - cols;
            if (north >= 0 && env->map[static_cast<size_t>(north)] == 0) {
                degree++;
            }
        }
        cache[static_cast<size_t>(loc)] = static_cast<uint8_t>(degree);
    }
    return cache;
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
        std::vector<int64_t> &priorities,
        const std::vector<int> *dist_attenuation_pct = nullptr) {
    const int n = env->num_of_agents;
    priorities.assign(n, 0);
    const auto moves = straple::exec::orientation_moves(env);
    const int map_size = static_cast<int>(env->map.size());

    // loc → agent reverse lookup нужен chain_bonus (лидер впереди),
    // conditional_delay_penalty (занят ли next_loc) и jam-avoidance (застрявший
    // впереди). Строим если хоть один on.
    std::vector<int> loc_to_agent;
    if (cfg.chain_bonus > 0 || cfg.conditional_delay_penalty ||
            cfg.jam_avoid_penalty > 0) {
        loc_to_agent.assign(map_size, -1);
        for (int i = 0; i < n; i++) {
            const int loc = curr_loc_fn(i);
            if (loc >= 0 && loc < map_size && loc_to_agent[loc] == -1) {
                loc_to_agent[loc] = i;
            }
        }
    }

    // dead-end (#19) переиспользует degree; lookahead-occupancy (#20) строит
    // occupancy по текущим позициям. Оба nullptr/пусто при OFF → no-op.
    const std::vector<uint8_t> *deadend_degree =
            (cfg.deadend_penalty > 0) ? &cell_degree_cache(env) : nullptr;
    std::vector<int> lookahead_occ;
    if (cfg.lookahead_penalty > 0) {
        lookahead_occ.assign(static_cast<size_t>(map_size), 0);
        for (int i = 0; i < n; i++) {
            const int loc = curr_loc_fn(i);
            if (loc >= 0 && loc < map_size) {
                lookahead_occ[static_cast<size_t>(loc)]++;
            }
        }
    }

    for (int i = 0; i < n; i++) {
        const int curr_loc = curr_loc_fn(i);
        int dist = std::numeric_limits<int>::max() / 4;
        int goal_loc = -1;
        const bool has_goal = i < static_cast<int>(env->goal_locations.size()) &&
                !env->goal_locations[i].empty();
        if (has_goal) {
            goal_loc = env->goal_locations[i].front().first;
            dist = distance_to_goal(curr_loc, goal_loc, env->cols, cfg.use_hm_distance);
        }
        const int staged_left = staged_size(i);
        const int blocked_count = (i < static_cast<int>(blocked.size())) ? blocked[i] : 0;
        const bool in_delay = env->system_states[i].delay.inDelay > 0;

        int64_t dist_term = static_cast<int64_t>(cfg.dist_weight) * dist;
        // Flow-gate / conditional-flow (idea #1/#2): ослабляем вклад дистанции
        // (near-goal-first) на att% в структурно-плотных / бесконфликтных зонах,
        // сдвигая порядок к plan/id-order. att==0 (или nullptr) → byte-identical.
        if (dist_attenuation_pct != nullptr && i < static_cast<int>(dist_attenuation_pct->size())) {
            const int att = std::max(0, std::min(100, (*dist_attenuation_pct)[i]));
            if (att > 0) {
                dist_term = dist_term * (100 - att) / 100;
            }
        }
        int64_t p = 0;
        p -= dist_term;
        p -= static_cast<int64_t>(cfg.staged_weight) * staged_left;
        // EXEC-16: cap blocked_count (анти-инфляция age). cap==0 → unbounded
        // (byte-identical).
        int effective_blocked = blocked_count;
        if (cfg.blocked_cap > 0 && effective_blocked > cfg.blocked_cap) {
            effective_blocked = cfg.blocked_cap;
        }
        p += static_cast<int64_t>(cfg.age_weight) * effective_blocked;
        if (in_delay) {
            // EXEC-37: при conditional_delay_penalty штрафуем delayed агента
            // только если его next_loc реально занят другим агентом (иначе он
            // сможет проехать). OFF → штрафуем всегда (byte-identical).
            bool apply_delay_penalty = true;
            if (cfg.conditional_delay_penalty) {
                apply_delay_penalty = false;
                const int delay_ori = curr_ori_fn(i);
                if (delay_ori >= 0 && delay_ori < 4) {
                    const int next_loc = curr_loc + moves[delay_ori];
                    if (next_loc >= 0 && next_loc < map_size && !loc_to_agent.empty() &&
                            loc_to_agent[next_loc] >= 0 && loc_to_agent[next_loc] != i) {
                        apply_delay_penalty = true;
                    }
                }
            }
            if (apply_delay_penalty) {
                p -= static_cast<int64_t>(cfg.delay_weight);
            }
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
        // EXEC-17: бонус, если orientation указывает в сторону цели (по
        // доминантной оси). moves = {E,S,W,N} = {ori0,ori1,ori2,ori3}.
        if (cfg.orient_bonus > 0 && has_goal && env->cols > 0) {
            const int goal_ori = curr_ori_fn(i);
            if (goal_ori >= 0 && goal_ori < 4) {
                const int cols = env->cols;
                const int dx = (goal_loc % cols) - (curr_loc % cols);
                const int dy = (goal_loc / cols) - (curr_loc / cols);
                bool aligned = false;
                if (std::abs(dx) >= std::abs(dy)) {
                    aligned = (dx > 0 && goal_ori == 0) || (dx < 0 && goal_ori == 2);
                } else {
                    aligned = (dy > 0 && goal_ori == 1) || (dy < 0 && goal_ori == 3);
                }
                if (aligned) {
                    p += static_cast<int64_t>(cfg.orient_bonus);
                }
            }
        }
        // completion-proximity: резкий бонус агентам у самой цели (dist ≤ порога)
        // → быстрее доставляют. bonus==0 → byte-identical.
        if (cfg.near_goal_bonus > 0 && has_goal && dist <= cfg.near_goal_dist) {
            p += static_cast<int64_t>(cfg.near_goal_bonus);
        }
        // momentum: агент «в потоке» (blocked==0, хочет FW) — бонус непрерывности
        // движения (анти-stop-start). bonus==0 → byte-identical.
        if (cfg.momentum_bonus > 0 && blocked_count == 0 &&
                front_act_fn(i) == Action::FW) {
            p += static_cast<int64_t>(cfg.momentum_bonus);
        }
        // jam-avoidance: если впереди (next_loc) застрявший агент — понижаем
        // приоритет, чтобы не лезть в затор. penalty==0 → byte-identical.
        if (cfg.jam_avoid_penalty > 0 && !loc_to_agent.empty() &&
                front_act_fn(i) == Action::FW) {
            const int jam_ori = curr_ori_fn(i);
            if (jam_ori >= 0 && jam_ori < 4) {
                const int next_loc = curr_loc + moves[jam_ori];
                if (next_loc >= 0 && next_loc < map_size) {
                    const int leader = loc_to_agent[next_loc];
                    if (leader >= 0 && leader != i &&
                            leader < static_cast<int>(blocked.size()) &&
                            blocked[leader] >= cfg.jam_avoid_threshold) {
                        p -= static_cast<int64_t>(cfg.jam_avoid_penalty);
                    }
                }
            }
        }
        // dead-end avoidance (#19): вход FW в тупик (degree≤1), не цель → penalty.
        if (cfg.deadend_penalty > 0 && deadend_degree != nullptr &&
                front_act_fn(i) == Action::FW) {
            const int de_ori = curr_ori_fn(i);
            if (de_ori >= 0 && de_ori < 4) {
                const int next_loc = curr_loc + moves[de_ori];
                if (next_loc >= 0 && next_loc < map_size &&
                        (*deadend_degree)[static_cast<size_t>(next_loc)] <= 1 &&
                        next_loc != goal_loc) {
                    p -= static_cast<int64_t>(cfg.deadend_penalty);
                }
            }
        }
        // lookahead-occupancy (#20): penalty за агентов в lookahead_cells клетках
        // впереди по курсу (стена обрывает скан). Шире jam (один next_loc).
        if (cfg.lookahead_penalty > 0 && !lookahead_occ.empty() &&
                front_act_fn(i) == Action::FW) {
            const int la_ori = curr_ori_fn(i);
            if (la_ori >= 0 && la_ori < 4) {
                const int step = moves[la_ori];
                const bool horizontal = (la_ori == 0 || la_ori == 2);
                const int cols = env->cols;
                int agents_ahead = 0;
                int probe = curr_loc;
                for (int c = 0; c < cfg.lookahead_cells; c++) {
                    const int prev = probe;
                    probe += step;
                    if (probe < 0 || probe >= map_size ||
                            env->map[static_cast<size_t>(probe)] != 0) {
                        break;
                    }
                    if (horizontal && cols > 0 && probe / cols != prev / cols) {
                        break;
                    }
                    agents_ahead += lookahead_occ[static_cast<size_t>(probe)];
                }
                if (agents_ahead > 0) {
                    p -= static_cast<int64_t>(cfg.lookahead_penalty) * agents_ahead;
                }
            }
        }
        priorities[i] = p;
    }
}

// Вычисляет per-agent ослабление dist-члена (0..100%) для flow-gate (idea #1)
// и conditional-flow (idea #2) по физическим позициям (env->system_states +
// env->staged_actions). O(N + N·R²), R мал. Итог attenuation[i] = max двух
// сигналов; 0 → priority не меняется.
//  • flow-gate: агент в узкой клетке (degree ≤ flow_gate_degree) с плотным
//    окружением соседей → att = occ_norm · strength / occ_cap.
//  • conditional: агент хочет FW и его next_loc свободен (никто не стоит и он
//    единственный претендент) → att = conditional_flow_strength.
void compute_flow_attenuation(const SharedEnvironment *env,
        const config::PriorityTpgConfig &cfg,
        const std::array<int, 4> &moves,
        std::vector<int> &attenuation) {
    const int n = env->num_of_agents;
    const int map_size = static_cast<int>(env->map.size());
    attenuation.assign(static_cast<size_t>(std::max(0, n)), 0);
    const bool flow_on = cfg.flow_gate_strength > 0;
    const bool cond_on = cfg.conditional_flow_strength > 0;
    if ((!flow_on && !cond_on) || n <= 0 || map_size <= 0) {
        return;
    }
    // degree нужна flow-gate (#1) и conditional degree-gate (#2 рефайн).
    const bool need_degree = flow_on ||
            (cond_on && cfg.conditional_flow_degree > 0);
    const std::vector<uint8_t> *degree = need_degree ? &cell_degree_cache(env) : nullptr;
    // occupancy[cell] — сколько агентов СТОИТ на клетке (нужна обоим сигналам);
    // claim[cell] — сколько хотят войти front-FW (нужна conditional).
    std::vector<int> occupancy(static_cast<size_t>(map_size), 0);
    std::vector<int> claim;
    if (cond_on) {
        claim.assign(static_cast<size_t>(map_size), 0);
    }
    const auto front_is_fw = [&](int i) -> bool {
        return i < static_cast<int>(env->staged_actions.size()) &&
                !env->staged_actions[i].empty() &&
                env->staged_actions[i].front() == Action::FW;
    };
    for (int i = 0; i < n; i++) {
        const int loc = env->system_states[i].location;
        if (loc >= 0 && loc < map_size) {
            occupancy[static_cast<size_t>(loc)]++;
        }
        if (cond_on && front_is_fw(i)) {
            const int ori = env->system_states[i].orientation;
            if (ori >= 0 && ori < 4 && loc >= 0 && loc < map_size) {
                const int next_loc = loc + moves[static_cast<size_t>(ori)];
                if (next_loc >= 0 && next_loc < map_size) {
                    claim[static_cast<size_t>(next_loc)]++;
                }
            }
        }
    }
    const int cols = env->cols;
    const int rows = env->rows;
    const int radius = flow_on ? std::max(0, cfg.flow_gate_radius) : 0;
    const int occ_cap = std::max(1, cfg.flow_gate_occ_cap);
    for (int i = 0; i < n; i++) {
        const int loc = env->system_states[i].location;
        if (loc < 0 || loc >= map_size) {
            continue;
        }
        int att = 0;
        if (flow_on && (*degree)[static_cast<size_t>(loc)] <= cfg.flow_gate_degree) {
            const int row = cols > 0 ? loc / cols : 0;
            const int col = cols > 0 ? loc % cols : 0;
            int local = 0;
            for (int dr = -radius; dr <= radius; dr++) {
                if (row + dr < 0 || (rows > 0 && row + dr >= rows)) {
                    continue;
                }
                for (int dc = -radius; dc <= radius; dc++) {
                    const int cc = col + dc;
                    if (cols > 0 && (cc < 0 || cc >= cols)) {
                        continue;
                    }
                    const int nb = loc + dr * (cols > 0 ? cols : 0) + dc;
                    if (nb >= 0 && nb < map_size) {
                        local += occupancy[static_cast<size_t>(nb)];
                    }
                }
            }
            // Плотность соседей (без себя): одинокий агент в узкой клетке —
            // не затор, att=0.
            const int occ_norm = std::min(std::max(0, local - 1), occ_cap);
            const int flow_att = occ_norm * cfg.flow_gate_strength / occ_cap;
            att = std::max(att, flow_att);
        }
        if (cond_on && front_is_fw(i)) {
            const int ori = env->system_states[i].orientation;
            if (ori >= 0 && ori < 4) {
                const int next_loc = loc + moves[static_cast<size_t>(ori)];
                if (next_loc >= 0 && next_loc < map_size) {
                    const bool stander = occupancy[static_cast<size_t>(next_loc)] > 0;
                    const bool sole_claimer = claim[static_cast<size_t>(next_loc)] <= 1;
                    // degree-gate (#2 рефайн): при conditional_flow_degree>0
                    // ослабляем только в узких клетках (degree ≤ порога) —
                    // не трогаем open. 0 → без гейта (текущее поведение).
                    bool degree_ok = true;
                    if (cfg.conditional_flow_degree > 0 && degree != nullptr) {
                        degree_ok = (*degree)[static_cast<size_t>(loc)] <=
                                cfg.conditional_flow_degree;
                    }
                    if (!stander && sole_claimer && degree_ok) {
                        att = std::max(att, cfg.conditional_flow_strength);
                    }
                }
            }
        }
        attenuation[static_cast<size_t>(i)] = att;
    }
}

// Forward-projection predicted_states вдоль плана на `horizon` исполнимых
// действий (idea #3, gated LORR_EXECUTOR_PREDICT_HORIZON). Стартует от
// env->system_states (реальные позиции) и крутит priority cell-reservation: на
// каждом субтике агенты в порядке убывания priority пытаются исполнить своё
// следующее не-W/NA plan-действие; FW проходит, если целевая клетка свободна и
// не obstacle, иначе агент ждёт до следующего субтика. Возвращает спроецированные
// State'ы (transient-поля чистит вызывающий). staged_actions НЕ трогает —
// двигается только planner-facing hint. O(horizon × N log N).
[[nodiscard]] std::vector<State> project_states_along_plan(
        const SharedEnvironment *env,
        std::size_t cell_count,
        const config::PriorityTpgConfig &cfg,
        const std::vector<int> &blocked,
        const std::array<int, 4> &moves,
        const std::vector<std::vector<Action>> &plan,
        int horizon) {
    std::vector<State> states = env->system_states;
    const int n = env->num_of_agents;
    if (n <= 0 || horizon <= 0) {
        return states;
    }
    // Фильтруем план до actionable (не W/NA) — как staging first pass.
    std::vector<std::vector<Action>> sequence(static_cast<size_t>(n));
    for (int i = 0; i < n; i++) {
        if (i < static_cast<int>(plan.size())) {
            sequence[static_cast<size_t>(i)].reserve(plan[static_cast<size_t>(i)].size());
            for (const Action act : plan[static_cast<size_t>(i)]) {
                if (act != Action::NA && act != Action::W) {
                    sequence[static_cast<size_t>(i)].push_back(act);
                }
            }
        }
    }
    std::vector<int> plan_pos(n, 0);
    std::vector<int64_t> priorities;
    std::vector<int> order(n);
    const int map_size = static_cast<int>(env->map.size());
    const auto front_action = [&](int i) -> Action {
        if (plan_pos[i] >= static_cast<int>(sequence[static_cast<size_t>(i)].size())) {
            return Action::NA;
        }
        return sequence[static_cast<size_t>(i)][static_cast<size_t>(plan_pos[i])];
    };
    for (int t = 0; t < horizon; t++) {
        compute_priorities(
                env, blocked, cfg,
                [&](int i) {
                    return static_cast<int>(sequence[static_cast<size_t>(i)].size()) - plan_pos[i];
                },
                [&](int i) { return states[static_cast<size_t>(i)].location; },
                [&](int i) { return states[static_cast<size_t>(i)].orientation; },
                front_action,
                priorities);
        std::iota(order.begin(), order.end(), 0);
        std::stable_sort(order.begin(), order.end(), [&](int lhs, int rhs) {
            if (priorities[lhs] != priorities[rhs]) {
                return priorities[lhs] > priorities[rhs];
            }
            return lhs < rhs;
        });
        std::vector<int> taken_cell(cell_count, -1);
        for (int i = 0; i < n; i++) {
            const int loc = states[static_cast<size_t>(i)].location;
            if (loc >= 0 && loc < static_cast<int>(taken_cell.size()) &&
                    taken_cell[static_cast<size_t>(loc)] == -1) {
                taken_cell[static_cast<size_t>(loc)] = i;
            }
        }
        bool any_progress = false;
        for (const int i : order) {
            const Action act = front_action(i);
            if (act == Action::NA) {
                continue;
            }
            if (act == Action::CR) {
                states[static_cast<size_t>(i)].orientation =
                        (states[static_cast<size_t>(i)].orientation + 1) % 4;
                plan_pos[i]++;
                any_progress = true;
                continue;
            }
            if (act == Action::CCR) {
                int new_ori = (states[static_cast<size_t>(i)].orientation - 1) % 4;
                if (new_ori < 0) {
                    new_ori = 3;
                }
                states[static_cast<size_t>(i)].orientation = new_ori;
                plan_pos[i]++;
                any_progress = true;
                continue;
            }
            const int curr_ori = states[static_cast<size_t>(i)].orientation;
            if (curr_ori < 0 || curr_ori >= 4) {
                continue;
            }
            const int curr_loc = states[static_cast<size_t>(i)].location;
            const int next_loc = curr_loc + moves[static_cast<size_t>(curr_ori)];
            if (next_loc < 0 || next_loc >= static_cast<int>(taken_cell.size())) {
                continue;
            }
            if (next_loc < map_size && env->map[static_cast<size_t>(next_loc)] != 0) {
                continue;
            }
            if (taken_cell[static_cast<size_t>(next_loc)] != -1 &&
                    taken_cell[static_cast<size_t>(next_loc)] != i) {
                continue;
            }
            if (taken_cell[static_cast<size_t>(curr_loc)] == i) {
                taken_cell[static_cast<size_t>(curr_loc)] = -1;
            }
            taken_cell[static_cast<size_t>(next_loc)] = i;
            states[static_cast<size_t>(i)].location = next_loc;
            plan_pos[i]++;
            any_progress = true;
        }
        if (!any_progress) {
            break;
        }
    }
    return states;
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

// Flat cell→agents биннинг для predict_resolve — замена
// unordered_map<int, vector<int>> (аллокационный хот-спот предикта на
// 10k-агентных картах: rehash + рост векторов на каждый predicted-тик).
// count → prefix → fill в порядке возрастания agent id даёт те же per-cell
// последовательности, что push_back в map → resolve байт-в-байт. Epoch-токены
// вместо O(cells)-очистки; thread_local буферы реюзаются между вызовами.
struct PredictCellBins {
    std::vector<uint32_t> cell_epoch;
    std::vector<int> cell_count;
    std::vector<int> cell_begin;
    std::vector<int> cell_cursor;
    std::vector<int> entries;
    std::vector<int> touched_cells;
    uint32_t epoch = 0;

    [[nodiscard]] bool has_cell(int cell) const {
        return cell_epoch[static_cast<size_t>(cell)] == epoch;
    }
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
    const PredictCellBins *current_bins;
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
            const PredictCellBins &bins = *ctx.current_bins;
            if (!bins.has_cell(loc)) {
                continue;
            }
            const int slice_begin = bins.cell_begin[static_cast<size_t>(loc)];
            const int slice_end =
                    slice_begin + bins.cell_count[static_cast<size_t>(loc)];
            for (int entry = slice_begin; entry < slice_end; entry++) {
                const int j = bins.entries[static_cast<size_t>(entry)];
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
void predict_resolve(int rows, int cols, const std::vector<int> &grid_map,
        const std::vector<State> &prev_states,
        const std::vector<Action> &intended_actions,
        std::vector<char> &out_chose_requested,
        const std::vector<int> *resolve_order = nullptr) {
    const int n = static_cast<int>(prev_states.size());
    const std::array<int, 4> moves{1, cols, -1, -cols};
    const float agent_size = kPredictAgentSize;

    out_chose_requested.assign(n, 0);
    if (n <= 0 || rows <= 0 || cols <= 0) {
        return;
    }

    // thread_local реюз: predict_resolve зовётся на КАЖДЫЙ predicted-тик —
    // локальные вектора были ~1MB аллокаций на вызов на 10k-агентных картах.
    static thread_local std::vector<State> requested_states;
    static thread_local std::vector<State> wait_states;
    static thread_local std::vector<PredictBoxMotion> requested_motions;
    static thread_local std::vector<PredictBoxMotion> wait_motions;
    static thread_local std::vector<char> requested_valid;
    static thread_local std::vector<char> wait_valid;
    requested_states.resize(static_cast<size_t>(n));
    wait_states.resize(static_cast<size_t>(n));
    requested_motions.resize(static_cast<size_t>(n));
    wait_motions.resize(static_cast<size_t>(n));
    requested_valid.assign(static_cast<size_t>(n), 1);
    wait_valid.assign(static_cast<size_t>(n), 1);

    // Prep per-agent независим (записи только в слот i, чтение — const входы) →
    // параллелится байт-в-байт (utils/parallel_for.hpp); геометрия + obstacle-sweep
    // ×2 на агента — самая тяжёлая часть предикта на 10k-агентных картах.
    // ⚠ thread_local-буферы в лямбду НЕ захватываются (имя внутри лямбды на
    // pool-потоке резолвится в ЕГО пустой экземпляр → OOB) — пробрасываем
    // локальные ссылки вызывающего потока.
    {
        std::vector<State> &req_states = requested_states;
        std::vector<State> &wt_states = wait_states;
        std::vector<PredictBoxMotion> &req_motions = requested_motions;
        std::vector<PredictBoxMotion> &wt_motions = wait_motions;
        std::vector<char> &req_valid = requested_valid;
        std::vector<char> &wt_valid = wait_valid;
        straple::parallel_for_agents(static_cast<size_t>(n), [&](size_t begin, size_t end) {
        for (size_t ui = begin; ui < end; ui++) {
            const int i = static_cast<int>(ui);
            req_states[i] = predict_result_state(prev_states[i], intended_actions[i], moves);
            wt_states[i] = predict_result_state(prev_states[i], Action::W, moves);
            const auto pr = predict_real_location(prev_states[i], cols);
            const auto rr = predict_real_location(req_states[i], cols);
            const auto wr = predict_real_location(wt_states[i], cols);
            req_motions[i] = PredictBoxMotion{pr.first, pr.second, rr.first, rr.second, agent_size};
            wt_motions[i] = PredictBoxMotion{pr.first, pr.second, wr.first, wr.second, agent_size};

            if (req_states[i].location < 0 ||
                    req_states[i].location >= rows * cols) {
                req_valid[i] = 0;
            }
            if (wt_states[i].location < 0 ||
                    wt_states[i].location >= rows * cols) {
                wt_valid[i] = 0;
            }
            if (req_valid[i] &&
                    (!motion_swept_bounds_valid(req_motions[i], rows, cols) ||
                     motion_hits_hard_obstacle(req_motions[i], grid_map, rows, cols))) {
                req_valid[i] = 0;
            }
            if (wt_valid[i] &&
                    (!motion_swept_bounds_valid(wt_motions[i], rows, cols) ||
                     motion_hits_hard_obstacle(wt_motions[i], grid_map, rows, cols))) {
                wt_valid[i] = 0;
            }
        }
        });
    }

    // Bin by current cell для neighbor lookup (flat, см. PredictCellBins).
    static thread_local PredictCellBins current_bins;
    static thread_local std::vector<int> bin_rect_bounds;
    const int cell_total = rows * cols;
    if (static_cast<int>(current_bins.cell_epoch.size()) < cell_total) {
        current_bins.cell_epoch.assign(static_cast<size_t>(cell_total), 0u);
        current_bins.cell_count.resize(static_cast<size_t>(cell_total));
        current_bins.cell_begin.resize(static_cast<size_t>(cell_total));
        current_bins.cell_cursor.resize(static_cast<size_t>(cell_total));
        current_bins.epoch = 0;
    }
    current_bins.epoch++;
    if (current_bins.epoch == 0) {
        std::fill(current_bins.cell_epoch.begin(), current_bins.cell_epoch.end(), 0u);
        current_bins.epoch = 1;
    }
    current_bins.touched_cells.clear();
    bin_rect_bounds.assign(static_cast<size_t>(n) * 4, 0);
    for (int i = 0; i < n; i++) {
        const PredictBoxMotion cur{requested_motions[i].x0, requested_motions[i].y0,
                requested_motions[i].x0, requested_motions[i].y0, agent_size};
        const PredictRect r = make_swept_rect(cur);
        const int c0 = std::max(0, static_cast<int>(std::floor(r.min_x)));
        const int r0 = std::max(0, static_cast<int>(std::floor(r.min_y)));
        const int c1 = std::min(cols - 1, static_cast<int>(std::ceil(r.max_x) - 1));
        const int r1 = std::min(rows - 1, static_cast<int>(std::ceil(r.max_y) - 1));
        bin_rect_bounds[static_cast<size_t>(i) * 4 + 0] = r0;
        bin_rect_bounds[static_cast<size_t>(i) * 4 + 1] = c0;
        bin_rect_bounds[static_cast<size_t>(i) * 4 + 2] = r1;
        bin_rect_bounds[static_cast<size_t>(i) * 4 + 3] = c1;
        for (int rr = r0; rr <= r1; rr++) {
            for (int cc = c0; cc <= c1; cc++) {
                const size_t cell = static_cast<size_t>(rr * cols + cc);
                if (current_bins.cell_epoch[cell] != current_bins.epoch) {
                    current_bins.cell_epoch[cell] = current_bins.epoch;
                    current_bins.cell_count[cell] = 0;
                    current_bins.touched_cells.push_back(static_cast<int>(cell));
                }
                current_bins.cell_count[cell]++;
            }
        }
    }
    int bin_entry_total = 0;
    for (const int cell : current_bins.touched_cells) {
        const size_t cell_index = static_cast<size_t>(cell);
        current_bins.cell_begin[cell_index] = bin_entry_total;
        current_bins.cell_cursor[cell_index] = bin_entry_total;
        bin_entry_total += current_bins.cell_count[cell_index];
    }
    current_bins.entries.resize(static_cast<size_t>(bin_entry_total));
    for (int i = 0; i < n; i++) {
        const int r0 = bin_rect_bounds[static_cast<size_t>(i) * 4 + 0];
        const int c0 = bin_rect_bounds[static_cast<size_t>(i) * 4 + 1];
        const int r1 = bin_rect_bounds[static_cast<size_t>(i) * 4 + 2];
        const int c1 = bin_rect_bounds[static_cast<size_t>(i) * 4 + 3];
        for (int rr = r0; rr <= r1; rr++) {
            for (int cc = c0; cc <= c1; cc++) {
                const size_t cell = static_cast<size_t>(rr * cols + cc);
                current_bins.entries[static_cast<size_t>(
                        current_bins.cell_cursor[cell]++)] = i;
            }
        }
    }

    static thread_local std::vector<char> status;
    static thread_local std::vector<char> has_decision;
    static thread_local std::vector<char> chose_requested;
    static thread_local std::vector<PredictBoxMotion> decided_motions;
    status.assign(static_cast<size_t>(n), PRS_UNSEEN);
    has_decision.assign(static_cast<size_t>(n), 0);
    chose_requested.assign(static_cast<size_t>(n), 0);
    decided_motions = wait_motions;

    PredictCtx ctx{n, rows, cols, &grid_map, &prev_states, &intended_actions,
            &requested_motions, &wait_motions, &requested_valid, &wait_valid,
            &current_bins, 1.0f + agent_size,
            &status, &has_decision, &chose_requested, &decided_motions};

    static thread_local std::vector<int> seen;
    seen.assign(static_cast<size_t>(n), -1);
    int seen_token = 0;
    const bool use_order =
            (resolve_order != nullptr && static_cast<int>(resolve_order->size()) == n);
    for (int k = 0; k < n; k++) {
        const int i = use_order ? (*resolve_order)[k] : k;
        predict_resolve_recursive(i, ctx, seen, seen_token);
    }

    for (int i = 0; i < n; i++) {
        out_chose_requested[i] = chose_requested[i];
    }
}

// env-делегатор для внутренних вызовов policy (у них env под рукой) — вся
// логика в env-независимом ядре выше.
void predict_resolve(SharedEnvironment *env,
        const std::vector<State> &prev_states,
        const std::vector<Action> &intended_actions,
        std::vector<char> &out_chose_requested,
        const std::vector<int> *resolve_order = nullptr) {
    predict_resolve(env->rows, env->cols, env->map,
                    prev_states, intended_actions, out_chose_requested, resolve_order);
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

// env-независимый overload (карта явно) — для World::predict: миру
// SharedEnvironment не нужен, геометрия приходит из straple::Map.
void predict_resolve_external(
        int rows, int cols, const std::vector<int> &grid_map,
        const std::vector<State> &prev_states,
        const std::vector<Action> &intended_actions,
        std::vector<char> &out_chose_requested) {
    predict_resolve(rows, cols, grid_map,
                    prev_states, intended_actions, out_chose_requested);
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
    // Idea #4 (gated): conservative append — берём не весь window_size, а
    // cap'нутое число действий, чтобы MCP-trim ниже реже резал staged в 0
    // (корень 45% empty_staged). append_cap==0 → window_size (byte-identical).
    const int append_cap = conservative_append_value();
    const int append_window = append_cap > 0
            ? std::min(executor->window_size, append_cap)
            : executor->window_size;
    for (int timestep = 0;
            timestep < static_cast<int>(plan[0].size()) && timestep < append_window;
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

    // L3: per-agent congestion window — агенты в узких клетках (degree ≤
    // flow_gate_degree) держат не более congestion_window НОВЫХ действий
    // (prev_staged + congestion_window). На open — без ограничения. 0 → OFF.
    if (cfg.congestion_window > 0) {
        const std::vector<uint8_t> &degree = cell_degree_cache(env);
        const int map_size_local = static_cast<int>(env->map.size());
        for (int i = 0; i < n; i++) {
            const int loc = env->system_states[i].location;
            if (loc >= 0 && loc < map_size_local &&
                    degree[static_cast<size_t>(loc)] <= cfg.flow_gate_degree) {
                const int prev = (i < static_cast<int>(prev_staged_size.size()))
                        ? prev_staged_size[i]
                        : 0;
                const int cap = std::max(prev, prev + cfg.congestion_window);
                if (static_cast<int>(staged_actions[i].size()) > cap) {
                    staged_actions[i].resize(static_cast<size_t>(cap));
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
    const bool early_abort = mcp_early_abort_enabled();
    int stalled_subticks = 0;
    for (int t = 0; t < executor->window_size; t++) {
        // EXEC-25: суммарный action_index до субтика — для детекции «никто не
        // продвинулся» (early abort).
        const int64_t action_index_before = early_abort
                ? std::accumulate(action_index.begin(), action_index.end(), int64_t{0})
                : int64_t{0};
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

        // EXEC-25 early abort: если за 2 субтика подряд ни один action_index не
        // продвинулся — оставшиеся субтики бесполезны, выходим.
        if (early_abort) {
            const int64_t action_index_after =
                    std::accumulate(action_index.begin(), action_index.end(), int64_t{0});
            if (action_index_after == action_index_before) {
                stalled_subticks++;
                if (stalled_subticks >= 2) {
                    break;
                }
            } else {
                stalled_subticks = 0;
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
                case 4:
                    // EXEC-10 keep-one: если MCP не отыграл ничего, держим хотя
                    // бы 1 действие НОВОГО плана (в отличие от mode 1, который
                    // держал stale prev_staged → −48%).
                    target = std::max(action_index[i], 1);
                    break;
            }
        }
        if (target < static_cast<int>(staged_actions[i].size())) {
            staged_actions[i].resize(target);
        }
    }

    // Idea #3 (gated): пересчитать predicted_states честной forward-projection
    // вдоль плана на calibrated horizon, развязав planner-input от staging-окна.
    // staged_actions выше уже зафиксированы — здесь меняется только soft-hint.
    const int predict_horizon = predict_horizon_value();
    if (predict_horizon > 0) {
        curr_states = project_states_along_plan(env, env->map.size(), cfg,
                blocked, moves, plan, predict_horizon);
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

    // BT-4: для застрявших агентов (blocked_count ≥ порога) отдаём планеру
    // реальную позицию — пусть перепланирует их раньше. OFF (0) → byte-identical.
    const int blocked_real_threshold = predict_blocked_real_value();
    if (blocked_real_threshold > 0) {
        for (int i = 0; i < n; i++) {
            const int blocked_count = (i < static_cast<int>(blocked.size())) ? blocked[i] : 0;
            if (blocked_count >= blocked_real_threshold) {
                curr_states[i] = env->system_states[i];
                straple::exec::clear_transient(curr_states[i]);
            }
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

    // Compute priorities + sort. Flow-gate / conditional-flow (idea #1/#2):
    // в structured-dense / бесконфликтных зонах ослабляем near-goal-first,
    // сдвигая порядок к plan/id-order (сохраняем TFOG-flow в проходах). При
    // обоих strength==0 attenuation_ptr=nullptr → byte-identical.
    std::vector<int> flow_attenuation;
    const bool flow_active = cfg.flow_gate_strength > 0 ||
            cfg.conditional_flow_strength > 0;
    if (flow_active) {
        compute_flow_attenuation(env, cfg, moves, flow_attenuation);
    }
    // density-adaptive softening (#16): глобальный floor ослабления dist, если
    // плотность агентов ≥ density_threshold (промилле). soften==0 → no-op.
    int density_floor = 0;
    if (cfg.density_soften > 0 && n > 0) {
        const int map_cells = static_cast<int>(env->map.size());
        if (map_cells > 0) {
            const int64_t permille = static_cast<int64_t>(n) * 1000 / map_cells;
            if (permille >= cfg.density_threshold) {
                density_floor = std::min(100, cfg.density_soften);
            }
        }
    }
    // Low-density inverted softening (Рычаг 1): зеркало density_soften — софтить
    // near-goal-first на РАЗРЕЖЕННЫХ structured картах (permille <= thresh),
    // сдвигая порядок разрешения к plan-order. Срабатывает только если high-side
    // не сработал. density_low_soften=0 (default) → пропуск, byte-identical.
    if (density_floor == 0 && cfg.density_low_soften > 0 && n > 0) {
        const int map_cells = static_cast<int>(env->map.size());
        if (map_cells > 0) {
            const int64_t permille = static_cast<int64_t>(n) * 1000 / map_cells;
            if (permille <= cfg.density_low_thresh) {
                density_floor = std::min(100, cfg.density_low_soften);
            }
        }
    }
    if (density_floor > 0) {
        if (static_cast<int>(flow_attenuation.size()) != n) {
            flow_attenuation.assign(n, density_floor);
        } else {
            for (int i = 0; i < n; i++) {
                flow_attenuation[i] = std::max(flow_attenuation[i], density_floor);
            }
        }
    }
    const std::vector<int> *attenuation_ptr =
            (flow_active || density_floor > 0) ? &flow_attenuation : nullptr;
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
            priorities,
            attenuation_ptr);

    // #21 anti-oscillation: penalty агентам, вернувшимся в клетку 2-тиковой
    // давности (A→B→A ping-pong), чтобы они уступили и livelock разорвался.
    // Историю держим в function-static (persist между тиками, один executor в
    // mode=DEFAULT). osc_penalty==0 → блок пропущен, статика пуста → byte-identical.
    static std::vector<int> osc_loc_1ago;
    static std::vector<int> osc_loc_2ago;
    if (cfg.oscillation_penalty > 0) {
        if (static_cast<int>(osc_loc_2ago.size()) == n &&
                static_cast<int>(osc_loc_1ago.size()) == n) {
            for (int i = 0; i < n; i++) {
                const int cur = env->system_states[i].location;
                if (cur >= 0 && cur == osc_loc_2ago[i] && osc_loc_1ago[i] >= 0 &&
                        osc_loc_1ago[i] != osc_loc_2ago[i]) {
                    priorities[i] -= static_cast<int64_t>(cfg.oscillation_penalty);
                }
            }
        }
        // Сдвиг истории: 2ago ← 1ago, 1ago ← текущие позиции.
        if (static_cast<int>(osc_loc_1ago.size()) != n) {
            osc_loc_1ago.assign(static_cast<size_t>(std::max(0, n)), -1);
        }
        osc_loc_2ago = osc_loc_1ago;
        for (int i = 0; i < n; i++) {
            osc_loc_1ago[i] = env->system_states[i].location;
        }
    }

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
    int max_passes = std::max(1, cfg.max_passes);
    // BT-2/3 adaptive: при заторе (доля агентов в узких клетках ≥ порога)
    // добавляем passes на этот тик. bonus==0 → byte-identical.
    if (cfg.adaptive_passes_bonus > 0 && n > 0) {
        const std::vector<uint8_t> &degree = cell_degree_cache(env);
        int narrow_agents = 0;
        for (int i = 0; i < n; i++) {
            const int loc = env->system_states[i].location;
            if (loc >= 0 && loc < map_size &&
                    degree[static_cast<size_t>(loc)] <= cfg.flow_gate_degree) {
                narrow_agents++;
            }
        }
        const int narrow_pct = narrow_agents * 100 / n;
        if (narrow_pct >= cfg.adaptive_passes_threshold) {
            max_passes += cfg.adaptive_passes_bonus;
        }
    }
    // L4: degree-gated swap-check — карта degree, только когда global swap off и
    // degree-gate on (иначе nullptr → byte-identical).
    const std::vector<uint8_t> *swap_degree_map =
            (cfg.swap_check_degree > 0 && !cfg.enable_swap_check)
                    ? &cell_degree_cache(env)
                    : nullptr;
    // Рычаг 3: flow-order precedence — plan-order-front входа в клетки из
    // staged_actions (зеркало DefaultPlanner tpg build): симулируем окно, ПЕРВЫЙ
    // агент, входящий FW в клетку, = её plan-order-front (кто по плану входит
    // раньше). Храним только front (int на клетку) — дёшево, без per-cell векторов.
    // Гейтит узкие клетки в fixpoint (ниже). degree=0 → build пропущен, byte-identical.
    const std::vector<uint8_t> *flow_degree_map = nullptr;
    std::unordered_map<int, int> flow_front;
    const bool flow_order_active = cfg.flow_order_degree > 0;
    if (flow_order_active && n > 0) {
        flow_degree_map = &cell_degree_cache(env);
        std::vector<int> flow_sim_loc(static_cast<size_t>(n));
        std::vector<int> flow_sim_ori(static_cast<size_t>(n));
        size_t flow_window = 0;
        for (int i = 0; i < n; i++) {
            flow_sim_loc[static_cast<size_t>(i)] = env->system_states[i].location;
            flow_sim_ori[static_cast<size_t>(i)] = env->system_states[i].orientation;
            if (i < static_cast<int>(env->staged_actions.size())) {
                flow_window = std::max(flow_window, env->staged_actions[i].size());
            }
        }
        for (size_t t = 0; t < flow_window; t++) {
            for (int i = 0; i < n; i++) {
                if (i >= static_cast<int>(env->staged_actions.size()) ||
                        t >= env->staged_actions[i].size()) {
                    continue;
                }
                const int ori = flow_sim_ori[static_cast<size_t>(i)];
                if (ori < 0 || ori >= 4) {
                    continue;
                }
                const Action a = env->staged_actions[i][t];
                if (a == Action::CR) {
                    flow_sim_ori[static_cast<size_t>(i)] = (ori + 1) % 4;
                } else if (a == Action::CCR) {
                    flow_sim_ori[static_cast<size_t>(i)] = (ori + 3) % 4;
                } else if (a == Action::FW) {
                    const int nl = flow_sim_loc[static_cast<size_t>(i)] + moves[static_cast<size_t>(ori)];
                    if (nl >= 0 && nl < map_size) {
                        flow_front.emplace(nl, i);
                        flow_sim_loc[static_cast<size_t>(i)] = nl;
                    }
                }
            }
        }
    }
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
            // L4: swap-check активен глобально (enable_swap_check) ИЛИ degree-gated
            // (узкая клетка). swap_degree_map==nullptr → byte-identical.
            bool swap_active = cfg.enable_swap_check;
            if (!swap_active && swap_degree_map != nullptr &&
                    curr_loc >= 0 && curr_loc < map_size &&
                    (*swap_degree_map)[static_cast<size_t>(curr_loc)] <= cfg.swap_check_degree) {
                swap_active = true;
            }
            const bool swap_blocked = swap_active &&
                    taken_edge.count(edge_key(next_loc, curr_loc)) > 0;
            // Рычаг 3: flow-order gate — в узкой клетке (degree <= flow_order_degree)
            // уступи, если не plan-order-front целевой клетки (кроме aged агента:
            // blocked >= flow_order_age → обходит гейт против head-of-line deadlock).
            bool flow_blocked = false;
            if (flow_order_active && flow_degree_map != nullptr &&
                    next_loc < static_cast<int>(flow_degree_map->size()) &&
                    (*flow_degree_map)[static_cast<size_t>(next_loc)] <= cfg.flow_order_degree &&
                    blocked[i] < cfg.flow_order_age) {
                const auto pit = flow_front.find(next_loc);
                if (pit != flow_front.end() && pit->second != i) {
                    flow_blocked = true;
                }
            }
            if (cell_blocked || swap_blocked || flow_blocked) {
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
        // EXEC-20: между проходами поднимаем ещё-не-done агентов в начало order
        // (второй шанс STOP'нутым раньше). OFF → byte-identical.
        if (cfg.repromote_stopped && changed) {
            std::stable_partition(order.begin(), order.end(),
                    [&](int agent) { return done[agent] == 0; });
        }
    }
    for (int i = 0; i < n; i++) {
        if (!done[i] && !committed_in_flight[i]) {
            agent_command[i] = ExecutionCommand::STOP;
        }
    }

    // E-track disabling-agents (park_stuck_zone > 0, задача 35): агенты,
    // застрявшие (стагнация ≥ park_stuck_ticks) в «плохой» зоне (застрявших ≥
    // park_stuck_min), получают forced STOP — снижаем плотность попыток, затор
    // рассасывается. Паркуем ТОЛЬКО стоящих не на чьём-либо пути и только
    // FW-попытки: (1) wanted_cells строится из staged-FW ВСЕХ агентов, включая
    // STOP'нутых — в плотном заторе wanter сам STOP именно из-за parked-агента,
    // и yield по одним GO замораживал всю карту навсегда (all-STOP фикспойнт:
    // GO-агентов нет → исключений нет → освобождения нет; наблюдалось 0 задач
    // за 1500т на tunnel-22); (2) не-FW staged front (повороты/W) не паркуем —
    // поворот на месте плотности не добавляет, а его запрет блокирует объезды,
    // которыми затор и рассасывается. Исключение mid-primitive/in-flight
    // (committed_in_flight — тормозить нельзя) сохраняется. Глобальный-затор
    // предохранитель: если ВСЕ зоны плохие, парковка не может помочь (потоку
    // некуда стекать), а подавление движения замораживает карту (на simple-7
    // и малых zone-сетках наблюдался коллапс до 2-3 задач) — блок пропускается.
    // Гарантия живости: парковка пульсирует — не дольше 3×park_stuck_ticks
    // подряд, затем принудительное окно свободы той же длины (парковка —
    // абсорбирующее состояние: parked стоит → сосед за ним stuck → зона плохая
    // → все parked навсегда; наблюдалось стохастическое замерзание tunnel-22
    // в 0 задач даже с yield-по-всем-staged). park_stuck_zone=0 (default) →
    // блок пропущен → байт-в-байт.
    {
        const auto &park_cfg = get_config().executor.priority_tpg;
        if (park_cfg.park_stuck_zone > 0) {
            track_park_stagnation(env);
            uint32_t bad_zone_count = 0;
            const uint32_t stuck_min = std::max<uint32_t>(1, park_cfg.park_stuck_min);
            for (const uint32_t zone_stuck : park_zone_count_) {
                if (zone_stuck >= stuck_min) {
                    bad_zone_count++;
                }
            }
            const bool global_jam = !park_zone_count_.empty()
                    && bad_zone_count >= park_zone_count_.size();
            std::unordered_set<int> wanted_cells;
            wanted_cells.reserve(static_cast<size_t>(n));
            for (int i = 0; i < n; i++) {
                if (i >= static_cast<int>(env->staged_actions.size()) ||
                        env->staged_actions[i].empty() ||
                        env->staged_actions[i].front() != Action::FW) {
                    continue;
                }
                const State &s = env->system_states[i];
                if (s.orientation >= 0 && s.orientation < 4) {
                    wanted_cells.insert(s.location + moves[s.orientation]);
                }
            }
            if (park_hold_.size() != static_cast<size_t>(n)) {
                park_hold_.assign(static_cast<size_t>(n), 0);
            }
            const int32_t hold_cap =
                    3 * static_cast<int32_t>(std::max<uint32_t>(1, park_cfg.park_stuck_ticks));
            std::vector<char> parked_now(static_cast<size_t>(n), 0);
            for (int i = 0; !global_jam && i < n; i++) {
                if (committed_in_flight[i]) {
                    continue;
                }
                if (park_hold_[static_cast<size_t>(i)] < 0) {
                    continue;
                }
                if (park_hold_[static_cast<size_t>(i)] >= hold_cap) {
                    park_hold_[static_cast<size_t>(i)] = -hold_cap;
                    continue;
                }
                if (i >= static_cast<int>(park_stagnation_.size()) ||
                        park_stagnation_[i] < park_cfg.park_stuck_ticks) {
                    continue;
                }
                if (i >= static_cast<int>(env->staged_actions.size()) ||
                        env->staged_actions[i].empty() ||
                        env->staged_actions[i].front() != Action::FW) {
                    continue;
                }
                const int loc = env->system_states[i].location;
                if (!park_zone_bad(loc)) {
                    continue;
                }
                if (wanted_cells.count(loc) != 0) {
                    continue;
                }
                agent_command[i] = ExecutionCommand::STOP;
                parked_now[static_cast<size_t>(i)] = 1;
            }
            for (int i = 0; i < n; i++) {
                if (parked_now[static_cast<size_t>(i)] != 0) {
                    park_hold_[static_cast<size_t>(i)]++;
                } else if (park_hold_[static_cast<size_t>(i)] < 0) {
                    park_hold_[static_cast<size_t>(i)]++;
                } else {
                    park_hold_[static_cast<size_t>(i)] = 0;
                }
            }
        }
    }

    // E-track disabling-agents, вариант «квота по близости к финишу»
    // (park_top_fraction < 1.0): агенты ранжируются по остаточной дистанции
    // до выполнения задачи (HM-дистанция до первого waypoint
    // env->goal_locations + манхэттен по цепочке остальных waypoint'ов —
    // HM-rows для хвостовых целей не гарантированы), топ ceil(f·N)
    // ближайших ходят, остальные получают forced STOP. Исключения — как у
    // park_stuck: committed_in_flight (тормозить нельзя) и не-FW staged
    // front (поворот плотности не добавляет, его запрет блокирует объезды)
    // не трогаем. «Толкают — уступи» транзитивно по всему staged-окну и
    // goal-клеткам активных (см. комментарий у замыкания ниже). All-STOP
    // фикспойнт невозможен по построению — активные не паркуются никогда.
    // park_top_fraction >= 1.0 (default) → блок пропущен → байт-в-байт.
    {
        const auto &park_cfg = get_config().executor.priority_tpg;
        if (park_cfg.park_top_fraction < 1.0 && n > 0) {
            if (park_cfg.park_top_stuck > 0) {
                track_park_stagnation(env);
            }
            constexpr int64_t kNoGoalDistance = std::numeric_limits<int64_t>::max() / 4;
            std::vector<int64_t> remaining_dist(static_cast<size_t>(n), kNoGoalDistance);
            for (int i = 0; i < n; i++) {
                if (i >= static_cast<int>(env->goal_locations.size()) ||
                        env->goal_locations[i].empty()) {
                    continue;
                }
                const auto &goals = env->goal_locations[i];
                int64_t total = distance_to_goal(env->system_states[i].location,
                        goals.front().first, env->cols, park_cfg.use_hm_distance);
                for (size_t k = 1; k < goals.size(); k++) {
                    total += manhattan_dist(goals[k - 1].first, goals[k].first, env->cols);
                }
                remaining_dist[static_cast<size_t>(i)] = total;
            }
            std::vector<int> ranked(static_cast<size_t>(n));
            std::iota(ranked.begin(), ranked.end(), 0);
            const int active_count = std::clamp(
                    static_cast<int>(std::ceil(park_cfg.park_top_fraction * n)), 1, n);
            std::nth_element(ranked.begin(), ranked.begin() + (active_count - 1), ranked.end(),
                    [&](const int lhs, const int rhs) {
                        if (remaining_dist[static_cast<size_t>(lhs)] !=
                                remaining_dist[static_cast<size_t>(rhs)]) {
                            return remaining_dist[static_cast<size_t>(lhs)] <
                                    remaining_dist[static_cast<size_t>(rhs)];
                        }
                        return lhs < rhs;
                    });
            std::vector<char> movable(static_cast<size_t>(n), 0);
            for (int rank = 0; rank < active_count; rank++) {
                movable[static_cast<size_t>(ranked[rank])] = 1;
            }

            const int map_size = static_cast<int>(env->map.size());
            std::vector<int> loc_to_agent(static_cast<size_t>(map_size), -1);
            for (int i = 0; i < n; i++) {
                const int loc = env->system_states[i].location;
                if (loc >= 0 && loc < map_size && loc_to_agent[static_cast<size_t>(loc)] == -1) {
                    loc_to_agent[static_cast<size_t>(loc)] = i;
                }
            }

            // «Толкают — уступи» через ВСЁ staged-окно, а не только front:
            // первый orz-свип (front-only push) дал 100% stuck за 500 тиков —
            // разморозка ползла 1 клетка/тик, конвои умирали, а parked-тела на
            // чужих goal-клетках блокировали финиш навсегда. Wanted активного =
            // все клетки его staged-окна (симуляция loc/ori по CR/CCR/FW) +
            // его goal-клетка; occupant wanted-клетки размораживается и
            // добавляет СВОЁ окно (ему теперь тоже надо уехать) — транзитивное
            // замыкание по «должен двигаться». Паркуется только тот, кто не
            // стоит ни на чьём пути/голе.
            const auto unfreeze_occupant = [&](const int cell,
                                                   std::vector<int> &frontier) {
                if (cell < 0 || cell >= map_size) {
                    return;
                }
                const int occupant = loc_to_agent[static_cast<size_t>(cell)];
                if (occupant >= 0 && movable[static_cast<size_t>(occupant)] == 0) {
                    movable[static_cast<size_t>(occupant)] = 1;
                    frontier.push_back(occupant);
                }
            };
            std::vector<char> quota_active = movable;
            std::vector<int> push_frontier;
            push_frontier.reserve(static_cast<size_t>(n));
            for (int i = 0; i < n; i++) {
                if (movable[static_cast<size_t>(i)] != 0) {
                    push_frontier.push_back(i);
                }
            }
            while (!push_frontier.empty()) {
                const int pusher = push_frontier.back();
                push_frontier.pop_back();
                const State &pusher_state = env->system_states[pusher];
                int sim_loc = pusher_state.location;
                int sim_ori = pusher_state.orientation;
                if (sim_ori >= 0 && sim_ori < 4 &&
                        pusher < static_cast<int>(env->staged_actions.size())) {
                    for (const Action staged_act : env->staged_actions[pusher]) {
                        if (staged_act == Action::CR) {
                            sim_ori = (sim_ori + 1) % 4;
                        } else if (staged_act == Action::CCR) {
                            sim_ori = (sim_ori + 3) % 4;
                        } else if (staged_act == Action::FW) {
                            sim_loc += moves[sim_ori];
                            if (sim_loc < 0 || sim_loc >= map_size) {
                                break;
                            }
                            unfreeze_occupant(sim_loc, push_frontier);
                        }
                    }
                }
                if (quota_active[static_cast<size_t>(pusher)] != 0 &&
                        pusher < static_cast<int>(env->goal_locations.size()) &&
                        !env->goal_locations[pusher].empty()) {
                    unfreeze_occupant(env->goal_locations[pusher].front().first, push_frontier);
                }
            }

            // Пульс живости (park_top_hold > 0): parked не дольше hold тиков
            // подряд, затем окно свободы той же длины. 0 = без пульса
            // (замыкание по wanted — основная защита от фриза).
            const int32_t quota_hold_cap = static_cast<int32_t>(park_cfg.park_top_hold);
            if (park_top_hold_.size() != static_cast<size_t>(n)) {
                park_top_hold_.assign(static_cast<size_t>(n), 0);
            }
            std::vector<char> quota_parked_now(static_cast<size_t>(n), 0);
            for (int i = 0; i < n; i++) {
                if (movable[static_cast<size_t>(i)] != 0 || committed_in_flight[i]) {
                    continue;
                }
                if (i >= static_cast<int>(env->staged_actions.size()) ||
                        env->staged_actions[i].empty() ||
                        env->staged_actions[i].front() != Action::FW) {
                    continue;
                }
                if (park_cfg.park_top_stuck > 0 &&
                        (i >= static_cast<int>(park_stagnation_.size()) ||
                                park_stagnation_[i] < park_cfg.park_top_stuck)) {
                    continue;
                }
                if (quota_hold_cap > 0) {
                    if (park_top_hold_[static_cast<size_t>(i)] < 0) {
                        continue;
                    }
                    if (park_top_hold_[static_cast<size_t>(i)] >= quota_hold_cap) {
                        park_top_hold_[static_cast<size_t>(i)] = -quota_hold_cap;
                        continue;
                    }
                }
                agent_command[i] = ExecutionCommand::STOP;
                quota_parked_now[static_cast<size_t>(i)] = 1;
            }
            if (quota_hold_cap > 0) {
                for (int i = 0; i < n; i++) {
                    if (quota_parked_now[static_cast<size_t>(i)] != 0) {
                        park_top_hold_[static_cast<size_t>(i)]++;
                    } else if (park_top_hold_[static_cast<size_t>(i)] < 0) {
                        park_top_hold_[static_cast<size_t>(i)]++;
                    } else {
                        park_top_hold_[static_cast<size_t>(i)] = 0;
                    }
                }
            }
        }
    }

    // AISLE ADMISSION METERING (E-track spacing-клапан, задача execution-5):
    // держим агента на ШИРОКОЙ junction-клетке, если его FW-вход ведёт в УЗКИЙ
    // насыщенный aisle — тело остаётся ПОЗАДИ затора на валидной клетке (не
    // парит в трубе/на чужой goal, чем убивался park_top_fraction). Триггер
    // локальный (occupancy forward-сегмента), не глобальный ранг → само-
    // затухает при спаде плотности. Блок ПОСЛЕ fixpoint/park и ДО построения
    // intended (ниже) → downgrade GO→STOP корректно превращается в W и
    // финализируется predict_resolve. saturation=0 (default) → пропуск,
    // byte-identical.
    {
        const auto &meter_cfg = get_config().executor.priority_tpg;
        if (meter_cfg.aisle_meter_saturation > 0 && n > 0) {
            const std::vector<uint8_t> &degree = cell_degree_cache(env);
            const int meter_map_size = static_cast<int>(env->map.size());
            std::vector<uint8_t> occupancy(static_cast<size_t>(meter_map_size), 0);
            for (int i = 0; i < n; i++) {
                const int loc = env->system_states[i].location;
                if (loc >= 0 && loc < meter_map_size &&
                        occupancy[static_cast<size_t>(loc)] < 255) {
                    occupancy[static_cast<size_t>(loc)]++;
                }
            }
            std::vector<char> is_goal_cell(static_cast<size_t>(meter_map_size), 0);
            for (int i = 0; i < n; i++) {
                if (i < static_cast<int>(env->goal_locations.size()) &&
                        !env->goal_locations[i].empty()) {
                    const int goal = env->goal_locations[i].front().first;
                    if (goal >= 0 && goal < meter_map_size) {
                        is_goal_cell[static_cast<size_t>(goal)] = 1;
                    }
                }
            }
            const int meter_cols = env->cols;
            const int narrow_degree = cfg.flow_gate_degree;
            const int lookahead = std::max(1, meter_cfg.aisle_meter_lookahead);
            const int cap_pct = meter_cfg.aisle_meter_cap_pct;
            const int held_cap = (cap_pct > 0) ? std::max(1, cap_pct * n / 100) : n;
            const int32_t meter_hold_cap = meter_cfg.aisle_meter_hold;
            if (meter_hold_cap > 0 &&
                    aisle_meter_hold_.size() != static_cast<size_t>(n)) {
                aisle_meter_hold_.assign(static_cast<size_t>(n), 0);
            }
            std::vector<char> metered_now(static_cast<size_t>(n), 0);
            int held_count = 0;
            for (const int i : order) {
                if (held_count >= held_cap) {
                    break;
                }
                if (agent_command[i] != ExecutionCommand::GO) {
                    continue;
                }
                if (committed_in_flight[i]) {
                    continue;
                }
                if (i >= static_cast<int>(env->staged_actions.size()) ||
                        env->staged_actions[i].empty() ||
                        env->staged_actions[i].front() != Action::FW) {
                    continue;
                }
                const int curr_loc = env->system_states[i].location;
                const int curr_ori = env->system_states[i].orientation;
                if (curr_loc < 0 || curr_loc >= meter_map_size ||
                        curr_ori < 0 || curr_ori >= 4) {
                    continue;
                }
                if (degree[static_cast<size_t>(curr_loc)] <= narrow_degree) {
                    continue;
                }
                if (is_goal_cell[static_cast<size_t>(curr_loc)] != 0) {
                    continue;
                }
                const int step = moves[static_cast<size_t>(curr_ori)];
                const int next_loc = curr_loc + step;
                if (next_loc < 0 || next_loc >= meter_map_size ||
                        env->map[static_cast<size_t>(next_loc)] != 0) {
                    continue;
                }
                if (degree[static_cast<size_t>(next_loc)] > narrow_degree) {
                    continue;
                }
                if (i < static_cast<int>(env->goal_locations.size()) &&
                        !env->goal_locations[i].empty() &&
                        env->goal_locations[i].front().first == next_loc) {
                    continue;
                }
                const bool horizontal = (curr_ori == 0 || curr_ori == 2);
                int segment_len = 0;
                int occupied = 0;
                int probe = curr_loc;
                for (int c = 0; c < lookahead; c++) {
                    const int prev = probe;
                    probe += step;
                    if (probe < 0 || probe >= meter_map_size ||
                            env->map[static_cast<size_t>(probe)] != 0) {
                        break;
                    }
                    if (horizontal && meter_cols > 0 &&
                            probe / meter_cols != prev / meter_cols) {
                        break;
                    }
                    if (degree[static_cast<size_t>(probe)] > narrow_degree) {
                        break;
                    }
                    segment_len++;
                    if (occupancy[static_cast<size_t>(probe)] > 0) {
                        occupied++;
                    }
                }
                if (segment_len <= 0) {
                    continue;
                }
                const bool saturated =
                        (occupied * 100 >= meter_cfg.aisle_meter_saturation * segment_len);
                if (!saturated) {
                    continue;
                }
                if (meter_hold_cap > 0) {
                    if (aisle_meter_hold_[static_cast<size_t>(i)] < 0) {
                        continue;
                    }
                    if (aisle_meter_hold_[static_cast<size_t>(i)] >= meter_hold_cap) {
                        aisle_meter_hold_[static_cast<size_t>(i)] = -meter_hold_cap;
                        continue;
                    }
                }
                agent_command[i] = ExecutionCommand::STOP;
                metered_now[static_cast<size_t>(i)] = 1;
                held_count++;
            }
            if (meter_hold_cap > 0) {
                for (int i = 0; i < n; i++) {
                    if (metered_now[static_cast<size_t>(i)] != 0) {
                        aisle_meter_hold_[static_cast<size_t>(i)]++;
                    } else if (aisle_meter_hold_[static_cast<size_t>(i)] < 0) {
                        aisle_meter_hold_[static_cast<size_t>(i)]++;
                    } else {
                        aisle_meter_hold_[static_cast<size_t>(i)] = 0;
                    }
                }
            }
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
    // Рычаг 2: резолвим swept-collision конфликты в priority-order (committed-in-
    // flight, затем near-goal desc) — near-goal выигрывают остаточные конфликты
    // вместо id-order. Результат collision-free при любом порядке. flag off (default)
    // → id-order byte-identical.
    if (cfg.finalizer_priority_order && n > 0) {
        std::vector<int> finalizer_order(static_cast<size_t>(n));
        std::iota(finalizer_order.begin(), finalizer_order.end(), 0);
        std::stable_sort(finalizer_order.begin(), finalizer_order.end(),
                [&](const int lhs, const int rhs) {
                    const bool committed_lhs = committed_in_flight[lhs] != 0;
                    const bool committed_rhs = committed_in_flight[rhs] != 0;
                    if (committed_lhs != committed_rhs) {
                        return committed_lhs;
                    }
                    if (priorities[lhs] != priorities[rhs]) {
                        return priorities[lhs] > priorities[rhs];
                    }
                    return lhs < rhs;
                });
        predict_resolve(env, env->system_states, intended, chose_requested, &finalizer_order);
    } else {
        predict_resolve(env, env->system_states, intended, chose_requested);
    }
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


// Стагнация позиций между тиками (по env->system_timestep: next_command
// вызывается каждый тик, но перестрахуемся от повторов) + per-zone счёт
// застрявших. Зеркало scheduler-версии (topk track_stagnation), но на
// executor-стороне: целей нет, сигнал — только позиции.
void PriorityTpgExecutor::track_park_stagnation(SharedEnvironment *env) {
    const auto &park_cfg = get_config().executor.priority_tpg;
    const int n = env->num_of_agents;
    if (static_cast<int>(park_prev_loc_.size()) != n) {
        park_prev_loc_.assign(static_cast<size_t>(n), -1);
        park_stagnation_.assign(static_cast<size_t>(n), 0);
        park_last_timestep_ = env->system_timestep;
        for (int i = 0; i < n; i++) {
            park_prev_loc_[static_cast<size_t>(i)] = env->system_states[i].location;
        }
        park_zone_count_.clear();
        return;
    }
    if (env->system_timestep > park_last_timestep_) {
        const uint32_t tick_delta = static_cast<uint32_t>(std::min(
                env->system_timestep - park_last_timestep_, 1000));
        for (int i = 0; i < n; i++) {
            const int loc = env->system_states[i].location;
            if (loc == park_prev_loc_[static_cast<size_t>(i)]) {
                const uint64_t grown =
                        static_cast<uint64_t>(park_stagnation_[static_cast<size_t>(i)])
                        + tick_delta;
                park_stagnation_[static_cast<size_t>(i)] = static_cast<uint32_t>(
                        std::min<uint64_t>(grown, std::numeric_limits<uint32_t>::max()));
            } else {
                park_stagnation_[static_cast<size_t>(i)] = 0;
                park_prev_loc_[static_cast<size_t>(i)] = loc;
            }
        }
        park_last_timestep_ = env->system_timestep;
    }

    park_map_cols_ = static_cast<uint32_t>(env->cols);
    const uint32_t map_rows = static_cast<uint32_t>(env->rows);
    const uint32_t zone = park_cfg.park_stuck_zone;
    if (park_map_cols_ == 0 || map_rows == 0 || zone == 0) {
        park_zone_count_.clear();
        return;
    }
    park_zone_grid_cols_ = (park_map_cols_ + zone - 1) / zone;
    const uint32_t zone_rows = (map_rows + zone - 1) / zone;
    park_zone_count_.assign(static_cast<size_t>(park_zone_grid_cols_) * zone_rows, 0);
    const uint32_t stuck_ticks = std::max<uint32_t>(1, park_cfg.park_stuck_ticks);
    for (int i = 0; i < n; i++) {
        if (park_stagnation_[static_cast<size_t>(i)] < stuck_ticks) {
            continue;
        }
        const int loc = park_prev_loc_[static_cast<size_t>(i)];
        if (loc < 0) {
            continue;
        }
        const uint32_t zone_row = (static_cast<uint32_t>(loc) / park_map_cols_) / zone;
        const uint32_t zone_col = (static_cast<uint32_t>(loc) % park_map_cols_) / zone;
        park_zone_count_[static_cast<size_t>(zone_row) * park_zone_grid_cols_ + zone_col]++;
    }
}


bool PriorityTpgExecutor::park_zone_bad(int location) const {
    const auto &park_cfg = get_config().executor.priority_tpg;
    if (park_zone_count_.empty() || location < 0 || park_map_cols_ == 0 ||
            park_cfg.park_stuck_zone == 0) {
        return false;
    }
    const uint32_t zone = park_cfg.park_stuck_zone;
    const uint32_t zone_row = (static_cast<uint32_t>(location) / park_map_cols_) / zone;
    const uint32_t zone_col = (static_cast<uint32_t>(location) % park_map_cols_) / zone;
    const size_t index = static_cast<size_t>(zone_row) * park_zone_grid_cols_ + zone_col;
    if (index >= park_zone_count_.size()) {
        return false;
    }
    return park_zone_count_[index] >= std::max<uint32_t>(1, park_cfg.park_stuck_min);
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
