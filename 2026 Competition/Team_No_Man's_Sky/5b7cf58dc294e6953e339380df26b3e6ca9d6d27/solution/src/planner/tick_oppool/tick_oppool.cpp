#include <planner/tick_oppool/tick_oppool.hpp>

#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/map.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <numeric>
#include <queue>
#include <sstream>
#include <unordered_map>


namespace straple {
namespace {

int log_level() {
    static int level = []() {
        const char *p = std::getenv("LORR_TICK_OPPOOL_LOG");
        if (p == nullptr || p[0] == '\0') return 0;
        return std::atoi(p);
    }();
    return level;
}

char action_to_char(uint32_t a) {
    switch (static_cast<ActionType>(a)) {
        case ActionType::FORWARD: return 'F';
        case ActionType::ROTATE: return 'R';
        case ActionType::COUNTER_ROTATE: return 'C';
        case ActionType::WAIT: return 'W';
        default: return '?';
    }
}

// Bit layout для key:
//   node      32 bits
//   tick      6 bits   (0..63 — хватает для T_max до 60)
//   primitive 2 bits   (FREE/F/R_CW/R_CCW)
//   progress  4 bits   (0..15 — duration обычно ≤ 10)
//   blocker  20 bits   (agent id или 0xFFFFF = none)
uint64_t make_state_key(uint32_t node, uint32_t tick, uint32_t primitive,
                         uint32_t progress, uint32_t blocker) {
    return (static_cast<uint64_t>(node) << 32) |
           (static_cast<uint64_t>(tick & 0x3F) << 26) |
           (static_cast<uint64_t>(primitive & 0x3) << 24) |
           (static_cast<uint64_t>(progress & 0xF) << 20) |
           (static_cast<uint64_t>(blocker & 0xFFFFF) << 0);
}

constexpr uint32_t kBlockerNone = 0xFFFFF;
constexpr uint32_t kBlockerMulti = 0xFFFFE;

uint32_t encode_blocker(uint32_t robot_id) {
    if (robot_id == TICK_OPPOOL::kNoOwner) {
        return kBlockerNone;
    }
    return robot_id & 0xFFFFF;
}

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// Per-tick stats для TICK_OPPOOL. Активация: LORR_OPPOOL_STATS=1.
// Per-tick одна строка в stderr [oppool_stats] + cross-call summary
// [oppool_stats_TOTAL] каждые 100 calls + atexit.
struct OPPoolStats {
    // Header (per-tick).
    int64_t sim_tick = -1;
    uint32_t n_agents = 0;
    int wall_ms = 0;
    int budget_ms = 0;

    // Idea 9 in-primitive.
    uint32_t idea9_inprim_reused = 0;
    uint32_t idea9_inprim_skip_target = 0;
    uint32_t idea9_inprim_skip_state = 0;// node/prim/prog mismatch
    uint32_t idea9_inprim_skip_no_path = 0;// shifted path empty
    uint32_t idea9_inprim_skip_conflict = 0;
    uint32_t idea9_inprim_skip_in_delay = 0;
    uint32_t idea9_inprim_skip_free_W = 0;// agent FREE + W action

    // Idea 9 FREE (lite).
    uint32_t idea9_free_reused = 0;
    uint32_t idea9_free_skip_target = 0;
    uint32_t idea9_free_skip_state = 0;
    uint32_t idea9_free_skip_no_path = 0;
    uint32_t idea9_free_skip_W_pad = 0;
    uint32_t idea9_free_skip_no_motion = 0;
    uint32_t idea9_free_skip_consec_cap = 0;
    uint32_t idea9_free_skip_conflict = 0;
    uint32_t idea9_free_skip_in_delay = 0;
    uint32_t idea9_free_skip_in_primitive = 0;

    // Pass-1: in-primitive force-commit.
    uint32_t pass1_force_commits = 0;

    // Pass-2: placeholder reservations.
    uint32_t pass2_placeholders = 0;

    // Pass-3: A* per agent.
    uint32_t pass3_astar_runs = 0;     // try_plan_agent invocations from outer loop
    uint32_t pass3_astar_accepted = 0; // try_plan_agent returned true
    uint32_t pass3_astar_failed = 0;
    uint32_t pass3_force_inprim_soft = 0;// in-primitive fallback (FORCE soft)
    uint32_t pass3_wait_fallback = 0;    // FREE fallback to wait

    // Chain push (recursive try_plan_agent).
    uint32_t chain_push_attempts = 0;
    uint32_t chain_push_accepted = 0;
    uint32_t chain_push_failed = 0;
    uint32_t chain_push_max_depth = 0;
    uint32_t visit_cap_hits = 0;

    // A* metrics aggregated across all try_plan_agent calls in this tick.
    uint64_t astar_expansions_total = 0;
    uint32_t astar_expansions_max = 0;
    uint32_t astar_hit_cap = 0;       // expansions reached kMaxExpansions
    uint32_t astar_hit_deadline = 0;  // exit by get_now() >= end_time_
    uint32_t astar_target_reached = 0;// chain reached target cell
    uint64_t astar_visited_size_total = 0;
    uint32_t astar_visited_size_max = 0;
    uint64_t astar_closed_size_total = 0;
    uint32_t astar_candidates_total = 0;
    uint32_t astar_pad_blocked_skips = 0;

    // Idea 8 deadlock.
    uint32_t force_rotate_all_wait = 0;     // 0/1
    uint32_t force_rotate_per_agent_stuck = 0;// 0/1
    int64_t consec_all_wait_current = 0;

    // Action distribution committed first_action_.
    uint32_t first_F = 0;
    uint32_t first_R = 0;
    uint32_t first_C = 0;
    uint32_t first_W = 0;

    // On-target agents (HM == 0 already at target).
    uint32_t on_target_count = 0;

    // Wall_ms breakdown (microseconds for precision).
    int64_t t_idea9_inprim_us = 0;
    int64_t t_pass1_us = 0;
    int64_t t_idea9_free_us = 0;
    int64_t t_pass2_us = 0;
    int64_t t_pass3_us = 0;
    int64_t t_idea8_us = 0;
    int64_t t_save_state_us = 0;

    void reset() {
        *this = OPPoolStats{};
    }
};

inline OPPoolStats &oppool_stats() {
    static OPPoolStats inst;
    return inst;
}

inline bool oppool_stats_enabled() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        const char *p = std::getenv("LORR_OPPOOL_STATS");
        enabled = (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
    }
    return enabled;
}

// Cross-call accumulator для summary.
struct OPPoolStatsAccum {
    uint64_t calls = 0;
    uint64_t sum_n_agents = 0;
    int64_t sum_wall_ms = 0;
    int64_t max_wall_ms = 0;

    uint64_t sum_idea9_inprim_reused = 0;
    uint64_t sum_idea9_inprim_skip_total = 0;
    uint64_t sum_idea9_free_reused = 0;
    uint64_t sum_idea9_free_skip_total = 0;

    uint64_t sum_pass1_force_commits = 0;
    uint64_t sum_pass3_astar_runs = 0;
    uint64_t sum_pass3_astar_accepted = 0;
    uint64_t sum_pass3_astar_failed = 0;
    uint64_t sum_pass3_wait_fallback = 0;
    uint64_t sum_pass3_force_inprim_soft = 0;

    uint64_t sum_chain_attempts = 0;
    uint64_t sum_chain_accepted = 0;
    uint32_t max_chain_depth = 0;
    uint64_t sum_visit_cap_hits = 0;

    uint64_t sum_astar_expansions = 0;
    uint64_t sum_astar_hit_cap = 0;
    uint64_t sum_astar_hit_deadline = 0;
    uint64_t sum_astar_target_reached = 0;
    uint32_t max_astar_expansions = 0;

    uint64_t sum_force_rotate_all_wait = 0;
    uint64_t sum_force_rotate_per_agent = 0;

    uint64_t sum_first_F = 0;
    uint64_t sum_first_R = 0;
    uint64_t sum_first_C = 0;
    uint64_t sum_first_W = 0;

    int64_t sum_t_idea9_inprim_us = 0;
    int64_t sum_t_pass1_us = 0;
    int64_t sum_t_idea9_free_us = 0;
    int64_t sum_t_pass2_us = 0;
    int64_t sum_t_pass3_us = 0;
    int64_t sum_t_idea8_us = 0;
    int64_t sum_t_save_state_us = 0;
};

inline OPPoolStatsAccum &oppool_stats_accum() {
    static OPPoolStatsAccum inst;
    return inst;
}

void oppool_stats_emit_summary(const OPPoolStatsAccum &a) {
    if (a.calls == 0) return;
    const double avg_n = static_cast<double>(a.sum_n_agents) / a.calls;
    const double avg_wall = static_cast<double>(a.sum_wall_ms) / a.calls;
    const double astar_avg_exp = (a.sum_pass3_astar_runs > 0)
            ? static_cast<double>(a.sum_astar_expansions) / a.sum_pass3_astar_runs
            : 0.0;
    const double idea9_inprim_rate = (a.sum_idea9_inprim_reused + a.sum_idea9_inprim_skip_total > 0)
            ? static_cast<double>(a.sum_idea9_inprim_reused) /
                    (a.sum_idea9_inprim_reused + a.sum_idea9_inprim_skip_total)
            : 0.0;
    const double idea9_free_rate = (a.sum_idea9_free_reused + a.sum_idea9_free_skip_total > 0)
            ? static_cast<double>(a.sum_idea9_free_reused) /
                    (a.sum_idea9_free_reused + a.sum_idea9_free_skip_total)
            : 0.0;
    const double chain_accept_rate = (a.sum_chain_attempts > 0)
            ? static_cast<double>(a.sum_chain_accepted) / a.sum_chain_attempts
            : 0.0;
    const uint64_t total_actions = a.sum_first_F + a.sum_first_R + a.sum_first_C + a.sum_first_W;
    const double F_pct = total_actions > 0 ? 100.0 * a.sum_first_F / total_actions : 0;
    const double R_pct = total_actions > 0 ? 100.0 * a.sum_first_R / total_actions : 0;
    const double C_pct = total_actions > 0 ? 100.0 * a.sum_first_C / total_actions : 0;
    const double W_pct = total_actions > 0 ? 100.0 * a.sum_first_W / total_actions : 0;
    LOG(PLAN, DEBUG,
            "[oppool_stats_TOTAL] calls=", a.calls, " n_avg=", avg_n, " wall_avg_ms=", avg_wall,
            " wall_max_ms=", a.max_wall_ms,
            " astar_runs=", a.sum_pass3_astar_runs, " astar_exp_avg=", astar_avg_exp,
            " astar_exp_max=", a.max_astar_expansions, " astar_hit_cap=", a.sum_astar_hit_cap,
            " astar_hit_deadline=", a.sum_astar_hit_deadline,
            " astar_target_reached=", a.sum_astar_target_reached,
            " idea9_inprim_reused=", a.sum_idea9_inprim_reused, " rate=", idea9_inprim_rate,
            " idea9_free_reused=", a.sum_idea9_free_reused, " rate=", idea9_free_rate,
            " pass1_force=", a.sum_pass1_force_commits, " pass3_accepted=", a.sum_pass3_astar_accepted,
            " pass3_failed=", a.sum_pass3_astar_failed, " pass3_wait_fb=", a.sum_pass3_wait_fallback,
            " pass3_force_inprim_soft=", a.sum_pass3_force_inprim_soft,
            " chain_attempts=", a.sum_chain_attempts, " chain_accepted=", a.sum_chain_accepted,
            " chain_rate=", chain_accept_rate, " chain_max_depth=", a.max_chain_depth,
            " visit_cap_hits=", a.sum_visit_cap_hits,
            " force_rot_all_wait=", a.sum_force_rotate_all_wait,
            " force_rot_per_agent=", a.sum_force_rotate_per_agent,
            " first_F=", F_pct, "% R=", R_pct, "% C=", C_pct, "% W=", W_pct, "%",
            " t_us_avg: idea9_inprim=", static_cast<double>(a.sum_t_idea9_inprim_us) / a.calls,
            " pass1=", static_cast<double>(a.sum_t_pass1_us) / a.calls,
            " idea9_free=", static_cast<double>(a.sum_t_idea9_free_us) / a.calls,
            " pass2=", static_cast<double>(a.sum_t_pass2_us) / a.calls,
            " pass3=", static_cast<double>(a.sum_t_pass3_us) / a.calls,
            " idea8=", static_cast<double>(a.sum_t_idea8_us) / a.calls,
            " save=", static_cast<double>(a.sum_t_save_state_us) / a.calls);
}

void oppool_stats_emit_tick(const OPPoolStats &s) {
    LOG(PLAN, DEBUG,
            "[oppool_stats] t=", s.sim_tick, " n=", s.n_agents, " wall_ms=", s.wall_ms,
            " budget=", s.budget_ms,
            " idea9_inprim=", s.idea9_inprim_reused, "/",
            (s.idea9_inprim_skip_target + s.idea9_inprim_skip_state + s.idea9_inprim_skip_no_path +
             s.idea9_inprim_skip_conflict + s.idea9_inprim_skip_in_delay + s.idea9_inprim_skip_free_W),
            " idea9_free=", s.idea9_free_reused, "/",
            (s.idea9_free_skip_target + s.idea9_free_skip_state + s.idea9_free_skip_no_path +
             s.idea9_free_skip_W_pad + s.idea9_free_skip_no_motion + s.idea9_free_skip_consec_cap +
             s.idea9_free_skip_conflict + s.idea9_free_skip_in_delay + s.idea9_free_skip_in_primitive),
            " pass1=", s.pass1_force_commits, " pass2=", s.pass2_placeholders,
            " pass3_a=", s.pass3_astar_accepted, "/", s.pass3_astar_runs,
            " pass3_wfb=", s.pass3_wait_fallback, " pass3_forceip=", s.pass3_force_inprim_soft,
            " chain=", s.chain_push_accepted, "/", s.chain_push_attempts,
            " depth=", s.chain_push_max_depth, " visit_cap=", s.visit_cap_hits,
            " astar_exp_total=", s.astar_expansions_total, " max=", s.astar_expansions_max,
            " hit_cap=", s.astar_hit_cap, " hit_dl=", s.astar_hit_deadline,
            " tgt_reached=", s.astar_target_reached, " cands_total=", s.astar_candidates_total,
            " force_rot=", s.force_rotate_all_wait, "/", s.force_rotate_per_agent_stuck,
            " consec_W=", s.consec_all_wait_current,
            " F=", s.first_F, " R=", s.first_R, " C=", s.first_C, " W=", s.first_W,
            " on_tgt=", s.on_target_count,
            " t_us[i9ip=", s.t_idea9_inprim_us, " p1=", s.t_pass1_us, " i9f=", s.t_idea9_free_us,
            " p2=", s.t_pass2_us, " p3=", s.t_pass3_us, " i8=", s.t_idea8_us,
            " sv=", s.t_save_state_us, "]");
}

void oppool_stats_absorb(OPPoolStatsAccum &a, const OPPoolStats &s) {
    a.calls++;
    a.sum_n_agents += s.n_agents;
    a.sum_wall_ms += s.wall_ms;
    if (s.wall_ms > a.max_wall_ms) a.max_wall_ms = s.wall_ms;

    a.sum_idea9_inprim_reused += s.idea9_inprim_reused;
    a.sum_idea9_inprim_skip_total += (s.idea9_inprim_skip_target + s.idea9_inprim_skip_state +
            s.idea9_inprim_skip_no_path + s.idea9_inprim_skip_conflict +
            s.idea9_inprim_skip_in_delay + s.idea9_inprim_skip_free_W);
    a.sum_idea9_free_reused += s.idea9_free_reused;
    a.sum_idea9_free_skip_total += (s.idea9_free_skip_target + s.idea9_free_skip_state +
            s.idea9_free_skip_no_path + s.idea9_free_skip_W_pad +
            s.idea9_free_skip_no_motion + s.idea9_free_skip_consec_cap +
            s.idea9_free_skip_conflict + s.idea9_free_skip_in_delay +
            s.idea9_free_skip_in_primitive);

    a.sum_pass1_force_commits += s.pass1_force_commits;
    a.sum_pass3_astar_runs += s.pass3_astar_runs;
    a.sum_pass3_astar_accepted += s.pass3_astar_accepted;
    a.sum_pass3_astar_failed += s.pass3_astar_failed;
    a.sum_pass3_wait_fallback += s.pass3_wait_fallback;
    a.sum_pass3_force_inprim_soft += s.pass3_force_inprim_soft;

    a.sum_chain_attempts += s.chain_push_attempts;
    a.sum_chain_accepted += s.chain_push_accepted;
    if (s.chain_push_max_depth > a.max_chain_depth) a.max_chain_depth = s.chain_push_max_depth;
    a.sum_visit_cap_hits += s.visit_cap_hits;

    a.sum_astar_expansions += s.astar_expansions_total;
    a.sum_astar_hit_cap += s.astar_hit_cap;
    a.sum_astar_hit_deadline += s.astar_hit_deadline;
    a.sum_astar_target_reached += s.astar_target_reached;
    if (s.astar_expansions_max > a.max_astar_expansions) a.max_astar_expansions = s.astar_expansions_max;

    a.sum_force_rotate_all_wait += s.force_rotate_all_wait;
    a.sum_force_rotate_per_agent += s.force_rotate_per_agent_stuck;

    a.sum_first_F += s.first_F;
    a.sum_first_R += s.first_R;
    a.sum_first_C += s.first_C;
    a.sum_first_W += s.first_W;

    a.sum_t_idea9_inprim_us += s.t_idea9_inprim_us;
    a.sum_t_pass1_us += s.t_pass1_us;
    a.sum_t_idea9_free_us += s.t_idea9_free_us;
    a.sum_t_pass2_us += s.t_pass2_us;
    a.sum_t_pass3_us += s.t_pass3_us;
    a.sum_t_idea8_us += s.t_idea8_us;
    a.sum_t_save_state_us += s.t_save_state_us;
}

// Chain push depth tracking (mutable static, reset per solve).
inline uint32_t &oppool_chain_depth() {
    static uint32_t inst = 0;
    return inst;
}

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// Op-pool: enumerate все sequence из {F, R, C, W} длины depth БЕЗ
// consecutive 'WW'. Cache per depth (вычисляется один раз).
const std::vector<std::vector<uint8_t>> &get_op_pool(uint32_t depth) {
    static std::unordered_map<uint32_t, std::vector<std::vector<uint8_t>>> cache;
    auto it = cache.find(depth);
    if (it != cache.end()) return it->second;

    const std::array<uint8_t, 4> alphabet = {
            static_cast<uint8_t>(ActionType::FORWARD),
            static_cast<uint8_t>(ActionType::ROTATE),
            static_cast<uint8_t>(ActionType::COUNTER_ROTATE),
            static_cast<uint8_t>(ActionType::WAIT),
    };
    const uint8_t W = static_cast<uint8_t>(ActionType::WAIT);

    std::vector<std::vector<uint8_t>> pool;
    uint64_t total = 1;
    for (uint32_t i = 0; i < depth; i++) total *= alphabet.size();
    pool.reserve(total);

    std::vector<uint8_t> op(depth);
    for (uint64_t i = 0; i < total; i++) {
        uint64_t code = i;
        bool has_ww = false;
        uint8_t prev = 0;
        bool prev_init = false;
        for (uint32_t pos = 0; pos < depth; pos++) {
            const uint8_t a = alphabet[code & 0x3];
            code >>= 2;
            op[pos] = a;
            if (prev_init && prev == W && a == W) {
                has_ww = true;
                break;
            }
            prev = a;
            prev_init = true;
        }
        if (!has_ww) pool.push_back(op);
    }
    auto [insIt, _] = cache.emplace(depth, std::move(pool));
    return insIt->second;
}

extern "C" void oppool_stats_atexit_dump() {
    if (oppool_stats_enabled()) {
        oppool_stats_emit_summary(oppool_stats_accum());
        std::fflush(stderr);
    }
}

struct OPPoolStatsAtExitRegistrar {
    OPPoolStatsAtExitRegistrar() {
        std::atexit(oppool_stats_atexit_dump);
    }
};
static OPPoolStatsAtExitRegistrar g_oppool_stats_registrar;

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// Persistent state между solve()-calls для inheritance (Idea 1 lite) +
// incremental plan update (Idea 9). Сохраняется paths_[r] + first_action_[r]
// после solve(). На следующем тике, если tick advance = 1 и n совпадает,
// делаем per-agent shift и validation: clean agents (state matches expected)
// используют сохранённый plan без replan'а, dirty — replan через A*.
struct OPPoolPrevState {
    std::vector<uint32_t> first_action;
    std::vector<uint32_t> cell;
    std::vector<bool> in_primitive;
    std::vector<uint32_t> target;// saved target для detect change → dirty
    std::vector<std::vector<TICK_OPPOOL::Step>> paths;
    int64_t last_tick = -2;
    int64_t last_n = -1;
    // Deadlock detection (Idea 8): counter ticks подряд когда все non-disabled
    // agents выбрали WAIT. После порога — force rotation одному агенту чтобы
    // разорвать симметричный deadlock.
    int64_t consec_all_wait = 0;
    // Какой agent был принудительно повёрнут последним (для rotation).
    int64_t last_forced_agent = -1;
    // Per-agent consecutive WAIT counter (Idea 8b). Если один agent застрял
    // в W длиной > kPerAgentStuckThreshold пока другие активны — это partial
    // stall. Force-rotate этот agent.
    std::vector<int64_t> consec_wait_per_agent;
    // Per-agent consecutive plan-reuse counter (Idea 9-lite). Если агент
    // подряд переиспользовал prev plan N тиков — forced replan чтобы избежать
    // stale plan deadlock'ов.
    std::vector<int64_t> consec_reuse_per_agent;
};

OPPoolPrevState &oppool_get_prev_state() {
    static OPPoolPrevState inst;
    return inst;
}

int64_t &oppool_get_sim_tick_ref() {
    static int64_t inst = -1;
    return inst;
}

} // namespace

void TICK_OPPOOL::set_sim_tick(int64_t tick) {
    oppool_get_sim_tick_ref() = tick;
}

TICK_OPPOOL::TICK_OPPOOL(Robots &new_robots, TimePoint end_time,
                              const std::vector<uint32_t> &seed)
    : robots_(new_robots), end_time_(end_time) {
    (void)seed;// не используется в base дизайне
    n_ = robots_.size();
    action_cost_ = infer_action_cost();
    tick_depth_ = std::max<uint32_t>(1, get_config().planner.epibt.depth);
    time_slots_ = tick_depth_ * action_cost_;
    if (time_slots_ > 60) {
        time_slots_ = 60;
    }

    init_state();
    init_order();
    init_targets();
}

uint32_t TICK_OPPOOL::infer_action_cost() const {
    int16_t mx = 0;
    for (uint32_t i = 0; i < n_; i++) {
        if (robots_[i].primitive_duration > mx) {
            mx = robots_[i].primitive_duration;
        }
    }
    if (mx <= 0) {
        return 1;
    }
    return static_cast<uint32_t>(mx);
}

uint32_t TICK_OPPOOL::node_cell(uint32_t node) const {
    return get_graph().get_pos(node).get_pos();
}

uint32_t TICK_OPPOOL::hm_dist(uint32_t node, uint32_t target) const {
    if (target == 0) {
        return 0;
    }
    return get_hm().get(node, target);
}

void TICK_OPPOOL::init_state() {
    paths_.assign(n_, {});
    first_action_.assign(n_, static_cast<uint32_t>(ActionType::WAIT));
    visit_count_.assign(n_, 0);
    in_chain_.assign(n_, false);
    skipped_init_.assign(n_, false);
    planned_.assign(n_, false);

    const std::vector<uint32_t> empty_col(time_slots_, kNoOwner);
    used_pos_.assign(get_map().get_size(), empty_col);
    used_edge_.assign(get_graph().get_directed_edges_size(), empty_col);
}

void TICK_OPPOOL::init_order() {
    order_.resize(n_);
    std::iota(order_.begin(), order_.end(), 0u);

    // 1) sort by priority ascending (closer to goal первым — меньше HM distance).
    std::stable_sort(order_.begin(), order_.end(), [&](uint32_t a, uint32_t b) {
        return robots_[a].priority < robots_[b].priority;
    });

    // 2) robot_power_ — близкие к цели имеют высокий power.
    std::vector<int32_t> weight(n_);
    for (uint32_t i = 0; i < n_; i++) {
        weight[order_[i]] = static_cast<int32_t>(i);
    }
    const int32_t max_weight = static_cast<int32_t>(n_) + 1;

    robot_power_.assign(n_, 0.0);
    for (uint32_t r = 0; r < n_; r++) {
        double power = static_cast<double>(max_weight - weight[r]) / max_weight;
        if (robots_[r].is_disable()) {
            power = 0;
        }
        power = power * power;
        robot_power_[r] = power;
    }

    // 3) final order: descending by power.
    std::stable_sort(order_.begin(), order_.end(), [&](uint32_t a, uint32_t b) {
        return std::tie(robot_power_[a], a) > std::tie(robot_power_[b], b);
    });
}

void TICK_OPPOOL::init_targets() {
    targets_.assign(n_, 0);
    for (uint32_t r = 0; r < n_; r++) {
        uint32_t tgt = robots_[r].target;
        // Если agent уже на target cell (== node's cell), task progress
        // happens after Simulator.move(). Bridge task cache отстаёт. Сдвигаем
        // на next waypoint из robots[r].targets, чтобы было куда планировать.
        const uint32_t cur_cell_1based = get_graph().get_pos(robots_[r].node).get_pos();
        if (tgt != 0 && tgt == cur_cell_1based) {
            const auto &seq = robots_[r].targets;
            for (size_t i = 0; i + 1 < seq.size(); i++) {
                if (seq[i] == tgt) {
                    tgt = seq[i + 1];
                    break;
                }
            }
        }
        targets_[r] = tgt;
    }
}

uint32_t TICK_OPPOOL::reservation_owner_pos(uint32_t pos, uint32_t tick) const {
    if (pos == 0 || pos >= used_pos_.size() || tick >= time_slots_) {
        return kNoOwner;
    }
    return used_pos_[pos][tick];
}

uint32_t TICK_OPPOOL::reservation_owner_edge(uint32_t edge, uint32_t tick) const {
    if (edge == 0 || edge >= used_edge_.size() || tick >= time_slots_) {
        return kNoOwner;
    }
    return used_edge_[edge][tick];
}

void TICK_OPPOOL::pad_path_to_horizon(std::vector<Step> &path, uint32_t start_node) const {
    // Macro-edge model: каждый Step занимает step_duration тиков:
    //   * WAIT (primitive=FREE): 1 tick.
    //   * Full primitive (primitive=FREE, action F/R/CCR): d ticks.
    //   * Partial primitive (primitive!=FREE): d-progress ticks.
    // После path считаем cur_tick / cur_node, pad WAIT'ом до T_max.
    const uint32_t d = action_cost_;
    uint32_t cur_tick = 0;
    uint32_t cur_node = start_node;

    for (const Step &s : path) {
        const ActionType act = static_cast<ActionType>(s.action);
        uint32_t step_duration;
        if (s.primitive == kPrimitiveFree && act == ActionType::WAIT) {
            step_duration = 1;
        } else if (s.primitive == kPrimitiveFree) {
            step_duration = d;
        } else {
            step_duration = (s.progress < d) ? (d - s.progress) : 0;
        }
        cur_tick = s.tick + step_duration;

        if (act == ActionType::FORWARD) {
            const uint32_t fn = get_graph().get_to_node(s.node_after,
                    static_cast<uint32_t>(ActionType::FORWARD));
            cur_node = (fn != 0) ? fn : s.node_after;
        } else if (act == ActionType::ROTATE) {
            const uint32_t rn = get_graph().get_to_node(s.node_after,
                    static_cast<uint32_t>(ActionType::ROTATE));
            cur_node = (rn != 0) ? rn : s.node_after;
        } else if (act == ActionType::COUNTER_ROTATE) {
            const uint32_t rn = get_graph().get_to_node(s.node_after,
                    static_cast<uint32_t>(ActionType::COUNTER_ROTATE));
            cur_node = (rn != 0) ? rn : s.node_after;
        } else {
            cur_node = s.node_after;
        }
    }

    // Pad с проверкой conflict: если slot уже owned кем-то — stop.
    const uint32_t cell = node_cell(cur_node);
    while (cur_tick < time_slots_) {
        if (cell < used_pos_.size() && cur_tick < used_pos_[cell].size()) {
            const uint32_t owner = used_pos_[cell][cur_tick];
            if (owner != kNoOwner) {
                break;
            }
        }
        Step s;
        s.action = static_cast<uint32_t>(ActionType::WAIT);
        s.tick = cur_tick;
        s.node_after = cur_node;
        s.primitive = static_cast<uint8_t>(kPrimitiveFree);
        s.progress = 0;
        path.push_back(s);
        cur_tick++;
    }
}

bool TICK_OPPOOL::can_displace(uint32_t r, uint32_t k) const {
    (void)r;// r — текущий displacing agent, но проверка через inheritance_priority_.
    if (k >= n_) {
        return false;
    }
    if (skipped_init_[k]) {
        return false;
    }
    if (in_chain_[k]) {
        return false;
    }
    if (visit_count_[k] >= max_visits_per_solve_) {
        return false;
    }
    // Без priority gating — позволяем любые displacements кроме cycles
    // (защищены in_chain_) и repeated visits (защищены max_visits_per_solve_).
    // Это даёт максимальную flexibility для разрешения symmetric deadlocks.
    (void)inheritance_priority_;
    return true;
}

namespace {

struct OpenEntry {
    int64_t f;
    int64_t g;
    int64_t h;          // heuristic — кеш чтобы не пересчитывать в main loop
    uint64_t state_key;
    uint32_t parent_idx;// индекс в visited
    uint32_t action;
    uint32_t blocker;
    uint32_t node;
    uint32_t tick;
    uint32_t primitive;
    uint32_t progress;
    // Action который был первым в цепочке от start до этого state.
    // Для states с parent_idx=0 (прямые successors start) == action.
    // Для остальных — унаследован от parent. Используется в sort'е candidates
    // для inheritance bias и anti-W tiebreak (Idea 1 + Idea 5).
    uint32_t first_action_in_chain;

    // Deterministic ordering: f, затем state_key (stable bit-layout по
    // node/tick/primitive/progress/blocker). Это убирает зависимость от
    // insertion order в priority_queue для equal-f states.
    bool operator>(const OpenEntry &o) const {
        if (f != o.f) return f > o.f;
        return state_key > o.state_key;
    }
};

struct VisitedRecord {
    uint32_t parent;
    uint32_t action;
    uint32_t node;
    uint32_t cell;          // node_cell(node) — кеш для smart_dist chain walk
    uint32_t tick;
    uint32_t primitive;
    uint32_t progress;
    uint32_t blocker;
    int64_t g;
    uint32_t first_action_in_chain;
};

} // namespace

bool TICK_OPPOOL::try_plan_agent(uint32_t r) {
    if (r >= n_) {
        return false;
    }
    if (robots_[r].is_disable()) {
        if (log_level() >= 3) {
            LOG(PLAN, DEBUG, "[oppool]   r=", r, " disabled, skip");
        }
        return true;
    }
    ASSERT(!in_chain_[r], 950,
           "try_plan_agent invoked for agent r=" + std::to_string(r) +
           " already in chain — caller bug");
    ASSERT(paths_[r].empty(), 951,
           "try_plan_agent invoked for agent r=" + std::to_string(r) +
           " with non-empty paths_[r] — caller forgot remove_path(r)");

    in_chain_[r] = true;
    visit_count_[r]++;

    auto release_chain = [&]() {
        in_chain_[r] = false;
        planned_[r] = true;
    };

    const uint32_t target = targets_[r];
    const uint32_t start_node = robots_[r].node;
    const uint32_t d = action_cost_;

    // In-primitive r — op-pool sequences start from FREE state, не работают
    // для in-primitive. Это всё равно обрабатывается Pass-1 force-commit
    // (skipped_init=true → not reaches here). Defensive return false.
    if (robots_[r].in_forward_primitive() ||
            robots_[r].in_clockwise_rotation_primitive() ||
            robots_[r].in_counter_rotation_primitive()) {
        in_chain_[r] = false;
        return false;
    }

    const uint32_t wait_act = static_cast<uint32_t>(ActionType::WAIT);
    const uint32_t fwd_act = static_cast<uint32_t>(ActionType::FORWARD);
    const uint32_t rot_act = static_cast<uint32_t>(ActionType::ROTATE);
    const uint32_t ccw_act = static_cast<uint32_t>(ActionType::COUNTER_ROTATE);

    // Inline accumulate helpers — без vert_buf/edge_buf, прямо при scanning.
    auto accumulate_pos = [&](uint32_t &cur, uint32_t cell, uint32_t t) -> bool {
        const uint32_t owner = reservation_owner_pos(cell, t);
        if (owner == kNoOwner || owner == r) return true;
        const uint32_t enc = encode_blocker(owner);
        if (cur == kBlockerNone) { cur = enc; return true; }
        if (cur == enc) return true;
        cur = kBlockerMulti;
        return false;
    };
    auto accumulate_edge = [&](uint32_t &cur, uint32_t edge, uint32_t t) -> bool {
        const uint32_t owner = reservation_owner_edge(edge, t);
        if (owner == kNoOwner || owner == r) return true;
        const uint32_t enc = encode_blocker(owner);
        if (cur == kBlockerNone) { cur = enc; return true; }
        if (cur == enc) return true;
        cur = kBlockerMulti;
        return false;
    };
    auto accumulate_pos_range = [&](uint32_t &cur, uint32_t cell,
                                     uint32_t t_start, uint32_t t_end) -> bool {
        if (cell == 0 || cell >= used_pos_.size()) return true;
        const uint32_t *row = used_pos_[cell].data();
        for (uint32_t t = t_start; t < t_end; t++) {
            const uint32_t owner = row[t];
            if (owner == kNoOwner || owner == r) continue;
            const uint32_t enc = encode_blocker(owner);
            if (cur == kBlockerNone) cur = enc;
            else if (cur != enc) { cur = kBlockerMulti; return false; }
        }
        return true;
    };

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    // Op-pool iteration: enumerate operations × all k-assignments W slots,
    // sort by smart_dist.
    //
    // Каждая op = sequence of {F, R, C, W} длины tick_depth_. Non-W primitive
    // занимает action_cost тиков, W slot занимает variable k тиков (k ≥ 1).
    // Для op с m W-слотами генерируем все комбинации (k_1, ..., k_m) с
    // суммарным non_W_total + Σk_i ≤ T_max.

    const auto &pool = get_op_pool(tick_depth_);
    const auto &gr = get_graph();

    // Candidate = (op_idx, ks). smart_dist = HM(end_node, target)*d + total_wait.
    // end_node depends only on op (W не двигает), не на ks.
    struct OpCand {
        int64_t smart_dist;
        uint32_t op_idx;
        std::array<uint8_t, 4> ks;// ks[i] = duration of i-th W slot. depth ≤ 4 ⇒ ≤ 2 W's
        uint8_t num_ks;
    };
    std::vector<OpCand> candidates_list;
    candidates_list.reserve(pool.size() * 16);

    // Precompute end_node per op (через walk non-W actions).
    for (uint32_t op_idx = 0; op_idx < pool.size(); op_idx++) {
        const auto &op = pool[op_idx];
        uint32_t cur_node = start_node;
        bool valid = true;
        uint32_t num_W = 0;
        std::array<uint8_t, 4> w_positions{0, 0, 0, 0};
        // Отслеживаем "earliest non-W step where intermediate cell == target".
        // ks для W slots будут добавлены после; этот tick — minimal достижимый
        // момент посещения target (если W slots все = 1 → tick at что-то).
        int64_t earliest_hit_non_W_count = -1;
        uint32_t non_W_count = 0;
        if (target != 0 && node_cell(cur_node) == target) earliest_hit_non_W_count = 0;
        for (uint32_t i = 0; i < op.size(); i++) {
            const uint8_t a = op[i];
            if (a == wait_act) {
                if (num_W < w_positions.size()) {
                    w_positions[num_W] = static_cast<uint8_t>(i);
                }
                num_W++;
                continue;
            }
            const uint32_t to = gr.get_to_node(cur_node, a);
            if (to == 0) { valid = false; break; }
            cur_node = to;
            non_W_count++;
            if (earliest_hit_non_W_count < 0 && target != 0 &&
                    node_cell(cur_node) == target) {
                earliest_hit_non_W_count = non_W_count;
            }
        }
        if (!valid) continue;
        if (num_W > w_positions.size()) continue;// safety
        const uint32_t non_W_total = static_cast<uint32_t>(op.size() - num_W) * d;
        if (non_W_total > time_slots_) continue;

        // Early-target-hit: если intermediate non-W primitive завершается на
        // target cell, smart_dist = ticks-до-hit. Иначе HM до end_node + горизонт.
        // Mirror EPIBTX::get_smart_dist_IMPL early-hit logic.
        const bool has_target_hit = (earliest_hit_non_W_count >= 0);
        const int64_t hm_base = has_target_hit
                ? static_cast<int64_t>(earliest_hit_non_W_count) * static_cast<int64_t>(d)
                : static_cast<int64_t>(hm_dist(cur_node, target)) *
                          static_cast<int64_t>(d) + static_cast<int64_t>(time_slots_);
        const uint32_t max_k_total = time_slots_ - non_W_total;

        // Enumerate k assignments. Для num_W==0: trivial.
        if (num_W == 0) {
            OpCand c;
            c.smart_dist = hm_base;
            c.op_idx = op_idx;
            c.ks = {0, 0, 0, 0};
            c.num_ks = 0;
            candidates_list.push_back(c);
        } else if (num_W == 1) {
            for (uint32_t k1 = 1; k1 <= max_k_total; k1++) {
                OpCand c;
                c.smart_dist = hm_base + static_cast<int64_t>(k1);
                c.op_idx = op_idx;
                c.ks = {static_cast<uint8_t>(k1), 0, 0, 0};
                c.num_ks = 1;
                candidates_list.push_back(c);
            }
        } else if (num_W == 2) {
            for (uint32_t k1 = 1; k1 < max_k_total; k1++) {
                const uint32_t max_k2 = max_k_total - k1;
                for (uint32_t k2 = 1; k2 <= max_k2; k2++) {
                    OpCand c;
                    c.smart_dist = hm_base + static_cast<int64_t>(k1 + k2);
                    c.op_idx = op_idx;
                    c.ks = {static_cast<uint8_t>(k1), static_cast<uint8_t>(k2), 0, 0};
                    c.num_ks = 2;
                    candidates_list.push_back(c);
                }
            }
        }
        // num_W ≥ 3 не возможно для depth=3 (no consecutive WW + 3 W = WWW etc.).
        // Для depth=4 max 2 W. Для depth=5+ нужно generalize (recursive).
    }

    std::sort(candidates_list.begin(), candidates_list.end(),
              [](const OpCand &a, const OpCand &b) {
                  if (a.smart_dist != b.smart_dist) return a.smart_dist < b.smart_dist;
                  if (a.op_idx != b.op_idx) return a.op_idx < b.op_idx;
                  return a.ks < b.ks;
              });

    // Iterate sorted candidates. Каждая = path.
    for (const OpCand &oc : candidates_list) {
        const auto &op = pool[oc.op_idx];

        // Build Steps + conflict check + chain push.
        std::vector<Step> path;
        path.reserve(op.size() + 4);
        uint32_t cur_tick = 0;
        uint32_t cur_node = start_node;
        uint32_t cur_blocker = kBlockerNone;
        bool valid = true;
        uint32_t w_slot_idx = 0;

        for (uint8_t a : op) {
            if (cur_tick >= time_slots_) { valid = false; break; }
            if (a == wait_act) {
                // W slot — k ticks при cur_node's cell.
                const uint32_t k = (w_slot_idx < oc.num_ks)
                        ? static_cast<uint32_t>(oc.ks[w_slot_idx])
                        : 1;
                w_slot_idx++;
                if (cur_tick + k > time_slots_) { valid = false; break; }
                const uint32_t cell = node_cell(cur_node);
                if (!accumulate_pos_range(cur_blocker, cell, cur_tick, cur_tick + k)) {
                    valid = false; break;
                }
                // Каждый W slot = k тиков ⇒ k Step'ов (по 1 W tick).
                for (uint32_t i = 0; i < k; i++) {
                    Step s;
                    s.action = wait_act;
                    s.tick = cur_tick + i;
                    s.node_after = cur_node;
                    s.primitive = static_cast<uint8_t>(kPrimitiveFree);
                    s.progress = 0;
                    path.push_back(s);
                }
                cur_tick += k;
            } else {
                // Non-W primitive: занимает d тиков.
                if (cur_tick + d > time_slots_) { valid = false; break; }
                const uint32_t to = gr.get_to_node(cur_node, a);
                if (to == 0) { valid = false; break; }
                const uint32_t cell = node_cell(cur_node);
                const uint32_t last_t = cur_tick + d - 1;
                if (a == fwd_act) {
                    // F: (cell, t..last_t-1) + (next_cell, last_t) + 6 edges@last_t.
                    if (!accumulate_pos_range(cur_blocker, cell, cur_tick, last_t)) {
                        valid = false; break;
                    }
                    const uint32_t next_cell = node_cell(to);
                    if (next_cell != cell &&
                            !accumulate_pos(cur_blocker, next_cell, last_t)) {
                        valid = false; break;
                    }
                    const auto &dir_edges = gr.get_forward_edges(cur_node);
                    for (uint32_t e : dir_edges) {
                        if (e == 0) continue;
                        if (!accumulate_edge(cur_blocker, e, last_t)) {
                            valid = false; break;
                        }
                    }
                    if (!valid) break;
                } else {
                    // R/CCR: (cell, t..last_t).
                    if (!accumulate_pos_range(cur_blocker, cell, cur_tick, last_t + 1)) {
                        valid = false; break;
                    }
                }
                Step s;
                s.action = a;
                s.tick = cur_tick;
                s.node_after = cur_node;
                s.primitive = static_cast<uint8_t>(kPrimitiveFree);
                s.progress = 0;
                path.push_back(s);
                cur_tick += d;
                cur_node = to;
            }
        }
        if (!valid || path.empty()) continue;

        // pad_path_to_horizon early-stops при conflict. Pre-check: cell где
        // агент окажется после path должен быть free до T_max. Иначе
        // partial reservation → коллизии. Mirror TD's padding_ok check.
        const uint32_t end_cell = node_cell(cur_node);
        bool padding_ok = true;
        for (uint32_t t = cur_tick; t < time_slots_; t++) {
            if (end_cell < used_pos_.size() &&
                    used_pos_[end_cell][t] != kNoOwner) {
                padding_ok = false;
                break;
            }
        }
        if (!padding_ok) continue;

        // Pad path до конца T_max.
        pad_path_to_horizon(path, start_node);

        if (cur_blocker == kBlockerNone) {
            // Чистый коммит, без chain push.
            add_path(r, path);
            first_action_[r] = path.front().action;
            release_chain();
            return true;
        }
        if (cur_blocker == kBlockerMulti) continue;

        // Single blocker — chain push.
        const uint32_t k = cur_blocker;
        if (!can_displace(r, k)) {
            if (k < n_ && visit_count_[k] >= max_visits_per_solve_) {
                oppool_stats().visit_cap_hits++;
            }
            continue;
        }

        ASSERT(!paths_[k].empty(), 952,
               "chain push: blocker k=" + std::to_string(k) +
               " has empty paths_[k] despite owning reservation");
        std::vector<Step> saved_path_k = paths_[k];
        const uint32_t saved_first_action_k = first_action_[k];
        const bool saved_planned_k = planned_[k];

        remove_path(k);
        add_path(r, path);

        oppool_stats().chain_push_attempts++;
        oppool_chain_depth()++;
        if (oppool_chain_depth() > oppool_stats().chain_push_max_depth) {
            oppool_stats().chain_push_max_depth = oppool_chain_depth();
        }

        const bool k_ok = try_plan_agent(k);
        oppool_chain_depth()--;

        if (k_ok) {
            first_action_[r] = path.front().action;
            oppool_stats().chain_push_accepted++;
            release_chain();
            return true;
        }
        oppool_stats().chain_push_failed++;

        // FAILED revert.
        remove_path(r);
        add_path(k, saved_path_k);
        first_action_[k] = saved_first_action_k;
        planned_[k] = saved_planned_k;
    }

    // Никакой op не commit'нулся.
    in_chain_[r] = false;
    return false;
}


void TICK_OPPOOL::add_path(uint32_t r, const std::vector<Step> &path) {
    paths_[r] = path;
    // Macro-edge model: каждый Step резервирует слоты целой primitive
    // (полной или partial для in-primitive starting state).
    //
    // Правило диспатча по (step.primitive, step.action):
    //
    // step.primitive == FREE (полный transition из FREE state):
    //   * action == WAIT:    (cell, t)  — 1 tick.
    //   * action == FORWARD: full F primitive занимает d тиков:
    //                        (cell, t..t+d-2) + (next_cell, t+d-1) + 6 edges@t+d-1.
    //   * action == ROTATE / CCR: (cell, t..t+d-1) — d тиков на same cell.
    //
    // step.primitive == F/R/CCR (partial — первый шаг in-primitive r,
    // оставшиеся (d - progress) тиков primitive):
    //   * F:   (cell, t..t+remaining-2) + (next_cell, t+remaining-1) + edges@t+remaining-1.
    //   * R/CCR: (cell, t..t+remaining-1).
    //
    // ASSERT: каждый записываемый slot должен быть kNoOwner.
    const uint32_t d = action_cost_;
    for (const Step &step : path) {
        const uint32_t t = step.tick;
        if (t >= time_slots_) continue;
        const uint32_t node = step.node_after;
        const uint32_t cell = node_cell(node);
        const uint32_t prim = step.primitive;
        const uint32_t prog = step.progress;
        const ActionType act = static_cast<ActionType>(step.action);

        if (prim == kPrimitiveFree && act == ActionType::WAIT) {
            if (cell < used_pos_.size()) {
                ASSERT(used_pos_[cell][t] == kNoOwner, 901,
                       "add_path WAIT: pos " + std::to_string(cell) + " tick " +
                       std::to_string(t) + " owned by r" + std::to_string(used_pos_[cell][t]) +
                       " != r" + std::to_string(r));
                used_pos_[cell][t] = r;
            }
            continue;
        }

        // Determine remaining ticks of primitive this step covers.
        // FREE → full primitive: remaining = d.
        // Partial in-primitive: remaining = d - prog.
        const uint32_t remaining = (prim == kPrimitiveFree) ? d : (d - prog);
        if (remaining == 0) continue;
        const uint32_t last_t = t + remaining - 1;
        if (last_t >= time_slots_) continue;

        if (act == ActionType::FORWARD) {
            const uint32_t fn = get_graph().get_to_node(node, static_cast<uint32_t>(ActionType::FORWARD));
            ASSERT(fn != 0, 900,
                   "add_path F: invalid forward from node " + std::to_string(node));
            if (fn == 0) continue;
            const uint32_t next_cell = node_cell(fn);
            // (cell, t..last_t-1).
            for (uint32_t tt = t; tt < last_t; tt++) {
                if (cell < used_pos_.size()) {
                    ASSERT(used_pos_[cell][tt] == kNoOwner, 902,
                           "add_path F prev: pos " + std::to_string(cell) + " tick " +
                           std::to_string(tt) + " owned by r" + std::to_string(used_pos_[cell][tt]) +
                           " != r" + std::to_string(r));
                    used_pos_[cell][tt] = r;
                }
            }
            // (next_cell, last_t).
            if (next_cell != cell && next_cell < used_pos_.size()) {
                ASSERT(used_pos_[next_cell][last_t] == kNoOwner, 903,
                       "add_path F next: pos " + std::to_string(next_cell) + " tick " +
                       std::to_string(last_t) + " owned by r" + std::to_string(used_pos_[next_cell][last_t]) +
                       " != r" + std::to_string(r));
                used_pos_[next_cell][last_t] = r;
            }
            // 6 edges@last_t.
            const auto &dir_edges = get_graph().get_forward_edges(node);
            for (uint32_t e : dir_edges) {
                if (e == 0) continue;
                if (e < used_edge_.size()) {
                    ASSERT(used_edge_[e][last_t] == kNoOwner, 904,
                           "add_path F edge: edge " + std::to_string(e) + " tick " +
                           std::to_string(last_t) + " owned by r" + std::to_string(used_edge_[e][last_t]) +
                           " != r" + std::to_string(r));
                    used_edge_[e][last_t] = r;
                }
            }
        } else if (act == ActionType::ROTATE || act == ActionType::COUNTER_ROTATE) {
            // (cell, t..last_t) — агент не двигается.
            for (uint32_t tt = t; tt <= last_t; tt++) {
                if (cell < used_pos_.size()) {
                    ASSERT(used_pos_[cell][tt] == kNoOwner, 905,
                           "add_path R/C: pos " + std::to_string(cell) + " tick " +
                           std::to_string(tt) + " owned by r" + std::to_string(used_pos_[cell][tt]) +
                           " != r" + std::to_string(r));
                    used_pos_[cell][tt] = r;
                }
            }
        }
    }
}

void TICK_OPPOOL::remove_path(uint32_t r) {
    if (r >= paths_.size()) return;
    const auto &path = paths_[r];
    // Зеркало add_path: cleart то же что add_path записал.
    // ASSERT: каждое cleared slot должен принадлежать r.
    const uint32_t d = action_cost_;
    for (const Step &step : path) {
        const uint32_t t = step.tick;
        if (t >= time_slots_) continue;
        const uint32_t node = step.node_after;
        const uint32_t cell = node_cell(node);
        const uint32_t prim = step.primitive;
        const uint32_t prog = step.progress;
        const ActionType act = static_cast<ActionType>(step.action);

        if (prim == kPrimitiveFree && act == ActionType::WAIT) {
            if (cell < used_pos_.size()) {
                ASSERT(used_pos_[cell][t] == r, 911,
                       "remove_path WAIT: pos " + std::to_string(cell) + " tick " +
                       std::to_string(t) + " owned by r" + std::to_string(used_pos_[cell][t]) +
                       " != r" + std::to_string(r));
                used_pos_[cell][t] = kNoOwner;
            }
            continue;
        }

        const uint32_t remaining = (prim == kPrimitiveFree) ? d : (d - prog);
        if (remaining == 0) continue;
        const uint32_t last_t = t + remaining - 1;
        if (last_t >= time_slots_) continue;

        if (act == ActionType::FORWARD) {
            const uint32_t fn = get_graph().get_to_node(node, static_cast<uint32_t>(ActionType::FORWARD));
            ASSERT(fn != 0, 910,
                   "remove_path F: invalid forward from node " + std::to_string(node));
            if (fn == 0) continue;
            const uint32_t next_cell = node_cell(fn);
            for (uint32_t tt = t; tt < last_t; tt++) {
                if (cell < used_pos_.size()) {
                    ASSERT(used_pos_[cell][tt] == r, 912,
                           "remove_path F prev: pos " + std::to_string(cell) + " tick " +
                           std::to_string(tt) + " owned by r" + std::to_string(used_pos_[cell][tt]) +
                           " != r" + std::to_string(r));
                    used_pos_[cell][tt] = kNoOwner;
                }
            }
            if (next_cell != cell && next_cell < used_pos_.size()) {
                ASSERT(used_pos_[next_cell][last_t] == r, 913,
                       "remove_path F next: pos " + std::to_string(next_cell) + " tick " +
                       std::to_string(last_t) + " owned by r" + std::to_string(used_pos_[next_cell][last_t]) +
                       " != r" + std::to_string(r));
                used_pos_[next_cell][last_t] = kNoOwner;
            }
            const auto &dir_edges = get_graph().get_forward_edges(node);
            for (uint32_t e : dir_edges) {
                if (e == 0) continue;
                if (e < used_edge_.size()) {
                    ASSERT(used_edge_[e][last_t] == r, 914,
                           "remove_path F edge: edge " + std::to_string(e) + " tick " +
                           std::to_string(last_t) + " owned by r" + std::to_string(used_edge_[e][last_t]) +
                           " != r" + std::to_string(r));
                    used_edge_[e][last_t] = kNoOwner;
                }
            }
        } else if (act == ActionType::ROTATE || act == ActionType::COUNTER_ROTATE) {
            for (uint32_t tt = t; tt <= last_t; tt++) {
                if (cell < used_pos_.size()) {
                    ASSERT(used_pos_[cell][tt] == r, 915,
                           "remove_path R/C: pos " + std::to_string(cell) + " tick " +
                           std::to_string(tt) + " owned by r" + std::to_string(used_pos_[cell][tt]) +
                           " != r" + std::to_string(r));
                    used_pos_[cell][tt] = kNoOwner;
                }
            }
        }
    }
    paths_[r].clear();
}

void TICK_OPPOOL::solve() {
    visit_count_.assign(n_, 0);
    in_chain_.assign(n_, false);
    skipped_init_.assign(n_, false);

    // Stats reset.
    oppool_stats().reset();
    oppool_chain_depth() = 0;
    const TimePoint solve_start = get_now();
    oppool_stats().sim_tick = oppool_get_sim_tick_ref();
    oppool_stats().n_agents = n_;
    {
        const auto budget = std::chrono::duration_cast<std::chrono::milliseconds>(
                end_time_ - solve_start).count();
        oppool_stats().budget_ms = static_cast<int>(budget);
    }
    TimePoint phase_t = solve_start;

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    // Idea 9: incremental plan update. Reuse saved paths_[r] для clean agents.
    //
    // Алгоритм:
    //   1. Load prev_state, check tick advance == 1 + n match.
    //   2. Per-agent: shift saved path[r] forward by 1 sim tick.
    //   3. Validate: shifted path's first Step expected (node + primitive +
    //      progress) matches current robots_[r].
    //   4. Clean (match): apply shifted path via add_path → reserves resources +
    //      sets first_action_[r]. planned_[r] = true, skipped_init_[r] = true.
    //      Pass-1/2/3 skip planned_ agents.
    //   5. Dirty (mismatch / no saved plan): standard pipeline.
    //
    // Это даёт plan stability через ticks без A* re-run для clean agents.
    {
        OPPoolPrevState &prev = oppool_get_prev_state();
        const int64_t cur_tick = oppool_get_sim_tick_ref();
        const bool tick_ok = (prev.last_tick >= 0) && (cur_tick >= 0) &&
                             (prev.last_tick + 1 == cur_tick);
        const bool n_ok = (prev.last_n == static_cast<int64_t>(n_));
        if (tick_ok && n_ok && prev.paths.size() == n_) {
            for (uint32_t r = 0; r < n_; r++) {
                if (robots_[r].is_disable()) continue;
                std::vector<Step> path = prev.paths[r];
                if (path.empty()) {
                    oppool_stats().idea9_inprim_skip_no_path++;
                    continue;
                }

                // Shift first Step by 1 tick:
                //   step_duration: 1 for FREE+WAIT, d for FREE+F/R/C,
                //                  d-progress for partial in-primitive.
                //   If step_duration <= 1 → consume (remove first Step).
                //   Else → advance: FREE→primitive-of-action, prog→1;
                //                  primitive-already-set → prog++.
                const uint32_t d = action_cost_;
                Step &first = path[0];
                const ActionType act0 = static_cast<ActionType>(first.action);
                uint32_t step_duration;
                if (first.primitive == kPrimitiveFree && act0 == ActionType::WAIT) {
                    step_duration = 1;
                } else if (first.primitive == kPrimitiveFree) {
                    step_duration = d;
                } else {
                    step_duration = (first.progress < d) ? (d - first.progress) : 0;
                }

                if (step_duration <= 1) {
                    path.erase(path.begin());
                } else {
                    if (first.primitive == kPrimitiveFree) {
                        uint8_t new_prim = kPrimitiveFree;
                        if (act0 == ActionType::FORWARD) new_prim = kPrimitiveF;
                        else if (act0 == ActionType::ROTATE) new_prim = kPrimitiveRCW;
                        else if (act0 == ActionType::COUNTER_ROTATE) new_prim = kPrimitiveRCCW;
                        first.primitive = new_prim;
                        first.progress = 1;
                    } else {
                        first.progress = static_cast<uint8_t>(first.progress + 1);
                    }
                }
                // Shift all remaining ticks down by 1.
                for (auto &s : path) {
                    if (s.tick > 0) s.tick--;
                }

                if (path.empty()) { oppool_stats().idea9_inprim_skip_no_path++; continue; }

                // Validate: expected first Step matches current agent state.
                const Step &exp = path[0];
                if (exp.tick != 0) { oppool_stats().idea9_inprim_skip_state++; continue; }
                if (exp.node_after != robots_[r].node) { oppool_stats().idea9_inprim_skip_state++; continue; }

                uint32_t agent_prim = kPrimitiveFree;
                uint32_t agent_prog = 0;
                if (robots_[r].in_forward_primitive()) {
                    agent_prim = kPrimitiveF;
                    agent_prog = static_cast<uint32_t>(robots_[r].primitive_progress);
                } else if (robots_[r].in_clockwise_rotation_primitive()) {
                    agent_prim = kPrimitiveRCW;
                    agent_prog = static_cast<uint32_t>(robots_[r].primitive_progress);
                } else if (robots_[r].in_counter_rotation_primitive()) {
                    agent_prim = kPrimitiveRCCW;
                    agent_prog = static_cast<uint32_t>(robots_[r].primitive_progress);
                }

                if (exp.primitive != agent_prim) { oppool_stats().idea9_inprim_skip_state++; continue; }
                if (exp.progress != agent_prog) { oppool_stats().idea9_inprim_skip_state++; continue; }
                if (robots_[r].in_delay) { oppool_stats().idea9_inprim_skip_in_delay++; continue; }

                // Restrict Idea 9: применяем только когда агент в primitive.
                if (agent_prim == kPrimitiveFree) { oppool_stats().idea9_inprim_skip_free_W++; continue; }

                // Clean: try apply. Conflicts checked through ASSERT в add_path —
                // если конфликт, mark dirty.
                bool conflict = false;
                for (const Step &s : path) {
                    if (s.tick >= time_slots_) continue;
                    const uint32_t cell = node_cell(s.node_after);
                    const ActionType act = static_cast<ActionType>(s.action);
                    if (s.primitive == kPrimitiveFree && act == ActionType::WAIT) {
                        if (cell < used_pos_.size() &&
                                used_pos_[cell][s.tick] != kNoOwner) {
                            conflict = true;
                            break;
                        }
                    } else {
                        const uint32_t rem = (s.primitive == kPrimitiveFree)
                                ? d
                                : (s.progress < d ? d - s.progress : 0);
                        if (rem == 0) continue;
                        const uint32_t last_t = s.tick + rem - 1;
                        if (last_t >= time_slots_) continue;
                        if (act == ActionType::FORWARD) {
                            const uint32_t fn = get_graph().get_to_node(s.node_after,
                                    static_cast<uint32_t>(ActionType::FORWARD));
                            if (fn == 0) { conflict = true; break; }
                            const uint32_t next_cell = node_cell(fn);
                            for (uint32_t tt = s.tick; tt < last_t; tt++) {
                                if (cell < used_pos_.size() &&
                                        used_pos_[cell][tt] != kNoOwner) {
                                    conflict = true; break;
                                }
                            }
                            if (conflict) break;
                            if (next_cell != cell && next_cell < used_pos_.size() &&
                                    used_pos_[next_cell][last_t] != kNoOwner) {
                                conflict = true; break;
                            }
                            const auto &dir_edges = get_graph().get_forward_edges(s.node_after);
                            for (uint32_t e : dir_edges) {
                                if (e == 0) continue;
                                if (e < used_edge_.size() &&
                                        used_edge_[e][last_t] != kNoOwner) {
                                    conflict = true; break;
                                }
                            }
                            if (conflict) break;
                        } else if (act == ActionType::ROTATE || act == ActionType::COUNTER_ROTATE) {
                            for (uint32_t tt = s.tick; tt <= last_t; tt++) {
                                if (cell < used_pos_.size() &&
                                        used_pos_[cell][tt] != kNoOwner) {
                                    conflict = true; break;
                                }
                            }
                            if (conflict) break;
                        }
                    }
                }
                if (conflict) { oppool_stats().idea9_inprim_skip_conflict++; continue; }

                // Pad path до конца T_max (для других agents, чтобы они видели
                // r на post-cell после plan exhaustion).
                pad_path_to_horizon(path, robots_[r].node);

                // Apply: reserves resources via add_path.
                add_path(r, path);
                first_action_[r] = path.front().action;
                planned_[r] = true;
                skipped_init_[r] = true;// in-primitive forced by Simulator
                oppool_stats().idea9_inprim_reused++;
            }
        }
    }
    {
        const TimePoint t = get_now();
        oppool_stats().t_idea9_inprim_us = std::chrono::duration_cast<std::chrono::microseconds>(
                t - phase_t).count();
        phase_t = t;
    }

    if (log_level() >= 1) {
        std::ostringstream oss;
        oss << "[oppool] solve_start n=" << n_ << " T_max=" << time_slots_
            << " action_cost=" << action_cost_ << " order=";
        for (uint32_t r : order_) {
            oss << r << ',';
        }
        LOG(PLAN, DEBUG, oss.str());
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    // Pass-1: in-primitive agents — force-commit forced primitive остатка
    // FIRST (до placeholders). Это гарантирует резервацию destination cell +
    // 6 edges на last_t. FREE-агенты в Pass-3 увидят эти slots и плануют
    // around. paths_[r] остаётся empty для skipped_init agents.
    //
    // Iterate в order — closest-to-target первым. Конфликты между
    // in-primitive r1 и r2 (два F в одну cell — физически impossible)
    // ослабляются через soft skip (first wins, second не reserves).
    for (uint32_t r : order_) {
        if (robots_[r].is_disable()) continue;
        if (planned_[r]) continue;// already planned via incremental update (Idea 9)
        const bool in_F = robots_[r].in_forward_primitive();
        const bool in_RCW = robots_[r].in_clockwise_rotation_primitive();
        const bool in_RCCW = robots_[r].in_counter_rotation_primitive();
        if (!in_F && !in_RCW && !in_RCCW) continue;
        uint32_t cont_action;
        if (in_F) {
            cont_action = static_cast<uint32_t>(ActionType::FORWARD);
        } else if (in_RCW) {
            cont_action = static_cast<uint32_t>(ActionType::ROTATE);
        } else {
            cont_action = static_cast<uint32_t>(ActionType::COUNTER_ROTATE);
        }
        const uint32_t node = robots_[r].node;
        const uint32_t cell = node_cell(node);
        const uint32_t prog = static_cast<uint32_t>(robots_[r].primitive_progress);
        const uint32_t d = action_cost_;
        const uint32_t remaining = (prog < d) ? (d - prog) : 0;
        // post_cell — cell где агент окажется после завершения primitive.
        //   F: next_cell (после Forward в neighbour).
        //   R/CCR: same cell (поворот без смещения).
        uint32_t post_cell = cell;
        if (remaining > 0 && remaining <= time_slots_) {
            const uint32_t last_t = remaining - 1;
            if (in_F) {
                const uint32_t fn = get_graph().get_to_node(node,
                        static_cast<uint32_t>(ActionType::FORWARD));
                if (fn != 0) {
                    const uint32_t next_cell = node_cell(fn);
                    post_cell = next_cell;
                    // Cells: cell на 0..last_t-1 + next_cell на last_t.
                    for (uint32_t tt = 0; tt < last_t; tt++) {
                        if (cell < used_pos_.size() &&
                                used_pos_[cell][tt] == kNoOwner) {
                            used_pos_[cell][tt] = r;
                        }
                    }
                    if (next_cell != cell && next_cell < used_pos_.size() &&
                            used_pos_[next_cell][last_t] == kNoOwner) {
                        used_pos_[next_cell][last_t] = r;
                    }
                    // Edges@last_t: 6 directed edges from current node. Reserve
                    // SOFT — это catches F-edge swap conflicts с другими fresh
                    // F-стартами.
                    const auto &dir_edges = get_graph().get_forward_edges(node);
                    for (uint32_t e : dir_edges) {
                        if (e == 0) continue;
                        if (e < used_edge_.size() &&
                                used_edge_[e][last_t] == kNoOwner) {
                            used_edge_[e][last_t] = r;
                        }
                    }
                }
            } else {
                // R/CCR: agent stays на cell все remaining ticks. post_cell = cell.
                for (uint32_t tt = 0; tt <= last_t && tt < time_slots_; tt++) {
                    if (cell < used_pos_.size() &&
                            used_pos_[cell][tt] == kNoOwner) {
                        used_pos_[cell][tt] = r;
                    }
                }
            }
            // Post-primitive WAIT pad: agent FREE на post_cell с tick=remaining
            // до конца T_max. Без этого other agents видят post_cell свободной
            // после primitive completion → плануют F в неё → physical collision.
            for (uint32_t tt = remaining; tt < time_slots_; tt++) {
                if (post_cell < used_pos_.size() &&
                        used_pos_[post_cell][tt] == kNoOwner) {
                    used_pos_[post_cell][tt] = r;
                }
            }
        }
        first_action_[r] = cont_action;
        planned_[r] = true;
        skipped_init_[r] = true;
        oppool_stats().pass1_force_commits++;
        if (log_level() >= 3) {
            LOG(PLAN, DEBUG, "[oppool]   Pass-1 r=", r, " in-primitive force-commit first=",
                    action_to_char(cont_action), " prog=", prog, " remaining=", remaining);
        }
    }
    {
        const TimePoint t = get_now();
        oppool_stats().t_pass1_us = std::chrono::duration_cast<std::chrono::microseconds>(
                t - phase_t).count();
        phase_t = t;
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    // Idea 9-lite: reuse plan for FREE agents.
    //
    // Если FREE-agent не изменил состояние (cell, target, не in_delay) — пытаемся
    // переиспользовать сдвинутый сохранённый plan вместо A*. Это снимает 60-80%
    // A* runs на dense сценариях.
    //
    // Условия reuse:
    //   - tick advance == 1, n_ совпадает (общее условие).
    //   - agent FREE, не in_delay, не in_primitive.
    //   - prev plan != empty.
    //   - prev target == current target (task не изменилось).
    //   - shifted first Step matches agent state (node + FREE + prog=0).
    //   - first action не W (W = pad, всегда replan).
    //   - plan содержит хотя бы одно non-WAIT action (не all-W).
    //   - consec_reuse counter < kMaxConsecReuse (защита от stale).
    //   - no conflict с уже-commit'нутыми reservations (in-primitive из Pass-1).
    //
    // Iterate в order_ — closest-to-goal first получают priority в reservation
    // table, остальные планируют вокруг них.
    std::vector<bool> reused_this_tick(n_, false);
    {
        OPPoolPrevState &prev = oppool_get_prev_state();
        const int64_t cur_tick = oppool_get_sim_tick_ref();
        const bool tick_ok = (prev.last_tick >= 0) && (cur_tick >= 0) &&
                             (prev.last_tick + 1 == cur_tick);
        const bool n_ok = (prev.last_n == static_cast<int64_t>(n_));
        constexpr int64_t kMaxConsecReuse = 5;
        if (tick_ok && n_ok && prev.paths.size() == n_ &&
                prev.target.size() == n_) {
            if (prev.consec_reuse_per_agent.size() != n_) {
                prev.consec_reuse_per_agent.assign(n_, 0);
            }
            const uint32_t d = action_cost_;
            for (uint32_t r : order_) {
                if (robots_[r].is_disable()) continue;
                if (planned_[r]) continue;// уже clean от Idea 9 in-primitive или Pass-1
                if (robots_[r].in_forward_primitive() ||
                        robots_[r].in_clockwise_rotation_primitive() ||
                        robots_[r].in_counter_rotation_primitive()) {
                    oppool_stats().idea9_free_skip_in_primitive++;
                    continue;
                }
                if (robots_[r].in_delay) { oppool_stats().idea9_free_skip_in_delay++; continue; }
                if (prev.consec_reuse_per_agent[r] >= kMaxConsecReuse) {
                    oppool_stats().idea9_free_skip_consec_cap++;
                    continue;
                }
                if (prev.target[r] != targets_[r]) { oppool_stats().idea9_free_skip_target++; continue; }

                std::vector<Step> path = prev.paths[r];
                if (path.empty()) { oppool_stats().idea9_free_skip_no_path++; continue; }

                // Shift plan by 1 tick (same logic as in-primitive Idea 9).
                Step &first = path[0];
                const ActionType act0 = static_cast<ActionType>(first.action);
                uint32_t step_duration;
                if (first.primitive == kPrimitiveFree && act0 == ActionType::WAIT) {
                    step_duration = 1;
                } else if (first.primitive == kPrimitiveFree) {
                    step_duration = d;
                } else {
                    step_duration = (first.progress < d) ? (d - first.progress) : 0;
                }
                if (step_duration <= 1) {
                    path.erase(path.begin());
                } else {
                    if (first.primitive == kPrimitiveFree) {
                        uint8_t new_prim = kPrimitiveFree;
                        if (act0 == ActionType::FORWARD) new_prim = kPrimitiveF;
                        else if (act0 == ActionType::ROTATE) new_prim = kPrimitiveRCW;
                        else if (act0 == ActionType::COUNTER_ROTATE) new_prim = kPrimitiveRCCW;
                        first.primitive = new_prim;
                        first.progress = 1;
                    } else {
                        first.progress = static_cast<uint8_t>(first.progress + 1);
                    }
                }
                for (auto &s : path) {
                    if (s.tick > 0) s.tick--;
                }
                if (path.empty()) { oppool_stats().idea9_free_skip_no_path++; continue; }

                const Step &exp = path[0];
                if (exp.tick != 0) { oppool_stats().idea9_free_skip_state++; continue; }
                if (exp.node_after != robots_[r].node) { oppool_stats().idea9_free_skip_state++; continue; }
                if (exp.primitive != kPrimitiveFree) { oppool_stats().idea9_free_skip_state++; continue; }
                if (exp.progress != 0) { oppool_stats().idea9_free_skip_state++; continue; }
                // Skip W-pad reuse — это бесполезное ожидание.
                if (static_cast<ActionType>(exp.action) == ActionType::WAIT) {
                    oppool_stats().idea9_free_skip_W_pad++;
                    continue;
                }

                // Skip all-W plans (нет motion в plan'е — нет смысла reuse).
                bool has_motion = false;
                for (const Step &s : path) {
                    if (static_cast<ActionType>(s.action) != ActionType::WAIT) {
                        has_motion = true;
                        break;
                    }
                }
                if (!has_motion) { oppool_stats().idea9_free_skip_no_motion++; continue; }

                // Conflict check vs текущих reservations (Pass-1 in-primitive + Idea 9 in-primitive).
                bool conflict = false;
                for (const Step &s : path) {
                    if (s.tick >= time_slots_) continue;
                    const uint32_t cell = node_cell(s.node_after);
                    const ActionType act = static_cast<ActionType>(s.action);
                    if (s.primitive == kPrimitiveFree && act == ActionType::WAIT) {
                        if (cell < used_pos_.size() &&
                                used_pos_[cell][s.tick] != kNoOwner) {
                            conflict = true;
                            break;
                        }
                    } else {
                        const uint32_t rem = (s.primitive == kPrimitiveFree)
                                ? d
                                : (s.progress < d ? d - s.progress : 0);
                        if (rem == 0) continue;
                        const uint32_t last_t = s.tick + rem - 1;
                        if (last_t >= time_slots_) continue;
                        if (act == ActionType::FORWARD) {
                            const uint32_t fn = get_graph().get_to_node(s.node_after,
                                    static_cast<uint32_t>(ActionType::FORWARD));
                            if (fn == 0) { conflict = true; break; }
                            const uint32_t next_cell = node_cell(fn);
                            for (uint32_t tt = s.tick; tt < last_t; tt++) {
                                if (cell < used_pos_.size() &&
                                        used_pos_[cell][tt] != kNoOwner) {
                                    conflict = true; break;
                                }
                            }
                            if (conflict) break;
                            if (next_cell != cell && next_cell < used_pos_.size() &&
                                    used_pos_[next_cell][last_t] != kNoOwner) {
                                conflict = true; break;
                            }
                            const auto &dir_edges = get_graph().get_forward_edges(s.node_after);
                            for (uint32_t e : dir_edges) {
                                if (e == 0) continue;
                                if (e < used_edge_.size() &&
                                        used_edge_[e][last_t] != kNoOwner) {
                                    conflict = true; break;
                                }
                            }
                            if (conflict) break;
                        } else if (act == ActionType::ROTATE || act == ActionType::COUNTER_ROTATE) {
                            for (uint32_t tt = s.tick; tt <= last_t; tt++) {
                                if (cell < used_pos_.size() &&
                                        used_pos_[cell][tt] != kNoOwner) {
                                    conflict = true; break;
                                }
                            }
                            if (conflict) break;
                        }
                    }
                }
                if (conflict) { oppool_stats().idea9_free_skip_conflict++; continue; }

                pad_path_to_horizon(path, robots_[r].node);
                add_path(r, path);
                first_action_[r] = path.front().action;
                planned_[r] = true;
                reused_this_tick[r] = true;
                oppool_stats().idea9_free_reused++;
                // skipped_init_ НЕ ставим — FREE clean agent МОЖЕТ быть displaced
                // через chain push последующих агентов A* через try_plan_agent
                // (recursive can_displace check'ает skipped_init).
            }
        }
    }
    {
        const TimePoint t = get_now();
        oppool_stats().t_idea9_free_us = std::chrono::duration_cast<std::chrono::microseconds>(
                t - phase_t).count();
        phase_t = t;
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    // Pass-2: pre-reserve WAIT placeholders для FREE-агентов (не planned).
    // Soft add: skip slots already owned by Pass-1. paths_[r] хранит только
    // Steps что actually written → remove_path ASSERT-clean.
    for (uint32_t r = 0; r < n_; r++) {
        if (robots_[r].is_disable()) continue;
        if (planned_[r]) continue;// in-primitive из Pass-1
        std::vector<Step> placeholder;
        placeholder.reserve(time_slots_);
        const uint32_t node = robots_[r].node;
        const uint32_t cell = node_cell(node);
        for (uint32_t t = 0; t < time_slots_; t++) {
            if (cell < used_pos_.size() && used_pos_[cell][t] == kNoOwner) {
                used_pos_[cell][t] = r;
                Step s;
                s.action = static_cast<uint32_t>(ActionType::WAIT);
                s.tick = t;
                s.node_after = node;
                s.primitive = static_cast<uint8_t>(kPrimitiveFree);
                s.progress = 0;
                placeholder.push_back(s);
            }
        }
        paths_[r] = placeholder;
        oppool_stats().pass2_placeholders++;
    }
    {
        const TimePoint t = get_now();
        oppool_stats().t_pass2_us = std::chrono::duration_cast<std::chrono::microseconds>(
                t - phase_t).count();
        phase_t = t;
    }

    for (uint32_t r : order_) {
        if (get_now() >= end_time_) {
            if (log_level() >= 1) {
                LOG(PLAN, DEBUG, "[oppool] solve_timeout at r=", r);
            }
            break;
        }
        if (robots_[r].is_disable()) {
            first_action_[r] = static_cast<uint32_t>(ActionType::WAIT);
            planned_[r] = true;
            continue;
        }
        if (planned_[r]) {
            continue;// уже planned ранее через chain push
        }

        // EPIBTX-style: inheritance_priority_ = priority оригинального r.
        // can_displace будет gate'ить displacement по этому значению — это
        // позволяет глубокие chain pushes (не зависит от priority intermediate
        // agent'ов в цепочке).
        inheritance_priority_ = robots_[r].priority;

        // Снять placeholder перед планированием — теперь его reservation
        // не блокирует его собственный A*. A* стартует из (primitive=cur,
        // progress=cur) — для in-primitive r forced continue до completion.
        remove_path(r);
        oppool_stats().pass3_astar_runs++;
        const bool ok = try_plan_agent(r);
        if (ok) {
            oppool_stats().pass3_astar_accepted++;
        } else {
            oppool_stats().pass3_astar_failed++;
        }
        if (!ok) {
            // FAILED. Two fallback paths:
            //  1) In-primitive r — он физически ОБЯЗАН продолжить primitive
            //     (Simulator forced continue). Issue WAIT неправильно: TD
            //     дезинформирует executor. Force-commit forced primitive
            //     remainder с soft reservation (skip occupied slots). first_action
            //     = continuation. skipped_init=true.
            //  2) FREE r — wait fallback (r держит cell).
            const bool in_F = robots_[r].in_forward_primitive();
            const bool in_RCW = robots_[r].in_clockwise_rotation_primitive();
            const bool in_RCCW = robots_[r].in_counter_rotation_primitive();
            if (in_F || in_RCW || in_RCCW) {
                Step forced;
                if (in_F) {
                    forced.action = static_cast<uint32_t>(ActionType::FORWARD);
                    forced.primitive = static_cast<uint8_t>(kPrimitiveF);
                } else if (in_RCW) {
                    forced.action = static_cast<uint32_t>(ActionType::ROTATE);
                    forced.primitive = static_cast<uint8_t>(kPrimitiveRCW);
                } else {
                    forced.action = static_cast<uint32_t>(ActionType::COUNTER_ROTATE);
                    forced.primitive = static_cast<uint8_t>(kPrimitiveRCCW);
                }
                forced.tick = 0;
                forced.node_after = robots_[r].node;
                forced.progress = static_cast<uint8_t>(robots_[r].primitive_progress);
                const uint32_t d = action_cost_;
                const uint32_t prog = forced.progress;
                const uint32_t remaining = (prog < d) ? (d - prog) : 0;
                if (remaining > 0) {
                    const uint32_t last_t = remaining - 1;
                    const uint32_t cell = node_cell(forced.node_after);
                    if (in_F) {
                        const uint32_t fn = get_graph().get_to_node(forced.node_after,
                                static_cast<uint32_t>(ActionType::FORWARD));
                        if (fn != 0 && last_t < time_slots_) {
                            const uint32_t next_cell = node_cell(fn);
                            for (uint32_t tt = 0; tt < last_t; tt++) {
                                if (cell < used_pos_.size() &&
                                        used_pos_[cell][tt] == kNoOwner) {
                                    used_pos_[cell][tt] = r;
                                }
                            }
                            if (next_cell != cell && next_cell < used_pos_.size() &&
                                    used_pos_[next_cell][last_t] == kNoOwner) {
                                used_pos_[next_cell][last_t] = r;
                            }
                            const auto &dir_edges = get_graph().get_forward_edges(forced.node_after);
                            for (uint32_t e : dir_edges) {
                                if (e == 0) continue;
                                if (e < used_edge_.size() &&
                                        used_edge_[e][last_t] == kNoOwner) {
                                    used_edge_[e][last_t] = r;
                                }
                            }
                        }
                    } else {
                        for (uint32_t tt = 0; tt <= last_t && tt < time_slots_; tt++) {
                            if (cell < used_pos_.size() &&
                                    used_pos_[cell][tt] == kNoOwner) {
                                used_pos_[cell][tt] = r;
                            }
                        }
                    }
                }
                first_action_[r] = forced.action;
                planned_[r] = true;
                skipped_init_[r] = true;
                oppool_stats().pass3_force_inprim_soft++;
                if (log_level() >= 3) {
                    LOG(PLAN, DEBUG, "[oppool]   r=", r, " FORCE in-primitive (soft) first=",
                            action_to_char(forced.action), " prog=", prog);
                }
            } else {
                // FREE r — wait fallback.
                std::vector<Step> wait_path;
                Step s;
                s.action = static_cast<uint32_t>(ActionType::WAIT);
                s.tick = 0;
                s.node_after = robots_[r].node;
                s.primitive = static_cast<uint8_t>(kPrimitiveFree);
                s.progress = 0;
                wait_path.push_back(s);
                pad_path_to_horizon(wait_path, robots_[r].node);
                add_path(r, wait_path);
                first_action_[r] = static_cast<uint32_t>(ActionType::WAIT);
                planned_[r] = true;
                oppool_stats().pass3_wait_fallback++;
            }
        }
    }
    {
        const TimePoint t = get_now();
        oppool_stats().t_pass3_us = std::chrono::duration_cast<std::chrono::microseconds>(
                t - phase_t).count();
        phase_t = t;
    }

    // Score: -sum(HM[node][target]) для всех агентов, чем больше — тем ближе.
    cur_score_ = 0.0;
    for (uint32_t r = 0; r < n_; r++) {
        if (robots_[r].is_disable()) continue;
        cur_score_ -= static_cast<double>(hm_dist(robots_[r].node, targets_[r])) * robot_power_[r];
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    // Idea 8: deadlock detection + force-rotate.
    //
    // Два режима:
    //   (a) Global all-wait: все non-disabled agents выбрали WAIT N тиков
    //       подряд → симметричный deadlock. Pick один agent и force ROTATE.
    //   (b) Per-agent stuck: один agent застрял в WAIT M тиков подряд пока
    //       другие двигаются → partial stall. Force-rotate этот agent.
    //
    // Корневая причина: chain push не справляется потому что displaced agents
    // соглашаются на W (A* находит W path с учётом chain initiator's
    // reservations). Force-rotate меняет dir → HM landscape → A* находит
    // движение в next solve.
    {
        OPPoolPrevState &prev = oppool_get_prev_state();
        const uint32_t wait_act = static_cast<uint32_t>(ActionType::WAIT);

        // (a) Global all-wait detection.
        bool all_wait = true;
        for (uint32_t r = 0; r < n_; r++) {
            if (robots_[r].is_disable()) continue;
            if (first_action_[r] != wait_act) {
                all_wait = false;
                break;
            }
        }
        if (all_wait) {
            prev.consec_all_wait++;
        } else {
            prev.consec_all_wait = 0;
        }

        // (b) Per-agent counter update.
        if (prev.consec_wait_per_agent.size() != n_) {
            prev.consec_wait_per_agent.assign(n_, 0);
        }
        for (uint32_t r = 0; r < n_; r++) {
            if (first_action_[r] == wait_act) {
                prev.consec_wait_per_agent[r]++;
            } else {
                prev.consec_wait_per_agent[r] = 0;
            }
        }

        constexpr int64_t kAllWaitThreshold = 5;
        constexpr int64_t kPerAgentStuckThreshold = 100;

        // Decide forced agent (если есть deadlock):
        enum class ForceReason { None, PerAgentStuck, AllWait };
        uint32_t forced = static_cast<uint32_t>(-1);
        ForceReason reason = ForceReason::None;

        auto agent_forceable = [&](uint32_t r) -> bool {
            if (robots_[r].is_disable()) return false;
            if (robots_[r].in_forward_primitive() ||
                    robots_[r].in_clockwise_rotation_primitive() ||
                    robots_[r].in_counter_rotation_primitive()) return false;
            if (robots_[r].in_delay) return false;
            if (hm_dist(robots_[r].node, targets_[r]) == 0) return false;
            return true;
        };

        // Priority: per-agent stuck > global all-wait.
        // Find agent с самым большим per-agent counter если > threshold.
        int64_t max_stuck = kPerAgentStuckThreshold;
        for (uint32_t r = 0; r < n_; r++) {
            if (!agent_forceable(r)) continue;
            if (prev.consec_wait_per_agent[r] > max_stuck) {
                max_stuck = prev.consec_wait_per_agent[r];
                forced = r;
                reason = ForceReason::PerAgentStuck;
            }
        }

        // Если нет per-agent stuck, проверяем global all-wait.
        if (forced == static_cast<uint32_t>(-1) &&
                prev.consec_all_wait > kAllWaitThreshold) {
            const uint32_t start = static_cast<uint32_t>(
                    (prev.last_forced_agent + 1) % static_cast<int64_t>(n_));
            for (uint32_t step = 0; step < n_; step++) {
                const uint32_t r = (start + step) % n_;
                if (!agent_forceable(r)) continue;
                forced = r;
                reason = ForceReason::AllWait;
                break;
            }
        }

        if (forced != static_cast<uint32_t>(-1)) {
            // Smart rotation direction: pick CW vs CCW by HM after rotation.
            // Если оба rotation pointers нулевые (тупик), default CW.
            const uint32_t cw_node = get_graph().get_to_node(
                    robots_[forced].node, static_cast<uint32_t>(ActionType::ROTATE));
            const uint32_t ccr_node = get_graph().get_to_node(
                    robots_[forced].node, static_cast<uint32_t>(ActionType::COUNTER_ROTATE));
            const uint32_t tgt = targets_[forced];
            const uint64_t cw_hm = (cw_node != 0)
                    ? static_cast<uint64_t>(hm_dist(cw_node, tgt))
                    : std::numeric_limits<uint64_t>::max();
            const uint64_t ccr_hm = (ccr_node != 0)
                    ? static_cast<uint64_t>(hm_dist(ccr_node, tgt))
                    : std::numeric_limits<uint64_t>::max();
            const uint32_t chosen_action = (cw_hm <= ccr_hm)
                    ? static_cast<uint32_t>(ActionType::ROTATE)
                    : static_cast<uint32_t>(ActionType::COUNTER_ROTATE);
            first_action_[forced] = chosen_action;
            prev.last_forced_agent = static_cast<int64_t>(forced);
            prev.consec_all_wait = 0;
            prev.consec_wait_per_agent[forced] = 0;
            if (reason == ForceReason::PerAgentStuck) {
                oppool_stats().force_rotate_per_agent_stuck = 1;
            } else {
                oppool_stats().force_rotate_all_wait = 1;
            }
            if (log_level() >= 1) {
                LOG(PLAN, DEBUG, "[oppool] FORCE ",
                        chosen_action == static_cast<uint32_t>(ActionType::ROTATE) ? "R" : "C",
                        " r=", forced, " (",
                        reason == ForceReason::PerAgentStuck ? "per_agent_stuck" : "all_wait",
                        ") cw_hm=", cw_hm, " ccr_hm=", ccr_hm);
            }
        }
        oppool_stats().consec_all_wait_current = prev.consec_all_wait;
    }
    {
        const TimePoint t = get_now();
        oppool_stats().t_idea8_us = std::chrono::duration_cast<std::chrono::microseconds>(
                t - phase_t).count();
        phase_t = t;
    }

    // Save persistent state для incremental plan update (Idea 9).
    {
        OPPoolPrevState &prev = oppool_get_prev_state();
        prev.paths.assign(n_, {});
        prev.first_action.assign(n_, static_cast<uint32_t>(ActionType::WAIT));
        prev.cell.assign(n_, 0);
        prev.in_primitive.assign(n_, false);
        prev.target.assign(n_, 0);
        if (prev.consec_reuse_per_agent.size() != n_) {
            prev.consec_reuse_per_agent.assign(n_, 0);
        }
        for (uint32_t r = 0; r < n_; r++) {
            prev.paths[r] = paths_[r];
            prev.first_action[r] = first_action_[r];
            prev.cell[r] = node_cell(robots_[r].node);
            prev.in_primitive[r] = robots_[r].in_forward_primitive() ||
                                   robots_[r].in_clockwise_rotation_primitive() ||
                                   robots_[r].in_counter_rotation_primitive();
            prev.target[r] = targets_[r];
            // Idea 9-lite reuse counter: increment on reuse, reset on fresh plan.
            if (r < reused_this_tick.size() && reused_this_tick[r]) {
                prev.consec_reuse_per_agent[r]++;
            } else {
                prev.consec_reuse_per_agent[r] = 0;
            }
        }
        prev.last_tick = oppool_get_sim_tick_ref();
        prev.last_n = static_cast<int64_t>(n_);
    }

    if (log_level() >= 1) {
        std::string fa;
        for (uint32_t r = 0; r < n_; r++) fa += action_to_char(first_action_[r]);
        LOG(PLAN, DEBUG, "[oppool] solve_done score=", cur_score_, " first_actions=", fa);
    }

    // Level 4: dump reservation table (non-empty cells). Перенесено с 3 на 4
    // т.к. iterating всех cells × time_slots × per-tick солидно roof'ит budget,
    // и LOG=3 нужен для команды бенчмарка без potentially affecting perf.
    if (log_level() >= 4) {
        LOG(PLAN, DEBUG, "[oppool] reservation_dump:");
        for (uint32_t pos = 0; pos < used_pos_.size(); pos++) {
            for (uint32_t t = 0; t < time_slots_; t++) {
                if (used_pos_[pos][t] != kNoOwner) {
                    LOG(PLAN, DEBUG, "[oppool]   pos[", pos, "][", t, "]=r", used_pos_[pos][t]);
                }
            }
        }
    }

    // Stats: t_save_state_us + finalize per-tick metrics + emit.
    {
        const TimePoint t = get_now();
        oppool_stats().t_save_state_us = std::chrono::duration_cast<std::chrono::microseconds>(
                t - phase_t).count();
        const auto total_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                t - solve_start).count();
        oppool_stats().wall_ms = static_cast<int>(total_ms);

        // Aggregate per-action distribution & on-target count.
        for (uint32_t r = 0; r < n_; r++) {
            if (robots_[r].is_disable()) continue;
            const ActionType a = static_cast<ActionType>(first_action_[r]);
            if (a == ActionType::FORWARD) oppool_stats().first_F++;
            else if (a == ActionType::ROTATE) oppool_stats().first_R++;
            else if (a == ActionType::COUNTER_ROTATE) oppool_stats().first_C++;
            else oppool_stats().first_W++;
            if (hm_dist(robots_[r].node, targets_[r]) == 0) oppool_stats().on_target_count++;
        }

        if (oppool_stats_enabled()) {
            oppool_stats_emit_tick(oppool_stats());
            OPPoolStatsAccum &acc = oppool_stats_accum();
            oppool_stats_absorb(acc, oppool_stats());
            // Periodic summary every 100 calls для контекста в логе.
            if ((acc.calls % 100) == 0) {
                oppool_stats_emit_summary(acc);
            }
        }
    }
}

std::vector<ActionType> TICK_OPPOOL::get_actions() const {
    std::vector<ActionType> out(n_, ActionType::WAIT);
    for (uint32_t r = 0; r < n_; r++) {
        out[r] = static_cast<ActionType>(first_action_[r]);
    }
    return out;
}

std::vector<std::vector<ActionType>> TICK_OPPOOL::get_action_horizon() const {
    // Horizon на 1 действие (= first_action). Simulator pop'нет staged.front()
    // на каждом тике, нам этого достаточно для per-tick replan'инга.
    std::vector<std::vector<ActionType>> out(n_);
    for (uint32_t r = 0; r < n_; r++) {
        out[r].push_back(static_cast<ActionType>(first_action_[r]));
    }
    return out;
}

} // namespace straple
