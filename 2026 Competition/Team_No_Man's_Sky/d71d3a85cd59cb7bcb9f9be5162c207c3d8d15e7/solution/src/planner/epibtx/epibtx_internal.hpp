#pragma once

#include <planner/epibtx/epibtx.hpp>

#include <environment/cell_openness.hpp>
#include <environment/dynamic_heuristic_matrix.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/movement_heatmap.hpp>
#include <environment/parking_field.hpp>
#include <environment/partition_dynamic_heuristic_matrix.hpp>
#include <environment/priority_field.hpp>
#include <planner/epibt/deadlock_force_rotate.hpp>
#include <planner/epibt/operations_map.hpp>
#include <planner/traffic_flow/epibtx_tflow_service.hpp>
#include <planner/traffic_flow/traffic_flow.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>
#include <utils/tools.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <utility>

namespace straple {


// W-reasons diagnostic. Поскольку симуляция недетерминирована, фильтр по
// конкретному агенту неудобен — на разных прогонах в W могут попадать
// разные агенты. Здесь fix-up: ловим ЛЮБОГО агента, который финиширует
// на W (desires=0) И при этом имеет non-W ops в robot_desires (т.е. F
// был возможен, но не выбрался), и печатаем детали попыток + причины.
//
// Env vars:
//   LORR_EPIBTX_W_REASONS=1        — включить.
//   LORR_EPIBTX_W_REASONS_TICK_FROM=N (default 0).
//   LORR_EPIBTX_W_REASONS_TICK_TO=N (default 2e9).
//   LORR_EPIBTX_W_REASONS_MAX=N    — максимум agent-логов на planning round
//                                    (default 30, чтобы не залить stderr).
struct WReasonsFilter {
    bool enabled = false;
    int tick_from = 0;
    int tick_to = 2000000000;
    int max_per_round = 30;
    bool inited = false;
};
inline WReasonsFilter &w_reasons() {
    static WReasonsFilter f;
    return f;
}
inline void init_w_reasons() {
    auto &f = w_reasons();
    if (f.inited) return;
    f.inited = true;
    const auto &cfg_epibtx = get_config().planner.epibtx;
    f.enabled = cfg_epibtx.w_reasons_enabled;
    f.tick_from = static_cast<int>(cfg_epibtx.w_reasons_tick_from);
    f.tick_to = static_cast<int>(cfg_epibtx.w_reasons_tick_to);
    f.max_per_round = static_cast<int>(cfg_epibtx.w_reasons_max);
}

// Full trace diag — пишет каждый build_impl/add_path/push в stderr.
// Включается через LORR_EPIBTX_TRACE=1. Лог огромный (на 10K ticks с 16
// агентами — гигабайты), фильтруй tick range если нужно меньше.
//
// Env vars:
//   LORR_EPIBTX_TRACE=1                 — включить.
//   LORR_EPIBTX_TRACE_TICK_FROM=N       (default 0)
//   LORR_EPIBTX_TRACE_TICK_TO=N         (default 2e9 — без ограничения)
struct TraceFilter {
    bool enabled = false;
    int tick_from = 0;
    int tick_to = 2000000000;
    bool inited = false;
};
inline TraceFilter &trace_filter() {
    static TraceFilter f;
    return f;
}
inline void init_trace_filter() {
    auto &f = trace_filter();
    if (f.inited) return;
    f.inited = true;
    const auto &cfg_epibtx = get_config().planner.epibtx;
    f.enabled = cfg_epibtx.trace_enabled;
    f.tick_from = static_cast<int>(cfg_epibtx.trace_tick_from);
    f.tick_to = static_cast<int>(cfg_epibtx.trace_tick_to);
}
inline void update_trace_active(int tick) {
    auto &f = trace_filter();
    g_epibtx_debug_tick = tick;
    g_epibtx_debug_trace = f.enabled && tick >= f.tick_from && tick <= f.tick_to;
}

// Per-build attempt log buffer (TLS for async worker thread safety).
struct WAttempt {
    uint32_t op_idx;
    // 0=accept_first, 1=accept_chain, 2=multi_conflict,
    // 3=push_priority_too_high, 4=push_revisit_exceeded,
    // 5=push_in_curr_chain, 6=push_to_skipped_init,
    // 7=push_chain_failed, 8=push_chain_rejected.
    uint8_t outcome;
    uint32_t blocker;  // -1 if N/A
    // Only populated when outcome=2 (multi_conflict): list of (depth, type, cell_or_edge_id, blocker_id)
    // type: 0=vertex, 1=edge.
    std::vector<std::tuple<uint8_t, uint8_t, uint32_t, uint32_t>> multi_blockers;
};
inline thread_local bool g_wbuf_active = false;
inline thread_local std::vector<WAttempt> g_wbuf_attempts;
// Round-level counter (limits log volume per planning call).
inline thread_local int g_wbuf_round_logs = 0;

inline void wbuf_push(uint32_t op_idx, uint8_t outcome, uint32_t blocker) {
    if (g_wbuf_active) {
        g_wbuf_attempts.push_back({op_idx, outcome, blocker, {}});
    }
}
inline void wbuf_push_multi(uint32_t op_idx,
                     std::vector<std::tuple<uint8_t, uint8_t, uint32_t, uint32_t>> blockers) {
    if (g_wbuf_active) {
        g_wbuf_attempts.push_back({op_idx, 2, static_cast<uint32_t>(-1), std::move(blockers)});
    }
}
inline const char *outcome_str(uint8_t o) {
    switch (o) {
        case 0: return "accept_first_try";
        case 1: return "accept_via_chain";
        case 2: return "skip_multi_conflict";
        case 3: return "skip_push_priority_too_high";
        case 4: return "skip_push_revisit_exceeded";
        case 5: return "skip_push_in_curr_chain";
        case 6: return "skip_push_to_skipped_init";
        case 7: return "skip_push_chain_failed";
        case 8: return "skip_push_chain_rejected";
    }
    return "?";
}

inline const char *atype_char(ActionType a) {
    switch (a) {
        case ActionType::FORWARD: return "F";
        case ActionType::ROTATE: return "R";
        case ActionType::COUNTER_ROTATE: return "C";
        case ActionType::WAIT: return "W";
        default: return "?";
    }
}

inline std::string op_to_string(uint32_t op_idx) {
    if (op_idx >= get_operations().size()) return "?";
    const auto &op = get_operations()[op_idx];
    std::string s;
    for (const auto a : op) s += atype_char(a);
    return s;
}

// Fix B: CHAIN_DEAD_END propagation. Env-gated.
// =1: базовый mode (legacy) — multi_conflict считается "альтернативой".
// =2: strict — сканируем blockers; если все в curr_chain, multi_conflict
//     тоже chain block. Лечит target кейс tunnel-16 где RRF multi_conflict
//     со всеми chain members некорректно гасит CHAIN_DEAD_END сигнал.
[[nodiscard]] inline int chain_dead_end_mode() {
    return static_cast<int>(get_config().planner.epibtx.chain_dead_end_mode);
}
[[nodiscard]] inline bool chain_dead_end_enabled() {
    return chain_dead_end_mode() > 0;
}
[[nodiscard]] inline bool chain_dead_end_strict() {
    return chain_dead_end_mode() >= 2;
}

// Thread-local cap для max chain push depth в build_impl.
// uint32_t(-1) = unlimited (legacy). 0 = no push at all (Phase 1 of TWO_PHASE).
// Set/reset из solve() для multi-phase.
inline thread_local uint32_t g_max_chain_depth = static_cast<uint32_t>(-1);

// Thread-local override: если true, build() ставит inheritance_priority = 0
// вместо robots[r].priority. Это позволяет root build'у push'нуть ВСЕХ соседей
// (priority > 0 = все агенты с реальной task'ой). Используется в WAIT_RETRY
// pass для агентов с финальным desires=0 — они могли быть stuck'ом потому что
// inheritance=own не позволял им push'нуть ближнего соседа (его priority<own).
inline thread_local bool g_force_top_inheritance = false;

[[nodiscard]] inline bool opsel_stats_enabled() {
    return get_config().planner.epibtx.opsel_stats;
}

[[nodiscard]] inline bool diag_stats_enabled() {
    return get_config().planner.epibtx.diag_stats;
}

[[nodiscard]] inline uint32_t push_chain_bucket_index(uint32_t depth) {
    if (depth == 0) {
        return 0;
    }
    if (depth == 1) {
        return 1;
    }
    if (depth == 2) {
        return 2;
    }
    if (depth == 3) {
        return 3;
    }
    if (depth <= 5) {
        return 4;
    }
    if (depth <= 10) {
        return 5;
    }
    if (depth <= 20) {
        return 6;
    }
    return 7;
}

inline void log_opsel_stats_if_enabled(uint64_t run_considered, uint64_t run_accepted, uint64_t run_multi_skip) {
    if (!opsel_stats_enabled()) {
        return;
    }

    static uint64_t cum_considered = 0;
    static uint64_t cum_accepted = 0;
    static uint64_t cum_multi_skip = 0;

    cum_considered += run_considered;
    cum_accepted += run_accepted;
    cum_multi_skip += run_multi_skip;

    const double run_avg = (run_accepted > 0) ? static_cast<double>(run_considered) / static_cast<double>(run_accepted) : 0.0;
    const double run_skip_rate =
            (run_considered > 0) ? static_cast<double>(run_multi_skip) / static_cast<double>(run_considered) : 0.0;
    const double cum_avg = (cum_accepted > 0) ? static_cast<double>(cum_considered) / static_cast<double>(cum_accepted) : 0.0;
    const double cum_skip_rate =
            (cum_considered > 0) ? static_cast<double>(cum_multi_skip) / static_cast<double>(cum_considered) : 0.0;

    LOG(PLAN, DEBUG, "[straple_opsel_stats] planner=EPIBTX",
        " run_considered=", run_considered,
        " run_accepted=", run_accepted,
        " run_multi_conflict_skip=", run_multi_skip,
        " run_avg_considered_per_accept=", run_avg,
        " run_multi_conflict_skip_rate=", run_skip_rate,
        " cum_considered=", cum_considered,
        " cum_accepted=", cum_accepted,
        " cum_multi_conflict_skip=", cum_multi_skip,
        " cum_avg_considered_per_accept=", cum_avg,
        " cum_multi_conflict_skip_rate=", cum_skip_rate);
}

struct DiagDumpInput {
    int tick;
    const std::vector<uint64_t> *op_accept_histogram;
    uint32_t max_push_chain_depth;
    uint64_t push_chain_depths_sum;
    uint64_t push_chain_count;
    const std::array<uint64_t, 8> *push_chain_depth_buckets;
    uint64_t build_total;
    uint64_t build_accept_first_try;
    uint64_t build_accept_via_chain;
    uint64_t build_rejected;
    uint64_t build_timeout;
    uint64_t phase_init_smart_dist_us;
    uint64_t phase_init_robot_desires_us;
    uint64_t phase_init_seed_desires_us;
    uint64_t phase_solve_loop_us;
    uint64_t phase_cleanup_us;
    uint64_t agents_with_wait_final;
    uint64_t agents_with_movement_final;
    uint64_t agents_skipped_init_final;
    uint64_t visited_num_max;
    uint64_t visited_num_total;
};

inline void log_diag_stats_if_enabled(const DiagDumpInput &input) {
    if (!diag_stats_enabled()) {
        return;
    }

    const uint64_t total_accepted_for_pct = [&]() -> uint64_t {
        uint64_t sum = 0;
        for (const uint64_t count : *input.op_accept_histogram) {
            sum += count;
        }
        return sum;
    }();

    {
        std::vector<std::pair<uint64_t, uint32_t>> ranked;
        ranked.reserve(input.op_accept_histogram->size());
        for (uint32_t idx = 0; idx < input.op_accept_histogram->size(); idx++) {
            const uint64_t count = (*input.op_accept_histogram)[idx];
            if (count > 0) {
                ranked.emplace_back(count, idx);
            }
        }
        std::sort(ranked.begin(), ranked.end(), [](const auto &lhs, const auto &rhs) {
            if (lhs.first != rhs.first) {
                return lhs.first > rhs.first;
            }
            return lhs.second < rhs.second;
        });
        std::ostringstream oss;
        oss << "[epibtx_diag] tick=" << input.tick << " top_ops_accepted:";
        const uint32_t top_n = std::min<uint32_t>(10, static_cast<uint32_t>(ranked.size()));
        for (uint32_t i = 0; i < top_n; i++) {
            const uint32_t op_idx = ranked[i].second;
            const uint64_t count = ranked[i].first;
            const double pct = (total_accepted_for_pct > 0)
                                       ? 100.0 * static_cast<double>(count) / static_cast<double>(total_accepted_for_pct)
                                       : 0.0;
            oss << " op" << i << "(idx=" << op_idx << ",\"" << op_to_string(op_idx) << "\")="
                << count << "(" << pct << "%)";
        }
        LOG(PLAN, DEBUG, oss.str());
    }

    {
        const double avg_depth = (input.push_chain_count > 0)
                                         ? static_cast<double>(input.push_chain_depths_sum) /
                                                   static_cast<double>(input.push_chain_count)
                                         : 0.0;
        LOG(PLAN, DEBUG,
            "[epibtx_diag] push_chain: max_depth=", input.max_push_chain_depth,
            " avg_depth=", avg_depth,
            " count=", input.push_chain_count,
            " buckets[0,1,2,3,5,10,20,>20]=", (*input.push_chain_depth_buckets)[0],
            ",", (*input.push_chain_depth_buckets)[1],
            ",", (*input.push_chain_depth_buckets)[2],
            ",", (*input.push_chain_depth_buckets)[3],
            ",", (*input.push_chain_depth_buckets)[4],
            ",", (*input.push_chain_depth_buckets)[5],
            ",", (*input.push_chain_depth_buckets)[6],
            ",", (*input.push_chain_depth_buckets)[7]);
    }

    {
        const uint64_t total = input.build_total;
        const double pct_first = (total > 0) ? 100.0 * static_cast<double>(input.build_accept_first_try) /
                                                       static_cast<double>(total)
                                             : 0.0;
        const double pct_chain = (total > 0) ? 100.0 * static_cast<double>(input.build_accept_via_chain) /
                                                       static_cast<double>(total)
                                             : 0.0;
        const double pct_rej = (total > 0) ? 100.0 * static_cast<double>(input.build_rejected) /
                                                     static_cast<double>(total)
                                           : 0.0;
        const double pct_to = (total > 0) ? 100.0 * static_cast<double>(input.build_timeout) /
                                                    static_cast<double>(total)
                                          : 0.0;
        LOG(PLAN, DEBUG,
            "[epibtx_diag] build_outcomes: total=", total,
            " accepted_first=", input.build_accept_first_try, "(", pct_first, "%)",
            " accepted_chain=", input.build_accept_via_chain, "(", pct_chain, "%)",
            " rejected=", input.build_rejected, "(", pct_rej, "%)",
            " timeout=", input.build_timeout, "(", pct_to, "%)");
    }

    {
        const uint64_t total_us = input.phase_init_smart_dist_us + input.phase_init_robot_desires_us +
                                  input.phase_init_seed_desires_us + input.phase_solve_loop_us +
                                  input.phase_cleanup_us;
        LOG(PLAN, DEBUG,
            "[epibtx_diag] phase_us: init_dist=", input.phase_init_smart_dist_us,
            " init_des=", input.phase_init_robot_desires_us,
            " seed=", input.phase_init_seed_desires_us,
            " solve=", input.phase_solve_loop_us,
            " cleanup=", input.phase_cleanup_us,
            " total=", total_us);
    }

    {
        const uint64_t total = input.agents_with_wait_final + input.agents_with_movement_final;
        const double pct_wait = (total > 0) ? 100.0 * static_cast<double>(input.agents_with_wait_final) /
                                                      static_cast<double>(total)
                                            : 0.0;
        const double pct_mov = (total > 0) ? 100.0 * static_cast<double>(input.agents_with_movement_final) /
                                                     static_cast<double>(total)
                                           : 0.0;
        LOG(PLAN, DEBUG,
            "[epibtx_diag] final_state: total=", total,
            " wait=", input.agents_with_wait_final, "(", pct_wait, "%)",
            " movement=", input.agents_with_movement_final, "(", pct_mov, "%)",
            " skipped_init=", input.agents_skipped_init_final);
    }

    LOG(PLAN, DEBUG, "[epibtx_diag] visits: max_per_agent=", input.visited_num_max,
        " total_visits=", input.visited_num_total);
}

// Forward declare для использования из recompute_order_and_power (STUCK_TIE_BREAK).
// Determine definition ниже в файле (line ~1669).

// idea 17.3 (cross-tick congestion-EMA, порт CongestionState из EPIBT15/34).
// Глобальный TU-static аккумулятор клеточных визитов из принятых планов прошлых
// тиков. Индексируется по pos (1-based map cell); size == get_map().get_size()
// (rows*cols+1, включает sentinel cell 0). Между тиками умножается на decay,
// commit делается ровно один раз на реальный тик (см. solve()). Read-lift в
// get_smart_dist_IMPL и commit активны ТОЛЬКО при congestion_lambda > 0 →
// при default 0.0 вектор никогда не ресайзится/не читается/не пишется, и
// EPIBTX байт-в-байт совпадает с flagship.
inline std::vector<float> g_epibtx_congestion;

// Stamp последнего commit'а congestion (g_epibtx_debug_tick на момент commit).
// Инициализирован -2, чтобы отличаться от cold g_epibtx_debug_tick == -1 и от
// любого валидного tick >= 0 → первый solve() всегда коммитит. Защищает от
// double-count при double-pass dispatch (второй solve() того же тика видит тот
// же stamp и пропускает commit).
inline int g_epibtx_congestion_last_commit_tick = -2;

// Ленивый resize аккумулятора под текущую карту (zero-fill при смене размера).
// Вызывается ТОЛЬКО при congestion_lambda > 0.
inline void ensure_epibtx_congestion_sized() {
    const std::size_t map_size = static_cast<std::size_t>(get_map().get_size());
    if (g_epibtx_congestion.size() != map_size) {
        g_epibtx_congestion.assign(map_size, 0.0f);
    }
}

// Мультипликативный decay всего аккумулятора. decay <= 0 → полный reset,
// decay >= 1 → без затухания (no-op).
inline void decay_epibtx_congestion(double decay) {
    if (decay <= 0.0) {
        std::fill(g_epibtx_congestion.begin(), g_epibtx_congestion.end(), 0.0f);
        return;
    }
    if (decay >= 1.0) {
        return;
    }
    const float decay_f = static_cast<float>(decay);
    for (float &v: g_epibtx_congestion) {
        v *= decay_f;
    }
}


inline DeadlockForceState &epibtx_deadlock_state() {
    static DeadlockForceState inst;
    return inst;
}

} // namespace straple
