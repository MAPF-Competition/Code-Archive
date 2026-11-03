#include <planner/epibt/plan_stats.hpp>

#include <environment/graph.hpp>
#include <environment/map.hpp>
#include <environment/position.hpp>

#include <utils/log.hpp>

#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>
#include <climits>


namespace straple {

bool plan_stats_enabled() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        const char *p = std::getenv("LORR_STRAPLE_PLAN_STATS");
        enabled = (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
    }
    return enabled;
}

bool plan_stats_verbose_enabled() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        const char *p = std::getenv("LORR_STRAPLE_PLAN_STATS_VERBOSE");
        enabled = (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
    }
    return enabled;
}

namespace {

uint32_t bucket_of_share(double share) {
    // share in [0.0, 1.0].
    if (share <= 0.05) return 0;
    if (share <= 0.25) return 1;
    if (share <= 0.50) return 2;
    if (share <= 0.75) return 3;
    return 4;
}

const char *bucket_name(uint32_t b) {
    switch (b) {
        case 0: return "0-5%";
        case 1: return "5-25%";
        case 2: return "25-50%";
        case 3: return "50-75%";
        case 4: return "75-100%";
    }
    return "?";
}

} // namespace

void PlanStats::init(const std::string &name, uint32_t robots_n,
                     uint32_t plan_steps, uint32_t op_l,
                     uint32_t action_cost_v) {
    planner_name = name;
    n_robots = robots_n;
    min_plan_steps = plan_steps;
    op_len = op_l;
    action_cost = action_cost_v;

    build_attempted.assign(min_plan_steps, 0);
    build_accepted.assign(min_plan_steps, 0);
    build_failed.assign(min_plan_steps, 0);
    build_finished_skip.assign(min_plan_steps, 0);
    build_skipped_init.assign(min_plan_steps, 0);

    const uint32_t tail_n = (min_plan_steps > 0) ? (min_plan_steps - 1) : 0;
    tail_off_graph.assign(tail_n, 0);
    tail_task_done.assign(tail_n, 0);
    tail_conflict_skip.assign(tail_n, 0);
    tail_normal.assign(tail_n, 0);
}

void PlanStats::tally_action_distribution(
        const std::vector<std::vector<ActionType>> &agent_horizon,
        const std::vector<uint32_t> &start_nodes_for_walk) {
    if (agent_horizon.empty() || start_nodes_for_walk.empty()) {
        return;
    }
    const uint32_t map_size = get_map().get_size();
    if (map_size == 0) {
        return;
    }

    // For each cell, count how many (agent, step) tuples result in the agent
    // BEING ON that cell while doing F/R/W. Walk per-agent path through
    // operations_map nodes_path-equivalent: но мы не имеем готового path
    // на горизонт — у нас есть только agent_horizon с действиями. Так что
    // считаем грубо: для каждого (r, step), если действие = F/R/W/CR/CCR,
    // увеличиваем counter на cell где находится агент в начале step.
    //
    // Cell at step s computed by walking from start_nodes_for_walk[r] и
    // применяя actions [0..s-1] через Position::simulate. Это копия
    // концептуального path executor'а.

    std::vector<uint64_t> cell_F(map_size, 0);
    std::vector<uint64_t> cell_R(map_size, 0);
    std::vector<uint64_t> cell_W(map_size, 0);
    std::vector<uint64_t> cell_total(map_size, 0);

    for (uint32_t r = 0; r < agent_horizon.size() && r < start_nodes_for_walk.size(); r++) {
        const uint32_t start_node = start_nodes_for_walk[r];
        if (start_node == 0) continue;
        Position p = get_graph().get_pos(start_node);
        for (size_t s = 0; s < agent_horizon[r].size(); s++) {
            const uint32_t cell = p.get_pos();
            if (cell == 0 || cell >= map_size) {
                break;
            }
            const ActionType a = agent_horizon[r][s];
            cell_total[cell]++;
            switch (a) {
                case ActionType::FORWARD:
                    cell_F[cell]++;
                    break;
                case ActionType::ROTATE:
                case ActionType::COUNTER_ROTATE:
                    cell_R[cell]++;
                    break;
                case ActionType::WAIT:
                default:
                    cell_W[cell]++;
                    break;
            }
            // Advance position simulating action.
            p = p.simulate(a);
            if (!p.is_valid()) {
                break;
            }
        }
    }

    cells_total = 0;
    for (uint32_t c = 1; c < map_size; c++) {
        if (!get_map().is_free(c)) continue;
        cells_total++;
        if (cell_total[c] == 0) continue;
        const double share_F = static_cast<double>(cell_F[c]) / cell_total[c];
        const double share_R = static_cast<double>(cell_R[c]) / cell_total[c];
        const double share_W = static_cast<double>(cell_W[c]) / cell_total[c];
        bucket_F[bucket_of_share(share_F)]++;
        bucket_R[bucket_of_share(share_R)]++;
        bucket_W[bucket_of_share(share_W)]++;
    }
}

void PlanStats::tally_stuck_agents(const std::vector<uint64_t> &per_agent_accepts) {
    stuck_agents = 0;
    for (uint64_t a: per_agent_accepts) {
        if (a == 0) {
            stuck_agents++;
        }
    }
}

GlobalPlanStatsAccumulator &get_plan_stats_accumulator() {
    static GlobalPlanStatsAccumulator acc;
    return acc;
}

namespace {
extern "C" void plan_stats_atexit_dump() {
    if (plan_stats_enabled()) {
        get_plan_stats_accumulator().log_summary();
    }
}

struct AtExitRegistrar {
    AtExitRegistrar() {
        // C-style atexit работает даже при normal main()-return; для _exit()
        // не работает (это ожидаемо, lifelong часто завершается через _exit).
        // Workaround: периодический dump каждые DUMP_EVERY_N calls (см.
        // log_if_enabled).
        std::atexit(plan_stats_atexit_dump);
    }
};
static AtExitRegistrar g_registrar;

constexpr uint64_t DUMP_SUMMARY_EVERY_N_CALLS = 50;
} // namespace

void GlobalPlanStatsAccumulator::absorb(const PlanStats &ps) {
    if (planner_name.empty()) {
        planner_name = ps.planner_name;
    }
    calls++;
    if (ps.solve_timed_out) {
        timed_out_calls++;
    }
    for (size_t s = 0; s < ps.build_attempted.size(); s++) {
        total_attempted += ps.build_attempted[s];
        total_accepted += ps.build_accepted[s];
        total_failed += ps.build_failed[s];
        total_finished_skip += ps.build_finished_skip[s];
        total_skipped_init_skip += ps.build_skipped_init[s];
    }
    for (size_t s = 0; s < ps.tail_off_graph.size(); s++) {
        total_tail_off += ps.tail_off_graph[s];
        total_tail_done += ps.tail_task_done[s];
        total_tail_conflict += ps.tail_conflict_skip[s];
        total_tail_normal += ps.tail_normal[s];
    }
    total_lns_iters += ps.lns_iters_total;
    total_lns_accepted += ps.lns_iters_accepted;
    if (ps.stuck_agents < stuck_agents_min) stuck_agents_min = ps.stuck_agents;
    if (ps.stuck_agents > stuck_agents_max) stuck_agents_max = ps.stuck_agents;
    stuck_agents_sum += ps.stuck_agents;
    for (uint32_t b = 0; b < 5; b++) {
        sum_W[b] += ps.bucket_W[b];
        sum_R[b] += ps.bucket_R[b];
        sum_F[b] += ps.bucket_F[b];
    }
}

namespace {

// Sidecar JSON-файл с агрегированными plan_stats метриками. Пишется
// перезаписью каждого log_summary'я. Путь:
//   <LORR_OUT_JSON>.plan_stats.json  если задан LORR_OUT_JSON.
// Прочитать может scripts/benchmark.py — это стабильный JSON-источник
// для CSV-метрик (а не парсинг stderr-логов).
void write_summary_json_if_enabled(const GlobalPlanStatsAccumulator &acc) {
    const char *out_json_env = std::getenv("LORR_OUT_JSON");
    if (out_json_env == nullptr || out_json_env[0] == '\0') {
        return;
    }
    const std::string path = std::string(out_json_env) + ".plan_stats.json";
    FILE *fp = std::fopen(path.c_str(), "w");
    if (fp == nullptr) {
        return;
    }
    const double accept_rate =
            (acc.total_attempted > 0)
                    ? static_cast<double>(acc.total_accepted) / acc.total_attempted
                    : 0.0;
    const double avg_stuck =
            (acc.calls > 0) ? static_cast<double>(acc.stuck_agents_sum) / acc.calls : 0.0;
    const double lns_accept_rate =
            (acc.total_lns_iters > 0)
                    ? static_cast<double>(acc.total_lns_accepted) / acc.total_lns_iters
                    : 0.0;
    const auto avg = [&](uint64_t v) {
        return (acc.calls > 0) ? static_cast<double>(v) / acc.calls : 0.0;
    };
    std::fprintf(fp,
            "{"
            "\"planner\":\"%s\","
            "\"calls\":%llu,"
            "\"timed_out_calls\":%llu,"
            "\"build_attempted\":%llu,"
            "\"build_accepted\":%llu,"
            "\"build_failed\":%llu,"
            "\"build_accept_rate\":%.6f,"
            "\"build_finished_skip\":%llu,"
            "\"build_skipped_init\":%llu,"
            "\"tail_off_graph\":%llu,"
            "\"tail_task_done\":%llu,"
            "\"tail_conflict_skip\":%llu,"
            "\"tail_normal\":%llu,"
            "\"lns_iters\":%llu,"
            "\"lns_accepted\":%llu,"
            "\"lns_accept_rate\":%.6f,"
            "\"stuck_agents_avg\":%.6f,"
            "\"stuck_agents_min\":%llu,"
            "\"stuck_agents_max\":%llu,"
            "\"W_avg\":[%.4f,%.4f,%.4f,%.4f,%.4f],"
            "\"R_avg\":[%.4f,%.4f,%.4f,%.4f,%.4f],"
            "\"F_avg\":[%.4f,%.4f,%.4f,%.4f,%.4f]"
            "}\n",
            acc.planner_name.c_str(),
            (unsigned long long) acc.calls,
            (unsigned long long) acc.timed_out_calls,
            (unsigned long long) acc.total_attempted,
            (unsigned long long) acc.total_accepted,
            (unsigned long long) acc.total_failed,
            accept_rate,
            (unsigned long long) acc.total_finished_skip,
            (unsigned long long) acc.total_skipped_init_skip,
            (unsigned long long) acc.total_tail_off,
            (unsigned long long) acc.total_tail_done,
            (unsigned long long) acc.total_tail_conflict,
            (unsigned long long) acc.total_tail_normal,
            (unsigned long long) acc.total_lns_iters,
            (unsigned long long) acc.total_lns_accepted,
            lns_accept_rate,
            avg_stuck,
            (unsigned long long) acc.stuck_agents_min,
            (unsigned long long) acc.stuck_agents_max,
            avg(acc.sum_W[0]), avg(acc.sum_W[1]), avg(acc.sum_W[2]),
            avg(acc.sum_W[3]), avg(acc.sum_W[4]),
            avg(acc.sum_R[0]), avg(acc.sum_R[1]), avg(acc.sum_R[2]),
            avg(acc.sum_R[3]), avg(acc.sum_R[4]),
            avg(acc.sum_F[0]), avg(acc.sum_F[1]), avg(acc.sum_F[2]),
            avg(acc.sum_F[3]), avg(acc.sum_F[4]));
    std::fclose(fp);
}

} // namespace

void GlobalPlanStatsAccumulator::log_summary() const {
    if (calls == 0) {
        return;
    }
    // sidecar JSON для CSV-парсера benchmark.py (стабильный источник, не logs).
    write_summary_json_if_enabled(*this);
    const double accept_rate =
            (total_attempted > 0)
                    ? static_cast<double>(total_accepted) / total_attempted
                    : 0.0;
    const double avg_stuck =
            (calls > 0) ? static_cast<double>(stuck_agents_sum) / calls : 0.0;
    const double lns_accept_rate =
            (total_lns_iters > 0)
                    ? static_cast<double>(total_lns_accepted) / total_lns_iters
                    : 0.0;

    std::ostringstream oss;
    oss << "[straple_plan_stats_TOTAL] planner=" << planner_name
        << " calls=" << calls
        << " timed_out_calls=" << timed_out_calls
        << " build_attempted=" << total_attempted
        << " build_accepted=" << total_accepted
        << " build_failed=" << total_failed
        << " build_accept_rate=" << accept_rate
        << " build_finished_skip=" << total_finished_skip
        << " build_skipped_init=" << total_skipped_init_skip
        << " tail_off_graph=" << total_tail_off
        << " tail_task_done=" << total_tail_done
        << " tail_conflict_skip=" << total_tail_conflict
        << " tail_normal=" << total_tail_normal
        << " lns_iters=" << total_lns_iters
        << " lns_accepted=" << total_lns_accepted
        << " lns_accept_rate=" << lns_accept_rate
        << " stuck_agents_avg=" << avg_stuck
        << " stuck_agents_min=" << stuck_agents_min
        << " stuck_agents_max=" << stuck_agents_max;

    // Average bucket cells per call.
    if (calls > 0) {
        oss << " W_avg=[";
        for (uint32_t b = 0; b < 5; b++) {
            if (b > 0) oss << ',';
            oss << bucket_name(b) << ':'
                << static_cast<double>(sum_W[b]) / calls;
        }
        oss << "] R_avg=[";
        for (uint32_t b = 0; b < 5; b++) {
            if (b > 0) oss << ',';
            oss << bucket_name(b) << ':'
                << static_cast<double>(sum_R[b]) / calls;
        }
        oss << "] F_avg=[";
        for (uint32_t b = 0; b < 5; b++) {
            if (b > 0) oss << ',';
            oss << bucket_name(b) << ':'
                << static_cast<double>(sum_F[b]) / calls;
        }
        oss << ']';
    }
    LOG(PLAN, DEBUG, oss.str());
}

void PlanStats::log_if_enabled(int planner_tick) const {
    if (!plan_stats_enabled()) {
        return;
    }
    // Absorb into global accumulator BEFORE emitting line, so summary
    // covers all calls.
    auto &acc = get_plan_stats_accumulator();
    acc.absorb(*this);
    // Sidecar JSON всегда актуален после absorb. Это relatively cheap
    // (~50us write) и решает проблему _exit без atexit.
    write_summary_json_if_enabled(acc);
    if (acc.calls % DUMP_SUMMARY_EVERY_N_CALLS == 0) {
        // Periodic stderr summary в течение run'а — для дебага.
        acc.log_summary();
    }

    uint64_t total_attempted = 0;
    uint64_t total_accepted = 0;
    uint64_t total_failed = 0;
    uint64_t total_finished_skip = 0;
    uint64_t total_skipped_init = 0;
    for (size_t s = 0; s < build_attempted.size(); s++) {
        total_attempted += build_attempted[s];
        total_accepted += build_accepted[s];
        total_failed += build_failed[s];
        total_finished_skip += build_finished_skip[s];
        total_skipped_init += build_skipped_init[s];
    }
    uint64_t total_tail_off = 0;
    uint64_t total_tail_done = 0;
    uint64_t total_tail_conflict = 0;
    uint64_t total_tail_normal = 0;
    for (size_t s = 0; s < tail_off_graph.size(); s++) {
        total_tail_off += tail_off_graph[s];
        total_tail_done += tail_task_done[s];
        total_tail_conflict += tail_conflict_skip[s];
        total_tail_normal += tail_normal[s];
    }

    const double accept_rate =
            (total_attempted > 0) ? static_cast<double>(total_accepted) / total_attempted : 0.0;

    std::ostringstream oss;
    oss << "[straple_plan_stats] planner=" << planner_name;
    if (planner_tick >= 0) {
        oss << " tick=" << planner_tick;
    }
    oss << " n_robots=" << n_robots
        << " plan_steps=" << min_plan_steps
        << " op_len=" << op_len
        << " action_cost=" << action_cost
        << " steps_completed=" << solve_steps_completed
        << " timed_out=" << (solve_timed_out ? 1 : 0)
        << " skipped_init=" << skipped_init_count
        << " build_attempted=" << total_attempted
        << " build_accepted=" << total_accepted
        << " build_failed=" << total_failed
        << " build_accept_rate=" << accept_rate
        << " build_finished_skip=" << total_finished_skip
        << " build_skipped_init=" << total_skipped_init
        << " tail_off_graph=" << total_tail_off
        << " tail_task_done=" << total_tail_done
        << " tail_conflict_skip=" << total_tail_conflict
        << " tail_normal=" << total_tail_normal
        << " stuck_agents=" << stuck_agents
        << " lns_iters=" << lns_iters_total
        << " lns_accepted=" << lns_iters_accepted
        << " cells_total=" << cells_total
        << " W_buckets=[";
    for (uint32_t b = 0; b < 5; b++) {
        if (b > 0) oss << ',';
        oss << bucket_name(b) << ':' << bucket_W[b];
    }
    oss << "] R_buckets=[";
    for (uint32_t b = 0; b < 5; b++) {
        if (b > 0) oss << ',';
        oss << bucket_name(b) << ':' << bucket_R[b];
    }
    oss << "] F_buckets=[";
    for (uint32_t b = 0; b < 5; b++) {
        if (b > 0) oss << ',';
        oss << bucket_name(b) << ':' << bucket_F[b];
    }
    oss << ']';
    LOG(PLAN, DEBUG, oss.str());

    if (plan_stats_verbose_enabled()) {
        // Per-step breakdown.
        for (size_t s = 0; s < build_attempted.size(); s++) {
            const double rate =
                    (build_attempted[s] > 0)
                            ? static_cast<double>(build_accepted[s]) / build_attempted[s]
                            : 0.0;
            std::ostringstream step_oss;
            step_oss << "[straple_plan_stats]   step=" << s
                     << " attempted=" << build_attempted[s]
                     << " accepted=" << build_accepted[s]
                     << " failed=" << build_failed[s]
                     << " accept_rate=" << rate
                     << " finished_skip=" << build_finished_skip[s]
                     << " skipped_init=" << build_skipped_init[s];
            if (s < tail_off_graph.size()) {
                step_oss << " tail_off=" << tail_off_graph[s]
                         << " tail_done=" << tail_task_done[s]
                         << " tail_conflict=" << tail_conflict_skip[s]
                         << " tail_normal=" << tail_normal[s];
            }
            LOG(PLAN, DEBUG, step_oss.str());
        }
    }
}

} // namespace straple
