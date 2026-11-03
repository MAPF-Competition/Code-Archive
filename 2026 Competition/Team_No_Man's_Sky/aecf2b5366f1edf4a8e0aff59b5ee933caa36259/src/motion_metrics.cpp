#include "motion_metrics.hpp"

#include <environment/environment_series.hpp>
#include <planner/traffic_flow/traffic_flow_series.hpp>
#include <utils/resource_series.hpp>
#include <environment/info.hpp>
#include <executor/epibtx_series.hpp>
#include <executor/executor_series.hpp>
#include <planner/planner_metrics.hpp>
#include <scheduler/scheduler_metrics.hpp>
#include <bridge/world.hpp>
#include <scheduler/scheduler_series.hpp>
#include <utils/config.hpp>
#include "nlohmann/json.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace straple {

namespace {

using ojson = nlohmann::ordered_json;

// Разворачивает строку actualPaths одного агента в по-тиковую
// последовательность действий. Формат (см. Simulator::actual_path_to_json):
//   "[(step,row,col,ori,cnt):(A d,A d,...)][(step,...):(A d,...)]..."
// где A ∈ {F,R,C,T,W}, d — длительность действия в тиках. "A d" → d копий A.
[[nodiscard]] std::vector<char> parse_agent_actions(const std::string &s) {
    std::vector<char> acts;
    size_t i = 0;
    while (i < s.size()) {
        const size_t open = s.find("):(", i);
        if (open == std::string::npos) {
            break;
        }
        const size_t start = open + 3;          // первый символ после "):("
        const size_t close = s.find(")]", start);
        if (close == std::string::npos) {
            break;
        }
        size_t p = start;
        while (p < close) {
            while (p < close && (s[p] == ' ' || s[p] == ',')) {
                p++;
            }
            if (p >= close) {
                break;
            }
            const char action = s[p];
            p++;
            while (p < close && s[p] == ' ') {
                p++;
            }
            int duration = 0;
            bool has_digit = false;
            while (p < close && s[p] >= '0' && s[p] <= '9') {
                duration = duration * 10 + (s[p] - '0');
                p++;
                has_digit = true;
            }
            if (!has_digit) {
                duration = 1;
            }
            for (int k = 0; k < duration; k++) {
                acts.push_back(action);
            }
            while (p < close && s[p] != ',') {
                p++;
            }
        }
        i = close + 2;
    }
    return acts;
}

// Направления ActionModelWithRotate: 0=E(col+1) 1=S(row+1) 2=W(col-1) 3=N(row-1)
// (get_real_locations / heatmap.cpp). Индекс = orientation.
constexpr int kDirDRow[4] = {0, 1, 0, -1};
constexpr int kDirDCol[4] = {1, 0, -1, 0};

// Реконструирует ПО-ТИКОВУЮ клеточную позицию (row*cell_key_mult+col) агента из
// actualPaths — точный порт heatmap.cpp::accumulate_agent / ActionModelWithRotate.
// F завершает переход в соседнюю клетку каждые action_cost тиков; поворот R (CR)
// = +1 (по часовой), C (CCR) = +3 (против). counter/current примитива
// ПЕРСИСТЕНТНЫ сквозь границы чанков (reset только на старте). Задержка: W во
// время незавершённого примитива замораживает counter (агент стоит, прогресс
// держится).
//
// ВАЖНО про источник позиции: row/col/ori в заголовках чанков (кроме ПЕРВОГО) —
// сталы. Simulator::actual_path_to_json (unmodifiable) сериализует
// snapshot_states[i][0] (=старт) во ВСЕ заголовки, поэтому позиция берётся из
// СТАРТА (первый заголовок = истинное стартовое состояние) + интегрирования
// действий; промежуточные заголовки дают лишь start_tick. Re-anchor на
// заголовки был бы сбросом агента в старт-клетку каждые chunk_size тиков.
// Трейлинг незакрытых тиков forward-fill'ится последней клеткой (агент
// припаркован). Возвращает cell[t] для t∈[0,makespan) (или -1 до первого тика).
[[nodiscard]] std::vector<long long> reconstruct_cells(const std::string &s, int action_cost,
                                                       int makespan, long long cell_key_mult) {
    std::vector<long long> pos(static_cast<size_t>(makespan), -1);
    if (action_cost <= 0) {
        action_cost = 1;
    }
    int row = 0, col = 0, orient = 0;
    bool have_start = false;
    int counter = 0;
    char current = 'N';                              // 'N' = нет in-progress примитива
    size_t i = 0;
    while (i < s.size()) {
        const size_t open = s.find("[(", i);
        if (open == std::string::npos) {
            break;
        }
        const size_t hdr_end = s.find("):(", open);
        if (hdr_end == std::string::npos) {
            break;
        }
        const size_t close = s.find(")]", hdr_end + 3);
        if (close == std::string::npos) {
            break;
        }
        // Заголовок: step,row,col,ori,cnt. start_tick нужен всегда; row/col/ori —
        // ТОЛЬКО из первого заголовка (истинный старт; далее они сталы).
        int hv[4] = {0, 0, 0, 0};
        int hi = 0, cur = 0;
        bool neg = false, has_digit = false;
        for (size_t p = open + 2; p < hdr_end && hi < 4; p++) {
            const char ch = s[p];
            if (ch == '-') {
                neg = true;
            } else if (ch >= '0' && ch <= '9') {
                cur = cur * 10 + (ch - '0');
                has_digit = true;
            } else if (ch == ',') {
                if (has_digit) {
                    hv[hi++] = neg ? -cur : cur;
                }
                cur = 0;
                neg = false;
                has_digit = false;
            }
        }
        if (hi < 4 && has_digit) {
            hv[hi++] = neg ? -cur : cur;
        }
        int t = hv[0];
        if (!have_start) {
            row = hv[1];
            col = hv[2];
            orient = ((hv[3] % 4) + 4) % 4;
            have_start = true;
        }
        // Действия сегмента: "A d" → d тиков действия A.
        size_t p = hdr_end + 3;
        while (p < close) {
            while (p < close && (s[p] == ' ' || s[p] == ',')) {
                p++;
            }
            if (p >= close) {
                break;
            }
            const char action = s[p++];
            while (p < close && s[p] == ' ') {
                p++;
            }
            int dur = 0;
            bool d_digit = false;
            while (p < close && s[p] >= '0' && s[p] <= '9') {
                dur = dur * 10 + (s[p] - '0');
                p++;
                d_digit = true;
            }
            if (!d_digit) {
                dur = 1;
            }
            for (int k = 0; k < dur; k++) {
                if (t >= 0 && t < makespan) {
                    pos[static_cast<size_t>(t)] =
                            static_cast<long long>(row) * cell_key_mult + col;
                }
                char executed = action;
                if (counter > 0 && current != 'N') {
                    if (action == 'W') {
                        t++;
                        continue;                       // delay-freeze: держим клетку/counter
                    }
                    executed = current;                 // продолжаем текущий примитив
                }
                if (executed == 'F') {
                    if (++counter >= action_cost) {
                        counter = 0;
                        row += kDirDRow[orient];
                        col += kDirDCol[orient];
                        current = 'N';
                    } else {
                        current = 'F';
                    }
                } else if (executed == 'R') {
                    if (++counter >= action_cost) {
                        counter = 0;
                        orient = (orient + 1) % 4;
                        current = 'N';
                    } else {
                        current = 'R';
                    }
                } else if (executed == 'C') {
                    if (++counter >= action_cost) {
                        counter = 0;
                        orient = (orient + 3) % 4;       // counter-clockwise
                        current = 'N';
                    } else {
                        current = 'C';
                    }
                } else {
                    current = 'N';
                }
                t++;
            }
            while (p < close && s[p] != ',') {
                p++;
            }
        }
        i = close + 2;
    }
    // Трейлинг незакрытых тиков → последняя известная клетка (агент припаркован).
    long long last_cell = -1;
    for (size_t tt = 0; tt < pos.size(); tt++) {
        if (pos[tt] >= 0) {
            last_cell = pos[tt];
        } else if (last_cell >= 0) {
            pos[tt] = last_cell;
        }
    }
    return pos;
}

// Парсит actualSchedule одного агента: "t:task,t:task,..." (change-log
// назначений; task=-1 → агент без задачи). См. TaskManager::actual_schedule.
// Парсит actualSchedule одного агента: "t:task,t:task,..." (change-log
// назначений; task=-1 → агент без задачи). См. TaskManager::actual_schedule.
[[nodiscard]] std::vector<std::pair<int, int>> parse_schedule(const std::string &s) {
    std::vector<std::pair<int, int>> out;
    size_t i = 0;
    while (i < s.size()) {
        const size_t colon = s.find(':', i);
        if (colon == std::string::npos) {
            break;
        }
        const int timestep = std::atoi(s.substr(i, colon - i).c_str());
        const size_t comma = s.find(',', colon + 1);
        const std::string tok = (comma == std::string::npos)
                ? s.substr(colon + 1)
                : s.substr(colon + 1, comma - colon - 1);
        out.emplace_back(timestep, std::atoi(tok.c_str()));
        if (comma == std::string::npos) {
            break;
        }
        i = comma + 1;
    }
    return out;
}

[[nodiscard]] double stdev_safe(const std::vector<double> &values) {
    if (values.size() < 2) {
        return 0.0;
    }
    double mean = 0.0;
    for (const double v: values) {
        mean += v;
    }
    mean /= static_cast<double>(values.size());
    double acc = 0.0;
    for (const double v: values) {
        acc += (v - mean) * (v - mean);
    }
    return std::sqrt(acc / static_cast<double>(values.size() - 1));
}

// Перцентиль (nearest-rank) по УЖЕ ОТСОРТИРОВАННОМУ по возрастанию вектору.
// q ∈ [0,1]. Пустой вход → 0. Используется для распределения времени жизни
// задачи (p50/p90/p99) — средняя его прячет (правый хвост: пара задач голодает).
[[nodiscard]] int percentile_sorted(const std::vector<int> &sorted_values, double q) {
    if (sorted_values.empty()) {
        return 0;
    }
    double rank = q * static_cast<double>(sorted_values.size() - 1);
    long idx = static_cast<long>(rank + 0.5);
    if (idx < 0) {
        idx = 0;
    }
    if (idx >= static_cast<long>(sorted_values.size())) {
        idx = static_cast<long>(sorted_values.size()) - 1;
    }
    return sorted_values[static_cast<size_t>(idx)];
}

// То же для double-величин (тайминги solve_ms по boundary/run'ам).
[[nodiscard]] double percentile_sorted_ms(const std::vector<double> &sorted_values, double q) {
    if (sorted_values.empty()) {
        return 0.0;
    }
    double rank = q * static_cast<double>(sorted_values.size() - 1);
    long idx = static_cast<long>(rank + 0.5);
    if (idx < 0) {
        idx = 0;
    }
    if (idx >= static_cast<long>(sorted_values.size())) {
        idx = static_cast<long>(sorted_values.size()) - 1;
    }
    return sorted_values[static_cast<size_t>(idx)];
}

// Имя enum-значения через его operator<< (info.hpp / config.hpp печатают
// PlannerType::EPIBTX_LNS → "EPIBTX_LNS" и т.п.).
template <typename EnumT>
[[nodiscard]] std::string enum_label(const EnumT value) {
    std::ostringstream out;
    out << value;
    return out.str();
}

// === Полный снимок рантайм-конфига → out.json["config"] ======================
// Источник истины о фактической параметризации прогона (после env-override):
// восстановление конфига по памяти/истории команд запрещено baseline-протоколом.
// benchmark.py разворачивает это дерево в CSV-колонки config.* автоматически —
// новое поле достаточно добавить сюда, колонку в CSV руками заводить не нужно.
// При добавлении поля в config.hpp — добавить его и здесь (полнота = инвариант).

[[nodiscard]] ojson epibt_config_json(const straple::config::EpibtConfig &e) {
    ojson j;
    j["depth"] = e.depth;
    j["revisit"] = e.revisit;
    j["op_weight_lambda"] = e.op_weight_lambda;
    j["op_weight_agg"] = enum_label(e.op_weight_agg);
    j["op_weight_gamma"] = e.op_weight_gamma;
    j["traffic_lambda"] = e.traffic_lambda;
    j["traffic_decay"] = e.traffic_decay;
    j["traffic_mode"] = enum_label(e.traffic_mode);
    j["tflow_lambda"] = e.tflow_lambda;
    j["tflow_prefix"] = e.tflow_prefix;
    j["tflow_iter_multiplier"] = e.tflow_iter_multiplier;
    j["tflow_congestion_weight"] = e.tflow_congestion_weight;
    j["tflow_edge_congestion_weight"] = e.tflow_edge_congestion_weight;
    j["tflow_use_hm_heuristic"] = e.tflow_use_hm_heuristic;
    j["tflow_multiplicative_cost"] = e.tflow_multiplicative_cost;
    j["tflow_deadline_ms"] = e.tflow_deadline_ms;
    j["tflow_recompute_every"] = e.tflow_recompute_every;
    j["tflow_off_path_lambda"] = e.tflow_off_path_lambda;
    j["tflow_off_path_cap"] = e.tflow_off_path_cap;
    j["tflow_replace_hm"] = e.tflow_replace_hm;
    j["tflow_guide"] = e.tflow_guide;
    j["tflow_guide_lambda"] = e.tflow_guide_lambda;
    j["tflow_guide_mode"] = e.tflow_guide_mode;
    j["tflow_follow"] = e.tflow_follow;
    j["tflow_reward_lambda"] = e.tflow_reward_lambda;
    j["tflow_penalty_lambda"] = e.tflow_penalty_lambda;
    j["tflow_free_radius"] = e.tflow_free_radius;
    j["tflow_follow_penalty_cap"] = e.tflow_follow_penalty_cap;
    j["tflow_follow_lookahead"] = e.tflow_follow_lookahead;
    j["tflow_follow_use_dhm"] = e.tflow_follow_use_dhm;
    j["tflow_follow_bg_min_period_ms"] = e.tflow_follow_bg_min_period_ms;
    j["tflow_penalty_connectivity_scale"] = e.tflow_penalty_connectivity_scale;
    j["tflow_connectivity_radius"] = e.tflow_connectivity_radius;
    j["tflow_congestion_penalty_lambda"] = e.tflow_congestion_penalty_lambda;
    j["tflow_follow_trace"] = e.tflow_follow_trace;
    j["multi_conflict"] = e.multi_conflict;
    j["multi_max_deps"] = e.multi_max_deps;
    j["multi_max_attempts"] = e.multi_max_attempts;
    return j;
}

[[nodiscard]] ojson epibtx_config_json(const straple::config::EpibtxConfig &x) {
    ojson j;
    j["enable_delay_handling"] = x.enable_delay_handling;
    j["dist_compress_mode"] = x.dist_compress_mode;
    j["dist_compress_scale"] = x.dist_compress_scale;
    j["dist_compress_random_only"] = x.dist_compress_random_only;
    j["early_hit_bonus"] = x.early_hit_bonus;
    j["hit_tail_mode"] = x.hit_tail_mode;
    j["idle_tail_penalty"] = x.idle_tail_penalty;
    j["f_streak_bonus"] = x.f_streak_bonus;
    j["congestion_lambda"] = x.congestion_lambda;
    j["congestion_decay"] = x.congestion_decay;
    j["stuck_lambda"] = x.stuck_lambda;
    j["stuck_decay"] = x.stuck_decay;
    j["stuck_wait_weight"] = x.stuck_wait_weight;
    j["stuck_noprogress_weight"] = x.stuck_noprogress_weight;
    j["stuck_random_only"] = x.stuck_random_only;
    j["stuck_collect_mode"] = x.stuck_collect_mode;
    j["stuck_threshold"] = x.stuck_threshold;
    j["stuck_apply_mode"] = x.stuck_apply_mode;
    j["stuck_signal_mode"] = x.stuck_signal_mode;
    j["stuck_decay_mode"] = x.stuck_decay_mode;
    j["stuck_add_mode"] = x.stuck_add_mode;
    j["stuck_cap"] = x.stuck_cap;
    j["stuck_radius"] = x.stuck_radius;
    j["stuck_radius_falloff"] = x.stuck_radius_falloff;
    j["stuck_streak_scale"] = x.stuck_streak_scale;
    j["stuck_streak_cap"] = x.stuck_streak_cap;
    j["stuck_norm_mode"] = x.stuck_norm_mode;
    j["stuck_norm_ref"] = x.stuck_norm_ref;
    j["stuck_path_mode"] = x.stuck_path_mode;
    j["stuck_post_compress"] = x.stuck_post_compress;
    j["stuck_spread_mode"] = x.stuck_spread_mode;
    j["stuck_spread_sigma"] = x.stuck_spread_sigma;
    j["stuck_spread_mass_normalize"] = x.stuck_spread_mass_normalize;
    j["dijkstra_lambda"] = x.dijkstra_lambda;
    j["dijkstra_scale"] = x.dijkstra_scale;
    j["dijkstra_recompute_every"] = x.dijkstra_recompute_every;
    j["dijkstra_max_targets"] = x.dijkstra_max_targets;
    j["dijkstra_random_only"] = x.dijkstra_random_only;
    j["dijkstra_budget_ms"] = x.dijkstra_budget_ms;
    j["dijkstra_recompute_after_solve"] = x.dijkstra_recompute_after_solve;
    j["dijkstra_apply_mode"] = x.dijkstra_apply_mode;
    j["dijkstra_excess_lambda"] = x.dijkstra_excess_lambda;
    j["dijkstra_warehouse"] = x.dijkstra_warehouse;
    j["dijkstra_partition"] = x.dijkstra_partition;
    j["dijkstra_partition_size"] = x.dijkstra_partition_size;
    j["dijkstra_threshold"] = x.dijkstra_threshold;
    j["dijkstra_penalty_cap"] = x.dijkstra_penalty_cap;
    j["dijkstra_anticipatory_lambda"] = x.dijkstra_anticipatory_lambda;
    j["dijkstra_anticipatory_scale"] = x.dijkstra_anticipatory_scale;
    j["dijkstra_anticipatory_radius"] = x.dijkstra_anticipatory_radius;
    j["dijkstra_anticipatory_random_only"] = x.dijkstra_anticipatory_random_only;
    j["hm_congestion_lambda"] = x.hm_congestion_lambda;
    j["hm_congestion_scale"] = x.hm_congestion_scale;
    j["hm_congestion_cap"] = x.hm_congestion_cap;
    j["hm_congestion_dump_every"] = x.hm_congestion_dump_every;
    j["robot_power_exponent"] = x.robot_power_exponent;
    j["solve_passes"] = x.solve_passes;
    j["single_pass"] = x.single_pass;
    j["bargaining"] = x.bargaining;
    j["gait_tiebreak"] = x.gait_tiebreak;
    j["op_type_neutral"] = x.op_type_neutral;
    j["leading_rotate_penalty"] = x.leading_rotate_penalty;
    j["momentum_bonus"] = x.momentum_bonus;
    j["terminal_facing_bonus"] = x.terminal_facing_bonus;
    j["obj_profile_mode"] = x.obj_profile_mode;
    j["obj_profile_beta"] = x.obj_profile_beta;
    j["obj_profile_kappa"] = x.obj_profile_kappa;
    j["op_inherit"] = x.op_inherit;
    j["inherit_bonus"] = x.inherit_bonus;
    j["reservation_mode"] = x.reservation_mode;
    j["ticktrue_release_lag"] = x.ticktrue_release_lag;
    j["ticktrue_tail_ac"] = x.ticktrue_tail_ac;
    j["ticktrue_leadw_ticks"] = x.ticktrue_leadw_ticks;
    j["ticktrue_src_hold"] = x.ticktrue_src_hold;
    j["f_edge_mask"] = x.f_edge_mask;
    j["freeze_committed_in_primitive"] = x.freeze_committed_in_primitive;
    j["wait_retry_cap"] = x.wait_retry_cap;
    j["wait_retry_passes"] = x.wait_retry_passes;
    j["wait_retry_push_mode"] = x.wait_retry_push_mode;
    j["wait_retry_stuck_sort"] = x.wait_retry_stuck_sort;
    j["throttle_fraction"] = x.throttle_fraction;
    j["throttle_power_scale"] = x.throttle_power_scale;
    j["throttle_retreat"] = x.throttle_retreat;
    j["block_penalty_lambda"] = x.block_penalty_lambda;
    j["block_penalty_min_my_pri"] = x.block_penalty_min_my_pri;
    j["block_penalty_mode"] = x.block_penalty_mode;
    j["obj_path_progress_lambda"] = x.obj_path_progress_lambda;
    j["obj_path_progress_random_only"] = x.obj_path_progress_random_only;
    j["obj_follow_lambda"] = x.obj_follow_lambda;
    j["obj_follow_samedir"] = x.obj_follow_samedir;
    j["obj_follow_room_only"] = x.obj_follow_room_only;
    j["obj_arrive_bonus"] = x.obj_arrive_bonus;
    j["obj_uniform_power"] = x.obj_uniform_power;
    j["obj_uniform_power_random_only"] = x.obj_uniform_power_random_only;
    j["obj_power_floor"] = x.obj_power_floor;
    j["lns_anneal_tol"] = x.lns_anneal_tol;
    j["lns_anneal_tol_random_only"] = x.lns_anneal_tol_random_only;
    j["obj_stuck_flatten_thr"] = x.obj_stuck_flatten_thr;
    j["obj_stuck_flatten_random_only"] = x.obj_stuck_flatten_random_only;
    j["neargoal_deprio_dist"] = x.neargoal_deprio_dist;
    j["neargoal_deprio_factor"] = x.neargoal_deprio_factor;
    j["objective_power_mode"] = x.objective_power_mode;
    j["objective_power_floor"] = x.objective_power_floor;
    j["mobj_follow_lambda"] = x.mobj_follow_lambda;
    j["mobj_headon_lambda"] = x.mobj_headon_lambda;
    j["mobj_congestion_lambda"] = x.mobj_congestion_lambda;
    j["mobj_yield_lambda"] = x.mobj_yield_lambda;
    j["mobj_arrive_lambda"] = x.mobj_arrive_lambda;
    j["order_stuck_lambda"] = x.order_stuck_lambda;
    j["order_stuck_thr"] = x.order_stuck_thr;
    j["order_stuck_scale"] = x.order_stuck_scale;
    j["order_field_lambda"] = x.order_field_lambda;
    j["awm_gamma"] = x.awm_gamma;
    j["awm_alpha"] = x.awm_alpha;
    j["awm_base"] = x.awm_base;
    j["awm_cap_lo"] = x.awm_cap_lo;
    j["awm_cap_hi"] = x.awm_cap_hi;
    j["heat_priority_lambda"] = x.heat_priority_lambda;
    j["heat_priority_random_only"] = x.heat_priority_random_only;
    j["priority_field_decay"] = x.priority_field_decay;
    j["priority_field_boost_ema"] = x.priority_field_boost_ema;
    j["priority_base_next_wp"] = x.priority_base_next_wp;
    j["score_gate_mode"] = x.score_gate_mode;
    j["chain_dead_end_mode"] = x.chain_dead_end_mode;
    j["chain_depth_limit"] = x.chain_depth_limit;
    j["stuck_push_thr"] = x.stuck_push_thr;
    j["stuck_tiebreak"] = x.stuck_tiebreak;
    j["stuck_tiebreak_thr"] = x.stuck_tiebreak_thr;
    j["force_rotate_per_agent_thr"] = x.force_rotate_per_agent_thr;
    j["force_rotate_tight_only"] = x.force_rotate_tight_only;
    j["prepass_topk"] = x.prepass_topk;
    j["n_phases"] = x.n_phases;
    j["phase0_reverse"] = x.phase0_reverse;
    j["w_reasons_enabled"] = x.w_reasons_enabled;
    j["w_reasons_tick_from"] = x.w_reasons_tick_from;
    j["w_reasons_tick_to"] = x.w_reasons_tick_to;
    j["w_reasons_max"] = x.w_reasons_max;
    j["trace_enabled"] = x.trace_enabled;
    j["trace_tick_from"] = x.trace_tick_from;
    j["trace_tick_to"] = x.trace_tick_to;
    j["diag_stats"] = x.diag_stats;
    j["opsel_stats"] = x.opsel_stats;
    j["inherit_log"] = x.inherit_log;
    j["collide_from_depth"] = x.collide_from_depth;
    j["collide_penalty"] = x.collide_penalty;
    j["collide_edges"] = x.collide_edges;
    j["collide_emit_safe"] = x.collide_emit_safe;
    j["collide_prefer_free"] = x.collide_prefer_free;
    j["collide_vertices"] = x.collide_vertices;
    j["collide_wait_strict"] = x.collide_wait_strict;
    j["collide_score_gate"] = x.collide_score_gate;
    j["collide_stuck_thr"] = x.collide_stuck_thr;
    return j;
}

[[nodiscard]] ojson scheduler_config_json(const straple::config::SchedulerConfig &s) {
    ojson j;
    j["type"] = enum_label(s.type);
    j["mode"] = enum_label(s.mode);
    j["background_time_limit_ms"] = s.background_time_limit_ms;
    {
        ojson g;
        g["source_weight"] = s.greedy.source_weight;
        j["greedy"] = g;
    }
    {
        ojson mg;
        mg["queue_depth"] = s.multi_greedy.queue_depth;
        mg["source_weight"] = s.multi_greedy.source_weight;
        j["multi_greedy"] = mg;
    }
    {
        ojson hg;
        hg["source_weight"] = s.hungarian_greedy.source_weight;
        hg["threshold"] = s.hungarian_greedy.threshold;
        hg["stability_bonus"] = s.hungarian_greedy.stability_bonus;
        j["hungarian_greedy"] = hg;
    }
    {
        const auto &t = s.topk_hungarian_greedy;
        ojson tk;
        tk["source_weight"] = t.source_weight;
        tk["threshold"] = t.threshold;
        tk["k"] = t.k;
        tk["lookahead_k"] = t.lookahead_k;
        tk["lookahead_pct"] = t.lookahead_pct;
        tk["lookahead_base"] = t.lookahead_base;
        tk["lookahead_queue_depth"] = t.lookahead_queue_depth;
        tk["lookahead_offset_weight"] = t.lookahead_offset_weight;
        tk["stability_bonus"] = t.stability_bonus;
        tk["dhm_lambda"] = t.dhm_lambda;
        tk["dhm_scale"] = t.dhm_scale;
        tk["dhm_recompute_every"] = t.dhm_recompute_every;
        tk["dhm_max_targets"] = t.dhm_max_targets;
        tk["dhm_budget_ms"] = t.dhm_budget_ms;
        tk["dhm_random_only"] = t.dhm_random_only;
        tk["refine_iters"] = t.refine_iters;
        tk["refine_k"] = t.refine_k;
        tk["greedy_regret_order"] = t.greedy_regret_order;
        tk["task_metric_min_dirs"] = t.task_metric_min_dirs;
        tk["task_metric_weight"] = t.task_metric_weight;
        tk["sched_cong_weight"] = t.sched_cong_weight;
        tk["sched_cong_zone"] = t.sched_cong_zone;
        tk["greedy_zone_weight"] = t.greedy_zone_weight;
        tk["greedy_zone_size"] = t.greedy_zone_size;
        tk["greedy_zone_step_cap"] = t.greedy_zone_step_cap;
        j["topk_hungarian_greedy"] = tk;
    }
    {
        ojson sg;
        sg["source_weight"] = s.ssp_greedy.source_weight;
        sg["threshold"] = s.ssp_greedy.threshold;
        sg["k"] = s.ssp_greedy.k;
        j["ssp_greedy"] = sg;
    }
    {
        const auto &l = s.lns;
        ojson ln;
        ln["source_weight"] = l.source_weight;
        ln["max_iters"] = l.max_iters;
        ln["swap_fraction"] = l.swap_fraction;
        ln["initial_solver"] = l.initial_solver;
        ln["initial_hungarian_threshold"] = l.initial_hungarian_threshold;
        ln["objective_kind"] = l.objective_kind;
        ln["destroy_max_iters"] = l.destroy_max_iters;
        ln["full_budget"] = l.full_budget;
        j["lns"] = ln;
    }
    {
        const auto &l = s.lns2;
        ojson ln;
        ln["source_weight"] = l.source_weight;
        ln["max_iters"] = l.max_iters;
        ln["swap_fraction"] = l.swap_fraction;
        ln["initial_solver"] = l.initial_solver;
        ln["initial_hungarian_threshold"] = l.initial_hungarian_threshold;
        ln["objective_kind"] = l.objective_kind;
        ln["mode"] = l.mode;
        ln["destroy_max_iters"] = l.destroy_max_iters;
        j["lns2"] = ln;
    }
    j["enable_reassign"] = s.enable_reassign;
    j["bg_reassign_guard"] = s.bg_reassign_guard;
    j["bg_reassign_guard_random"] = s.bg_reassign_guard_random;
    j["reassign_cap"] = s.reassign_cap;
    j["step_stretch"] = s.step_stretch;
    j["bg_fresh_wait_ms"] = s.bg_fresh_wait_ms;
    j["persist_dp_rebuild_budget_ms"] = s.persist_dp_rebuild_budget_ms;
    j["active_fraction"] = s.active_fraction;
    j["active_nearest_fraction"] = s.active_nearest_fraction;
    j["throttle_stuck_zone"] = s.throttle_stuck_zone;
    j["throttle_stuck_ticks"] = s.throttle_stuck_ticks;
    j["throttle_stuck_min"] = s.throttle_stuck_min;
    j["throttle_stuck_park_owners"] = s.throttle_stuck_park_owners;
    j["spread_active_zone"] = s.spread_active_zone;
    j["spread_key"] = s.spread_key;
    j["spread_capacity"] = s.spread_capacity;
    j["corridor_cap"] = s.corridor_cap;
    j["component_lambda"] = s.component_lambda;
    j["component_headon_lambda"] = s.component_headon_lambda;
    j["component_time_hops"] = s.component_time_hops;
    j["component_weighted_paths"] = s.component_weighted_paths;
    j["strack_profile"] = s.strack_profile;
    return j;
}

[[nodiscard]] ojson executor_config_json(const straple::config::ExecutorConfig &e) {
    ojson j;
    j["type"] = enum_label(e.type);
    j["enable_diag_asserts"] = e.enable_diag_asserts;
    const auto &pt = e.priority_tpg;
    ojson tpg;
    tpg["dist_weight"] = pt.dist_weight;
    tpg["staged_weight"] = pt.staged_weight;
    tpg["age_weight"] = pt.age_weight;
    tpg["delay_weight"] = pt.delay_weight;
    tpg["enable_swap_check"] = pt.enable_swap_check;
    tpg["max_passes"] = pt.max_passes;
    tpg["use_hm_distance"] = pt.use_hm_distance;
    tpg["chain_bonus"] = pt.chain_bonus;
    tpg["random_tie_break"] = pt.random_tie_break;
    tpg["flow_gate_strength"] = pt.flow_gate_strength;
    tpg["flow_gate_degree"] = pt.flow_gate_degree;
    tpg["flow_gate_radius"] = pt.flow_gate_radius;
    tpg["flow_gate_occ_cap"] = pt.flow_gate_occ_cap;
    tpg["conditional_flow_strength"] = pt.conditional_flow_strength;
    tpg["blocked_cap"] = pt.blocked_cap;
    tpg["orient_bonus"] = pt.orient_bonus;
    tpg["conditional_delay_penalty"] = pt.conditional_delay_penalty;
    tpg["adaptive_passes_bonus"] = pt.adaptive_passes_bonus;
    tpg["adaptive_passes_threshold"] = pt.adaptive_passes_threshold;
    tpg["swap_check_degree"] = pt.swap_check_degree;
    tpg["near_goal_bonus"] = pt.near_goal_bonus;
    tpg["near_goal_dist"] = pt.near_goal_dist;
    tpg["repromote_stopped"] = pt.repromote_stopped;
    tpg["congestion_window"] = pt.congestion_window;
    tpg["density_soften"] = pt.density_soften;
    tpg["density_threshold"] = pt.density_threshold;
    tpg["momentum_bonus"] = pt.momentum_bonus;
    tpg["jam_avoid_penalty"] = pt.jam_avoid_penalty;
    tpg["jam_avoid_threshold"] = pt.jam_avoid_threshold;
    tpg["deadend_penalty"] = pt.deadend_penalty;
    tpg["lookahead_penalty"] = pt.lookahead_penalty;
    tpg["lookahead_cells"] = pt.lookahead_cells;
    tpg["conditional_flow_degree"] = pt.conditional_flow_degree;
    tpg["oscillation_penalty"] = pt.oscillation_penalty;
    tpg["park_stuck_zone"] = pt.park_stuck_zone;
    tpg["park_stuck_ticks"] = pt.park_stuck_ticks;
    tpg["park_stuck_min"] = pt.park_stuck_min;
    tpg["park_top_fraction"] = pt.park_top_fraction;
    tpg["park_top_hold"] = pt.park_top_hold;
    tpg["park_top_stuck"] = pt.park_top_stuck;
    j["priority_tpg"] = tpg;
    return j;
}

[[nodiscard]] ojson build_config_json() {
    const straple::config::Config &c = straple::get_config();
    ojson j;
    j["threads"] = c.threads;
    j["track"] = straple::config::track_to_string(c.track);
    {
        ojson p;
        p["type"] = enum_label(c.planner.type);
        p["mode"] = enum_label(c.planner.mode);
        p["step_lead_ticks"] = c.planner.step_lead_ticks;
        p["epibt"] = epibt_config_json(c.planner.epibt);
        {
            ojson pl;
            pl["threads"] = c.planner.pepibtx_lns2.threads;
            pl["st_construct"] = c.planner.pepibtx_lns2.st_construct;
            pl["alns"] = c.planner.pepibtx_lns2.alns;
            p["pepibtx_lns2"] = pl;
        }
        p["epibtx"] = epibtx_config_json(c.planner.epibtx);
        j["planner"] = p;
    }
    j["scheduler"] = scheduler_config_json(c.scheduler);
    {
        ojson g;
        g["type"] = enum_label(c.guidance.type);
        j["guidance"] = g;
    }
    {
        ojson pf;
        pf["type"] = enum_label(c.priority_field.type);
        j["priority_field"] = pf;
    }
    j["executor"] = executor_config_json(c.executor);
    {
        ojson th;
        th["parking_min_score"] = c.throttle.parking_min_score;
        th["parking_retreat"] = c.throttle.parking_retreat;
        j["throttle"] = th;
    }
    {
        const auto &hm = c.heuristic_matrix;
        ojson h;
        h["threshold_gib"] = hm.threshold_gib;
        h["manhattan_fallback_cells"] = hm.manhattan_fallback_cells;
        h["alt_landmarks"] = hm.alt_landmarks;
        h["blockpdb_rotation_aware"] = hm.blockpdb_rotation_aware;
        h["blockpdb_rotation_block_size"] = hm.blockpdb_rotation_block_size;
        h["cluster_pdb"] = hm.cluster_pdb;
        h["cluster_size"] = hm.cluster_size;
        h["cluster_compact_grow"] = hm.cluster_compact_grow;
        h["goal_rows"] = hm.goal_rows;
        h["goal_rows_max"] = hm.goal_rows_max;
        h["goal_rows_build_ms"] = hm.goal_rows_build_ms;
        h["goal_rows_dhm_lambda"] = hm.goal_rows_dhm_lambda;
        h["goal_rows_dhm_scale"] = hm.goal_rows_dhm_scale;
        h["goal_rows_refresh_batch"] = hm.goal_rows_refresh_batch;
        h["goal_rows_gg_weights"] = hm.goal_rows_gg_weights;
        h["goal_rows_game"] = hm.goal_rows_game;
        h["goal_rows_directed"] = hm.goal_rows_directed;
        h["goal_rows_half"] = hm.goal_rows_half;
        j["heuristic_matrix"] = h;
    }
    {
        const auto &t = c.tests;
        ojson tj;
        tj["fulfill_a"] = t.fulfill_a;
        tj["fulfill_b"] = t.fulfill_b;
        tj["fulfill_c"] = t.fulfill_c;
        tj["room_a"] = t.room_a;
        tj["room_b"] = t.room_b;
        tj["room"] = t.room;
        tj["rand"] = t.rand;
        tj["maze_a"] = t.maze_a;
        tj["maze_b"] = t.maze_b;
        tj["maze"] = t.maze;
        tj["simple"] = t.simple;
        tj["tunnel"] = t.tunnel;
        tj["iron"] = t.iron;
        tj["orz"] = t.orz;
        tj["bos"] = t.bos;
        tj["apply_to_undefined"] = t.apply_to_undefined;
        j["tests"] = tj;
    }
    {
        const auto &w = c.world;
        ojson wj;
        wj["observe"] = w.observe;
        wj["full_state"] = w.full_state;
        wj["predict_delay"] = enum_label(w.predict_delay);
        wj["predict_guard"] = w.predict_guard;
        wj["predict_stale_flush"] = w.predict_stale_flush;
        wj["validate"] = w.validate;
        j["world"] = wj;
    }
    return j;
}

} // namespace

void append_motion_metrics(const std::string &out_json_path) {
#ifndef LORR_STATS
    // Без -DLORR_STATS диагностика ПОЛНОСТЬЮ выключена: не читаем out.json, ничего
    // не считаем и не переписываем файл — нулевая работа (submission / --no-stats).
    (void) out_json_path;
    return;
#else
    try {
        const auto t_start = std::chrono::steady_clock::now();
        ojson js;
        {
            std::ifstream in(out_json_path);
            if (!in.is_open()) {
                return;
            }
            in >> js;
        }
        // Конфиг пишется ВСЕГДА (даже если метрики посчитать не из чего) —
        // out.json обязан отвечать «чем это гонялось» без обращения к памяти.
        js["config"] = build_config_json();
        const auto write_back = [&]() {
            std::ofstream out(out_json_path);
            if (out.is_open()) {
                out << js.dump();
            }
        };
        if (!js.contains("actualPaths") || !js["actualPaths"].is_array()) {
            write_back();  // outputScreen>2 — путей нет, считать нечего.
            return;
        }

        const auto &apaths = js["actualPaths"];
        const int n = static_cast<int>(apaths.size());
        int makespan = 0;
        if (js.contains("makespan")) {
            makespan = js["makespan"].get<int>();
        }
        if (n <= 0 || makespan <= 0) {
            write_back();
            return;
        }

        // delayIntervals: per-agent массив [start,end] (может отсутствовать).
        const bool has_delays = js.contains("delayIntervals") && js["delayIntervals"].is_array();
        // plannerPaths: что планер ЗАПЛАНИРОВАЛ (есть при outputScreen<=1).
        // Сравнение с actualPaths показывает "что планер решил vs что исполнилось":
        // запланированный F, ставший W в actual = rejection/паровозик на исполнении.
        const bool has_planner = js.contains("plannerPaths") && js["plannerPaths"].is_array()
                && static_cast<int>(js["plannerPaths"].size()) == n;

        // Planner-side аккумуляторы (что нарешал солвер).
        long long p_f = 0, p_r = 0, p_c = 0, p_w = 0, p_t = 0;
        long long planned_f = 0;       // тиков, где планер запланировал F
        long long planned_f_rejected = 0;  // из них actual != F (downgrade на исполнении)

        long long tot_f = 0, tot_r = 0, tot_c = 0, tot_w = 0, tot_t = 0;
        std::vector<char> any_forward(static_cast<size_t>(makespan), 0);  // на тике t хоть один агент сделал F
        std::vector<double> utils;
        utils.reserve(static_cast<size_t>(n));
        long long wait_total = 0;       // W+T тики (ожидание)
        long long wait_delay = 0;       // из них вынужденные симулятором delay
        long long stuck_agents = 0;
        const double stuck_threshold = std::min(500.0, static_cast<double>(makespan) * 0.25);

        std::vector<char> delay_mark(static_cast<size_t>(makespan), 0);

        // Per-tick action-mix (для series): на каждом тике — сколько агентов сделали
        // F / R / C / genuine-W / delay. delay ОТДЕЛЬНО от W: delay = вынужденный
        // симулятором (агент в delay-интервале), W = планер сам решил ждать.
        // Индексируется sim-тиком, агрегируется по агентам. makespan int'ов ×5.
        std::vector<int> tick_f(static_cast<size_t>(makespan), 0);
        std::vector<int> tick_r(static_cast<size_t>(makespan), 0);
        std::vector<int> tick_c(static_cast<size_t>(makespan), 0);
        std::vector<int> tick_w(static_cast<size_t>(makespan), 0);
        std::vector<int> tick_delay(static_cast<size_t>(makespan), 0);

        for (int a = 0; a < n; a++) {
            if (!apaths[a].is_string()) {
                continue;
            }
            const std::vector<char> acts = parse_agent_actions(apaths[a].get<std::string>());

            // Пометить delay-тики этого агента.
            bool delay_used = false;
            if (has_delays && a < static_cast<int>(js["delayIntervals"].size())) {
                const auto &intervals = js["delayIntervals"][a];
                if (intervals.is_array()) {
                    for (const auto &iv: intervals) {
                        if (iv.is_array() && iv.size() >= 2) {
                            int lo = iv[0].get<int>();
                            int hi = iv[1].get<int>();
                            if (lo < 0) {
                                lo = 0;
                            }
                            if (hi > makespan) {
                                hi = makespan;
                            }
                            for (int t = lo; t < hi; t++) {
                                delay_mark[static_cast<size_t>(t)] = 1;
                                delay_used = true;
                            }
                        }
                    }
                }
            }

            long long active = 0;       // F+R+C тики (агент что-то делал)
            int run = 0;                // подряд тиков без успешного F (stuck-run)
            int max_run = 0;
            const int lim = std::min(static_cast<int>(acts.size()), makespan);
            for (int t = 0; t < lim; t++) {
                const char action = acts[static_cast<size_t>(t)];
                switch (action) {
                    case 'F': tot_f++; active++; any_forward[static_cast<size_t>(t)] = 1; run = 0;
                        tick_f[static_cast<size_t>(t)]++; break;
                    case 'R': tot_r++; active++; run++; tick_r[static_cast<size_t>(t)]++; break;
                    case 'C': tot_c++; active++; run++; tick_c[static_cast<size_t>(t)]++; break;
                    case 'T':
                        tot_t++; run++;
                        wait_total++;
                        if (delay_mark[static_cast<size_t>(t)]) {
                            wait_delay++;
                            tick_delay[static_cast<size_t>(t)]++;
                        } else {
                            tick_w[static_cast<size_t>(t)]++;
                        }
                        break;
                    default:  // 'W'
                        tot_w++; run++;
                        wait_total++;
                        if (delay_mark[static_cast<size_t>(t)]) {
                            wait_delay++;
                            tick_delay[static_cast<size_t>(t)]++;
                        } else {
                            tick_w[static_cast<size_t>(t)]++;
                        }
                        break;
                }
                if (run > max_run) {
                    max_run = run;
                }
            }
            utils.push_back(static_cast<double>(active) / static_cast<double>(makespan));
            if (static_cast<double>(max_run) >= stuck_threshold) {
                stuck_agents++;
            }

            // Planner-side: что солвер запланировал + divergence vs actual.
            if (has_planner && js["plannerPaths"][a].is_string()) {
                const std::vector<char> pacts =
                        parse_agent_actions(js["plannerPaths"][a].get<std::string>());
                const int plim = std::min(static_cast<int>(pacts.size()), makespan);
                for (int t = 0; t < plim; t++) {
                    switch (pacts[static_cast<size_t>(t)]) {
                        case 'F':
                            p_f++;
                            planned_f++;
                            if (t >= static_cast<int>(acts.size()) ||
                                    acts[static_cast<size_t>(t)] != 'F') {
                                planned_f_rejected++;  // планировал F, исполнилось не-F
                            }
                            break;
                        case 'R': p_r++; break;
                        case 'C': p_c++; break;
                        case 'T': p_t++; break;
                        default:  p_w++; break;
                    }
                }
            }

            // Очистить delay-метки агента (reuse буфера).
            if (delay_used) {
                std::fill(delay_mark.begin(), delay_mark.end(), static_cast<char>(0));
            }
        }

        long long dead = 0;
        int first_dead_tick = -1;       // первый тик, где НИ ОДИН агент не сделал F (система замерла)
        int max_dead_run = 0;           // самая длинная непрерывная серия таких тиков
        int cur_dead_run = 0;
        for (int t = 0; t < makespan; t++) {
            if (!any_forward[static_cast<size_t>(t)]) {
                dead++;
                if (first_dead_tick < 0) {
                    first_dead_tick = t;
                }
                cur_dead_run++;
                if (cur_dead_run > max_dead_run) {
                    max_dead_run = cur_dead_run;
                }
            } else {
                cur_dead_run = 0;
            }
        }

        const long long tot_all = tot_f + tot_r + tot_c + tot_w + tot_t;
        const double nan_v = std::nan("");

        // Иерархическая структура js["metrics"] по компонентам (motion / planner /
        // ... расширяемо под scheduler / executor). benchmark.py разворачивает её
        // в CSV: motion.* → колонка <key>, остальные → <category>_<key>.
        ojson motion;
        motion["motion_ratio"] = tot_all > 0 ? static_cast<double>(tot_f) / static_cast<double>(tot_all) : 0.0;
        motion["rotation_overhead"] = tot_f > 0 ? static_cast<double>(tot_r + tot_c) / static_cast<double>(tot_f) : nan_v;
        motion["dead_tick_fraction"] = static_cast<double>(dead) / static_cast<double>(makespan);
        {
            double util_sum = 0.0;
            for (const double u: utils) {
                util_sum += u;
            }
            motion["util_avg"] = utils.empty() ? nan_v : util_sum / static_cast<double>(utils.size());
        }
        motion["util_std"] = stdev_safe(utils);
        motion["stuck_agent_pct_500t"] = n > 0 ? 100.0 * static_cast<double>(stuck_agents) / static_cast<double>(n) : 0.0;
        motion["congestion_share_of_wait"] =
                (has_delays && wait_total > 0)
                        ? static_cast<double>(wait_total - wait_delay) / static_cast<double>(wait_total)
                        : nan_v;
        motion["wait_total_ticks"] = wait_total;
        motion["forward_total"] = tot_f;
        motion["rotate_total"] = tot_r + tot_c;

        // Action-mix доли действий флота (сумма 5 = 1). delay ОТДЕЛЬНО от W:
        // delay = вынужденный симулятором (не выбор планера), W = планер сам решил
        // ждать. Урок simple-1: delay 3% (не виноват), а planner-choice W взлетает.
        if (tot_all > 0) {
            const long long genuine_wait = wait_total - wait_delay;
            const double inv = 1.0 / static_cast<double>(tot_all);
            motion["action_forward_share"] = static_cast<double>(tot_f) * inv;
            motion["action_rotate_share"] = static_cast<double>(tot_r) * inv;
            motion["action_counter_rotate_share"] = static_cast<double>(tot_c) * inv;
            motion["action_wait_share"] = static_cast<double>(genuine_wait) * inv;
            motion["action_delay_share"] = static_cast<double>(wait_delay) * inv;
        }
        // Per-tick action-mix series (окна ~200 точек, как throughput): доля флота в
        // каждом состоянии за окно. viewer (metrics_viewer.html) авто-подхватывает
        // через collectArrays (X = tick). Кривые F/R/C/W/delay во времени.
        {
            constexpr int kActionWindows = 200;
            const int win = std::max(1, (makespan + kActionWindows - 1) / kActionWindows);
            const int nbins = std::max(1, (makespan + win - 1) / win);
            ojson s_tick = ojson::array(), s_f = ojson::array(), s_r = ojson::array(),
                  s_c = ojson::array(), s_w = ojson::array(), s_d = ojson::array();
            for (int b = 0; b < nbins; b++) {
                const int t0 = b * win;
                const int t1 = std::min(makespan, t0 + win);
                long long sf = 0, sr = 0, sc = 0, sw = 0, sd = 0;
                for (int t = t0; t < t1; t++) {
                    sf += tick_f[static_cast<size_t>(t)];
                    sr += tick_r[static_cast<size_t>(t)];
                    sc += tick_c[static_cast<size_t>(t)];
                    sw += tick_w[static_cast<size_t>(t)];
                    sd += tick_delay[static_cast<size_t>(t)];
                }
                const double denom =
                        static_cast<double>(n) * static_cast<double>(std::max(1, t1 - t0));
                s_tick.push_back(t1);
                s_f.push_back(static_cast<double>(sf) / denom);
                s_r.push_back(static_cast<double>(sr) / denom);
                s_c.push_back(static_cast<double>(sc) / denom);
                s_w.push_back(static_cast<double>(sw) / denom);
                s_d.push_back(static_cast<double>(sd) / denom);
            }
            ojson aser;
            aser["tick"] = s_tick;
            aser["forward"] = s_f;
            aser["rotate"] = s_r;
            aser["counter_rotate"] = s_c;
            aser["wait"] = s_w;
            aser["delay"] = s_d;
            aser["window_ticks"] = win;
            motion["action_series"] = aser;
        }
        // Когда система впервые замерла и на сколько (per-field гейт: на здоровом
        // прогоне dead==0 → не эмитим, чтобы не плодить -1/0). dead_tick_fraction
        // даёт только суммарную долю; эти два — таймлайн застоя (где/насколько долго).
        if (dead > 0) {
            motion["first_dead_tick"] = first_dead_tick;
            motion["max_dead_run"] = max_dead_run;
        }

        ojson metrics;
        metrics["motion"] = motion;

        // Planner-side: что солвер РЕШИЛ (из plannerPaths) vs что исполнилось.
        if (has_planner) {
            const long long p_all = p_f + p_r + p_c + p_w + p_t;
            ojson planner;
            planner["motion_ratio"] = p_all > 0 ? static_cast<double>(p_f) / static_cast<double>(p_all) : nan_v;
            // Доля W/T, которые ПЛАНЕР сам поставил (не нашёл путь / паровозик).
            planner["wait_share"] = p_all > 0 ? static_cast<double>(p_w + p_t) / static_cast<double>(p_all) : nan_v;
            // Доля поворотов в запланированном горизонте (кручение вместо езды).
            planner["rotate_share"] = p_all > 0 ? static_cast<double>(p_r + p_c) / static_cast<double>(p_all) : nan_v;
            // Доля запланированных F, ставших не-F на исполнении (collision/executor gap).
            planner["f_reject_rate"] = planned_f > 0 ? static_cast<double>(planned_f_rejected) / static_cast<double>(planned_f) : nan_v;
            planner["forward_total"] = p_f;
            planner["wait_total"] = p_w + p_t;
            metrics["planner"] = planner;
        }

        // === Scheduler: из actualSchedule (change-log назначений) + events/tasks.
        if (js.contains("actualSchedule") && js["actualSchedule"].is_array()) {
            const auto &sched = js["actualSchedule"];
            const int ns = static_cast<int>(sched.size());
            long long idle_ticks = 0;
            const long long total_ticks = static_cast<long long>(ns) * makespan;
            long long real_assignments = 0;   // переходы агента в реальную задачу
            long long reassign_direct = 0;    // real→real без idle между (churn/preempt)
            for (int a = 0; a < ns; a++) {
                if (!sched[a].is_string()) {
                    continue;
                }
                const std::vector<std::pair<int, int>> pts = parse_schedule(sched[a].get<std::string>());
                for (size_t k = 0; k < pts.size(); k++) {
                    const int task = pts[k].second;
                    const int t0 = pts[k].first;
                    int t1 = (k + 1 < pts.size()) ? pts[k + 1].first : makespan;
                    if (t1 > makespan) {
                        t1 = makespan;
                    }
                    if (task < 0) {
                        idle_ticks += std::max(0, t1 - t0);
                    } else {
                        real_assignments++;
                        if (k > 0 && pts[k - 1].second >= 0) {
                            reassign_direct++;
                        }
                    }
                }
            }

            // Fairness: завершённые задачи на агента (последний seq задачи = финишёр).
            // tasks[]=[id, reveal_tick, [row0,col0,...]] → число локаций = len/2.
            // Задача завершена, когда max seq события == числу локаций (TaskManager).
            std::unordered_map<int, int> locs_len, reveal_tick;
            if (js.contains("tasks") && js["tasks"].is_array()) {
                for (const auto &t: js["tasks"]) {
                    if (t.is_array() && t.size() >= 3 && t[2].is_array()) {
                        const int tid = t[0].get<int>();
                        locs_len[tid] = static_cast<int>(t[2].size()) / 2;
                        reveal_tick[tid] = t[1].get<int>();
                    }
                }
            }
            std::unordered_map<int, int> last_seq, last_agent, last_t;
            if (js.contains("events") && js["events"].is_array()) {
                for (const auto &e: js["events"]) {
                    if (!e.is_array() || e.size() < 4) {
                        continue;
                    }
                    const int evt_t = e[0].get<int>();
                    const int agent = e[1].get<int>();
                    const int tid = e[2].get<int>();
                    const int seq = e[3].get<int>();
                    const auto it = last_seq.find(tid);
                    if (it == last_seq.end() || seq > it->second) {
                        last_seq[tid] = seq;
                        last_agent[tid] = agent;
                        last_t[tid] = evt_t;
                    }
                }
            }
            std::vector<int> per_agent(static_cast<size_t>(ns), 0);
            long long service_sum = 0;
            long long service_cnt = 0;
            std::vector<int> service_durations;  // reveal→finish на каждую завершённую задачу (для перцентилей)
            for (const auto &kv: last_seq) {
                const auto li = locs_len.find(kv.first);
                if (li != locs_len.end() && kv.second == li->second) {
                    const int a = last_agent[kv.first];
                    if (a >= 0 && a < ns) {
                        per_agent[static_cast<size_t>(a)]++;
                    }
                    const auto rv = reveal_tick.find(kv.first);
                    if (rv != reveal_tick.end()) {
                        const int dur = std::max(0, last_t[kv.first] - rv->second);
                        service_sum += dur;
                        service_cnt++;
                        service_durations.push_back(dur);
                    }
                }
            }
            const long long revealed = static_cast<long long>(locs_len.size());
            long long zero = 0, sum_tasks = 0;
            std::vector<double> tasks_d;
            tasks_d.reserve(static_cast<size_t>(ns));
            for (const int x: per_agent) {
                if (x == 0) {
                    zero++;
                }
                sum_tasks += x;
                tasks_d.push_back(static_cast<double>(x));
            }

            ojson scheduler;
            // Доля agent-тиков без задачи (-1). Высоко = scheduler не загружает флот.
            scheduler["idle_agent_share"] = total_ticks > 0 ? static_cast<double>(idle_ticks) / static_cast<double>(total_ticks) : nan_v;
            // Среднее число назначений реальных задач на агента (пропускная активность).
            scheduler["assignments_per_agent"] = ns > 0 ? static_cast<double>(real_assignments) / static_cast<double>(ns) : nan_v;
            // Доля назначений, где задача сменилась НА ДРУГУЮ без простоя (churn/preempt):
            // агент бросает задачу на полпути → разворот/двойной detour. Бич warehouse.
            scheduler["reassignment_rate"] = real_assignments > 0 ? static_cast<double>(reassign_direct) / static_cast<double>(real_assignments) : nan_v;
            // % агентов, не завершивших НИ ОДНОЙ задачи (starvation/несправедливость).
            scheduler["zero_task_pct"] = ns > 0 ? 100.0 * static_cast<double>(zero) / static_cast<double>(ns) : nan_v;
            // Среднее завершённых задач на агента + разброс (неравномерность загрузки).
            scheduler["tasks_per_agent_avg"] = ns > 0 ? static_cast<double>(sum_tasks) / static_cast<double>(ns) : nan_v;
            scheduler["tasks_per_agent_std"] = stdev_safe(tasks_d);
            scheduler["tasks_per_agent_max"] = per_agent.empty()
                    ? 0
                    : *std::max_element(per_agent.begin(), per_agent.end());
            // Среднее время «жизни» задачи: reveal → завершение (тики). Высоко =
            // задачи долго висят (медленный поток / агенты не доезжают).
            scheduler["avg_service_ticks"] = service_cnt > 0 ? static_cast<double>(service_sum) / static_cast<double>(service_cnt) : nan_v;
            // Перцентили времени жизни задачи (reveal→finish): среднее прячет правый
            // хвост (p50≪avg≪p99 = большинство быстро, единицы голодают). Тот же гейт,
            // что у avg_service_ticks (service_cnt>0).
            if (service_cnt > 0) {
                std::sort(service_durations.begin(), service_durations.end());
                scheduler["service_ticks_p50"] = percentile_sorted(service_durations, 0.50);
                scheduler["service_ticks_p90"] = percentile_sorted(service_durations, 0.90);
                scheduler["service_ticks_p99"] = percentile_sorted(service_durations, 0.99);
                scheduler["service_ticks_max"] = service_durations.back();
            }
            // % раскрытых задач, НЕ завершённых к концу прогона (backlog/затор).
            scheduler["unfinished_task_pct"] = revealed > 0 ? 100.0 * static_cast<double>(revealed - sum_tasks) / static_cast<double>(revealed) : nan_v;
            metrics["scheduler"] = scheduler;
        }

        // === Executor: время выполнения (из top-level executorTimes, мс/тик).
        if (js.contains("executorTimes") && js["executorTimes"].is_array() && !js["executorTimes"].empty()) {
            double sum = 0.0, mx = 0.0;
            long long cnt = 0;
            std::vector<double> times;
            times.reserve(js["executorTimes"].size());
            for (const auto &v: js["executorTimes"]) {
                if (v.is_number()) {
                    const double ms = v.get<double>();
                    sum += ms;
                    if (ms > mx) {
                        mx = ms;
                    }
                    cnt++;
                    times.push_back(ms);
                }
            }
            ojson executor;
            executor["avg_ms"] = cnt > 0 ? sum / static_cast<double>(cnt) : nan_v;
            executor["max_ms"] = mx;
            if (!times.empty()) {
                std::sort(times.begin(), times.end());
                executor["p50_ms"] = percentile_sorted_ms(times, 0.50);
                executor["p95_ms"] = percentile_sorted_ms(times, 0.95);
            }
            metrics["executor"] = executor;
        }

        // === Throughput: сколько задач завершено + КАК это менялось по времени.
        // Per-window rate (видно: сначала бодро, потом застряли) + cumulative +
        // q4/q1 (деградация: <1 замедлились, >1 разогнались). Из events+tasks.
        if (js.contains("events") && js["events"].is_array() &&
                js.contains("tasks") && js["tasks"].is_array()) {
            std::unordered_map<int, int> locs2;
            for (const auto &t: js["tasks"]) {
                if (t.is_array() && t.size() >= 3 && t[2].is_array()) {
                    locs2[t[0].get<int>()] = static_cast<int>(t[2].size()) / 2;
                }
            }
            std::unordered_map<int, int> mseq, mtick;
            for (const auto &e: js["events"]) {
                if (!e.is_array() || e.size() < 4) {
                    continue;
                }
                const int et = e[0].get<int>();
                const int tid = e[2].get<int>();
                const int seq = e[3].get<int>();
                const auto it = mseq.find(tid);
                if (it == mseq.end() || seq > it->second) {
                    mseq[tid] = seq;
                    mtick[tid] = et;
                }
            }
            std::vector<int> finish_ticks;
            for (const auto &kv: mseq) {
                const auto li = locs2.find(kv.first);
                // Задача завершена, когда max seq события == числу локаций L
                // (Task::is_finished: idx_next_loc==locations.size(); событие
                // финиша несёт seq=idx_next_loc=L, TaskManager.cpp:140-155). Раньше
                // тут было `== li->second - 1` → пропуск всех завершённых задач
                // (особенно одно-локационных) и finished ≪ numTaskFinished.
                if (li != locs2.end() && kv.second == li->second) {
                    finish_ticks.push_back(mtick[kv.first]);
                }
            }
            if (!finish_ticks.empty()) {
                constexpr int kWindows = 200;            // ~200 точек на графике
                const int win = std::max(1, (makespan + kWindows - 1) / kWindows);
                const int nbins = std::max(1, (makespan + win - 1) / win);
                std::vector<long long> per(static_cast<size_t>(nbins), 0);
                long long q1 = 0, q4 = 0;
                const int quarter = std::max(1, makespan / 4);
                for (const int t: finish_ticks) {
                    int b = t / win;
                    if (b >= nbins) {
                        b = nbins - 1;
                    }
                    per[static_cast<size_t>(b)]++;
                    if (t < quarter) {
                        q1++;
                    } else if (t >= makespan - quarter) {
                        q4++;
                    }
                }
                ojson tick = ojson::array(), finished = ojson::array(),
                      cumulative = ojson::array();
                long long cum = 0, peak = 0;
                for (int b = 0; b < nbins; b++) {
                    cum += per[static_cast<size_t>(b)];
                    tick.push_back((b + 1) * win);              // конец окна (sim-тик)
                    finished.push_back(per[static_cast<size_t>(b)]);  // завершено в окне (= rate)
                    cumulative.push_back(cum);                   // всего к этому тику
                    if (per[static_cast<size_t>(b)] > peak) {
                        peak = per[static_cast<size_t>(b)];
                    }
                }
                // Тик «разгона»: конец первого окна, где темп достиг ≥50% пикового —
                // после него система вышла на режим (отделяет warm-up).
                long long ramp_up_ticks = -1;
                for (int b = 0; b < nbins; b++) {
                    if (peak > 0 && 2 * per[static_cast<size_t>(b)] >= peak) {
                        ramp_up_ticks = static_cast<long long>(b + 1) * win;
                        break;
                    }
                }
                ojson series;
                series["tick"] = tick;
                series["finished"] = finished;        // завершено за окно (динамика темпа)
                series["cumulative"] = cumulative;    // накопительно (рост total)
                ojson thr;
                const long long finished_total = static_cast<long long>(finish_ticks.size());
                thr["finished"] = finished_total;     // всего завершено
                // q4/q1: деградация темпа (<1 замедлились, >1 разогнались). На коротких
                // прогонах q1≈0 (warm-up) → шум; гейтим: эмитим только если первая
                // четверть набрала ≥5% всех финишей, иначе nan (артефакт разгона).
                if (q1 > 0 && static_cast<double>(q1) >= 0.05 * static_cast<double>(finished_total)) {
                    thr["q4_q1_ratio"] = static_cast<double>(q4) / static_cast<double>(q1);
                } else {
                    thr["q4_q1_ratio"] = nan_v;
                }
                if (ramp_up_ticks >= 0) {
                    thr["ramp_up_ticks"] = ramp_up_ticks;
                }
                thr["window_ticks"] = win;
                thr["series"] = series;
                metrics["throughput"] = thr;
            }
        }

        // === Planner-агрегат за прогон → metrics.planner.<тип_планера> (под -DLORR_STATS;
        // без флага epibtx_observe — no-op → calls==0 → блок пропускается).
        // Namespace = ТОЧНЫЙ тип активного планера в lowercase: EPIBTX_LNS → planner.epibtx_lns,
        // PIBT → planner.pibt, CAUSAL_PIBT → planner.causal_pibt, PEPIBTX_LNS2 →
        // planner.pepibtx_lns2 и т.д. (один планер на прогон). Каждое поле гейтится по
        // НАЛИЧИЮ данных у этого солвера: op_* — у EPIBT/EPIBTX/MSEPIBTX-семейства;
        // recursion/lns/build/push-chain/phase — у EPIBTX-цепочки; mt_* — у PEPIBTX_LNS2;
        // solve_ms/planned_* — у всех (worker меряет). Дубль в planner.active.* — стабильный
        // mirror для CSV-колонок независимо от типа.
        {
            std::lock_guard<std::mutex> lk(epibtx_series_mutex());
            const auto &agg = epibtx_aggregate();
            if (agg.calls > 0) {
                std::string planner_ns = planner_type_to_string(
                        static_cast<PlannerType>(agg.planner_type));
                std::transform(planner_ns.begin(), planner_ns.end(), planner_ns.begin(),
                               [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                const double calls = static_cast<double>(agg.calls);
                ojson ep;
                // Ядро (у всех): worker меряет solve_ms и считает planned_* из horizon.
                ep["calls"] = agg.calls;
                ep["n_agents"] = agg.n_agents_max;
                // Одноразовый build backend (HM + graph/GG + operations, std::call_once
                // в ensure_backend ДО первого solve) — НЕ входит в бюджет тика, но
                // объясняет старт. Скаляр (одно число на прогон). Отличать от per-solve
                // preprocess_time_ms_avg (clear() каждый boundary) ниже.
                if (planner_backend_build_time_ms() > 0.0) {
                    ep["backend_build_time_ms"] = planner_backend_build_time_ms();
                }
                ep["solve_time_ms_avg"] = agg.solve_time_ms_sum / calls;
                ep["solve_time_ms_max"] = agg.solve_time_ms_max;
                // p50/p95 solve по boundary'ям (avg прячет хвост: редкие дорогие
                // solve не видны в среднем, но бьют по бюджету тика).
                {
                    const auto &series = epibtx_series_data();
                    if (!series.empty()) {
                        std::vector<double> solve_sorted;
                        solve_sorted.reserve(series.size());
                        for (const auto &s: series) {
                            solve_sorted.push_back(s.solve_time_ms);
                        }
                        std::sort(solve_sorted.begin(), solve_sorted.end());
                        ep["solve_time_ms_p50"] = percentile_sorted_ms(solve_sorted, 0.50);
                        ep["solve_time_ms_p95"] = percentile_sorted_ms(solve_sorted, 0.95);
                    }
                }
                const long long planned = agg.planned_forward_sum + agg.planned_wait_sum;
                ep["planned_wait_share"] = planned > 0 ? static_cast<double>(agg.planned_wait_sum) / static_cast<double>(planned) : nan_v;
                // Перебор операций (EPIBT/EPIBTX/MSEPIBTX-семейство).
                if (agg.op_considered_sum > 0) {
                    ep["op_considered_avg"] = static_cast<double>(agg.op_considered_sum) / calls;
                    ep["op_accepted_avg"] = static_cast<double>(agg.op_accepted_sum) / calls;
                    ep["op_accept_rate"] = static_cast<double>(agg.op_accepted_sum) / static_cast<double>(agg.op_considered_sum);
                }
                // Рекурсия build (EPIBTX-цепочка).
                if (agg.recursion_sum > 0) {
                    ep["recursion_avg"] = static_cast<double>(agg.recursion_sum) / calls;
                    ep["recursion_max"] = agg.recursion_max;
                }
                // LNS-надстройка EPIBTX_LNS (серийный destroy/repair; plain EPIBTX →
                // нет). Инкапсулировано в ep["lns"] → metrics.planner.<type>.lns.* /
                // CSV planner.active.lns.* — провенанс «это EPIBTX_LNS», не плоский lns_.
                // Гейт по sweeps_sum>0: в MT-режиме (PEPIBTX_LNS) серийный LNS НЕ
                // запускается (работу делает mt.*), sweeps=0 → блок НЕ эмитим, чтобы
                // не сыпать вводящими в заблуждение нулями.
                if (agg.is_lns && agg.lns.sweeps_sum > 0) {
                    ojson lns;
                    lns["sweeps_avg"] = static_cast<double>(agg.lns.sweeps_sum) / calls;
                    lns["sweeps_max"] = agg.lns.sweeps_max;
                    lns["sweeps_accepted_avg"] = static_cast<double>(agg.lns.sweeps_accepted_sum) / calls;
                    lns["accept_rate"] = agg.lns.sweeps_sum > 0
                            ? static_cast<double>(agg.lns.sweeps_accepted_sum) / static_cast<double>(agg.lns.sweeps_sum)
                            : nan_v;
                    if (agg.lns.recursion_sum > 0) {
                        lns["recursion_avg"] = static_cast<double>(agg.lns.recursion_sum) / calls;
                    }
                    lns["solve_time_ms_avg"] = agg.lns.solve_time_ms_sum / calls;
                    ep["lns"] = lns;
                }
                // Build-исходы + push-chain (EPIBTX-цепочка).
                if (agg.build_total_sum > 0) {
                    ep["chain_depth_max"] = agg.chain_depth_max;
                    const double bt = static_cast<double>(agg.build_total_sum);
                    ep["build_total_avg"] = bt / calls;
                    ep["build_reject_share"] = static_cast<double>(agg.build_rejected_sum) / bt;
                    ep["build_timeout_share"] = static_cast<double>(agg.build_timeout_sum) / bt;
                    ep["accept_first_try_share"] = static_cast<double>(agg.build_accept_first_try_sum) / bt;
                    ep["accept_via_chain_share"] = static_cast<double>(agg.build_accept_via_chain_sum) / bt;
                }
                if (agg.push_chain_count_sum > 0) {
                    ep["push_chain_depth_avg"] = static_cast<double>(agg.push_chain_depth_sum_sum) / static_cast<double>(agg.push_chain_count_sum);
                }
                const long long final_total = agg.agents_wait_final_sum + agg.agents_move_final_sum;
                if (final_total > 0) {
                    ep["agents_wait_final_share"] = static_cast<double>(agg.agents_wait_final_sum) / static_cast<double>(final_total);
                    // Агентов, брошенных солвером на init (forced-F не зарезервировался):
                    // средн. на boundary. Всплеск = локальный gridlock, который планер
                    // не разрулил (≠ agents_wait_final: те выбрали W, эти пропущены).
                    ep["agents_skipped_init_avg"] = static_cast<double>(agg.agents_skipped_init_sum) / calls;
                }
                // Фазовые тайминги (EPIBTX-цепочка); основной solve_time_ms — выше (ядро).
                // preprocess_time_ms_avg — вся per-solve подготовка (clear: чистка прошлого
                // состояния + построение структур ДО solve-цикла), надмножество
                // cleanup + init_smart_dist. Отличать от одноразового backend_build_time_ms.
                if (agg.preprocess_time_ms_sum > 0.0) {
                    ep["preprocess_time_ms_avg"] = agg.preprocess_time_ms_sum / calls;
                }
                if (agg.cleanup_time_ms_sum > 0.0 || agg.init_smart_dist_time_ms_sum > 0.0) {
                    ep["cleanup_time_ms_avg"] = agg.cleanup_time_ms_sum / calls;
                    ep["init_smart_dist_time_ms_avg"] = agg.init_smart_dist_time_ms_sum / calls;
                }
                // MT (PEPIBTX/PEPIBTX_LNS): работа воркеров + потери (отброшенные
                // chain'ы = выброшенная работа: fail-share/claim_busy/overflow
                // локализуют, КУДА уходит параллелизм). Гейт по workers_max —
                // single-thread fallback (K<=1 / resv_mode=1) блок не эмитит.
                if (agg.mt.workers_max > 0) {
                    // MT-движок PEPIBTX_LNS (параллельные воркеры + ALNS). Инкапсулировано
                    // в ep["mt"] → metrics.planner.<type>.mt.* / CSV planner.active.mt.* —
                    // провенанс «это движок PEPIBTX_LNS», не плоский mt_.
                    ojson mt;
                    mt["workers"] = agg.mt.workers_max;
                    mt["rounds_avg"] = static_cast<double>(agg.mt.rounds_sum) / calls;
                    mt["rounds_max"] = agg.mt.rounds_max;
                    mt["iterations_avg"] = static_cast<double>(agg.mt.iterations_sum) / calls;
                    mt["chains_accepted_avg"] = static_cast<double>(agg.mt.chains_accepted_sum) / calls;
                    mt["chain_accept_rate"] = agg.mt.iterations_sum > 0
                            ? static_cast<double>(agg.mt.chains_accepted_sum) / static_cast<double>(agg.mt.iterations_sum)
                            : nan_v;
                    mt["commits_ok_avg"] = static_cast<double>(agg.mt.commits_ok_sum) / calls;
                    mt["commits_failed_avg"] = static_cast<double>(agg.mt.commits_failed_sum) / calls;
                    const long long commit_attempts = agg.mt.commits_ok_sum + agg.mt.commits_failed_sum;
                    mt["commit_fail_share"] = commit_attempts > 0
                            ? static_cast<double>(agg.mt.commits_failed_sum) / static_cast<double>(commit_attempts)
                            : nan_v;
                    // Пустые коммиты (re-place в тот же op) = работа впустую:
                    // главный индикатор полезности LNS-итераций.
                    mt["commits_noop_avg"] = static_cast<double>(agg.mt.commits_noop_sum) / calls;
                    mt["commit_noop_share"] = agg.mt.commits_ok_sum > 0
                            ? static_cast<double>(agg.mt.commits_noop_sum) / static_cast<double>(agg.mt.commits_ok_sum)
                            : nan_v;
                    mt["construct_time_ms_avg"] = agg.mt.construct_time_ms_sum / calls;
                    mt["lns_time_ms_avg"] = agg.mt.lns_time_ms_sum / calls;
                    const double phase_total_ms = agg.mt.construct_time_ms_sum + agg.mt.lns_time_ms_sum;
                    mt["lns_time_share"] = phase_total_ms > 0.0
                            ? agg.mt.lns_time_ms_sum / phase_total_ms
                            : nan_v;
                    mt["claim_busy_avg"] = static_cast<double>(agg.mt.claim_busy_sum) / calls;
                    mt["overlay_overflows_avg"] = static_cast<double>(agg.mt.overlay_overflows_sum) / calls;
                    mt["stale_aborts_avg"] = static_cast<double>(agg.mt.stale_aborts_sum) / calls;
                    if (agg.mt.cluster_attempts_sum > 0) {
                        mt["cluster_attempts_avg"] = static_cast<double>(agg.mt.cluster_attempts_sum) / calls;
                        mt["cluster_commit_rate"] =
                                static_cast<double>(agg.mt.cluster_commits_sum) / static_cast<double>(agg.mt.cluster_attempts_sum);
                    }
                    mt["committed_delta_avg"] = agg.mt.committed_delta_sum / calls;
                    // ALNS-операторы (LORR_PEPIBTX_ALNS) → mt.alns.<op>.*: куда ушли
                    // попытки воркеров, какие операторы реально пишут состояние
                    // (wrote_rate), сколько score-дельты и wall-времени принёс каждый.
                    // Гейт по суммарным попыткам — при ALNS off блок не эмитится.
                    {
                        static const char *kAlnsOpNames[EpibtxMtInfo::kAlnsOps] = {
                                "replace", "gap", "stuck", "hot", "cluster"};
                        long long alns_attempts_total = 0;
                        for (uint32_t op = 0; op < EpibtxMtInfo::kAlnsOps; op++) {
                            alns_attempts_total += agg.mt.alns_attempts_sum[op];
                        }
                        if (alns_attempts_total > 0) {
                            ojson alns;
                            for (uint32_t op = 0; op < EpibtxMtInfo::kAlnsOps; op++) {
                                ojson o;
                                o["attempts_avg"] =
                                        static_cast<double>(agg.mt.alns_attempts_sum[op]) / calls;
                                o["wrote_rate"] = agg.mt.alns_attempts_sum[op] > 0
                                        ? static_cast<double>(agg.mt.alns_wrote_sum[op]) /
                                                  static_cast<double>(agg.mt.alns_attempts_sum[op])
                                        : nan_v;
                                o["delta_avg"] = agg.mt.alns_delta_sum[op] / calls;
                                o["time_ms_avg"] = agg.mt.alns_time_ms_sum[op] / calls;
                                alns[kAlnsOpNames[op]] = o;
                            }
                            mt["alns"] = alns;
                        }
                    }
                    ep["mt"] = mt;
                }
                if (!metrics.contains("planner")) {
                    metrics["planner"] = ojson::object();
                }
                metrics["planner"][planner_ns] = ep;
                metrics["planner"]["active"] = ep;  // стабильный mirror для CSV
            }
        }

        // === Scheduler-агрегат за прогон → metrics.scheduler.<тип_шедулера> (под
        // -DLORR_STATS; calls==0 → блок пропускается). Namespace = ТОЧНЫЙ тип шедулера
        // в lowercase: topk_hungarian_greedy / greedy / multi_greedy / hungarian_greedy /
        // ssp_greedy / lns / lns2 / default. Поле гейтится по наличию данных у этого
        // шедулера: free_*/fixed_taken/budget — у DpScheduler-семейства; mode/refine/
        // topk_unique — у TOPK; lns_* — у LNS/LNS2; calls/solve_ms/assigned — у всех.
        // Дубль в scheduler.active.* — стабильный mirror для CSV-колонок.
        {
            std::lock_guard<std::mutex> lk(scheduler_series_mutex());
            const auto &agg = scheduler_aggregate();
            if (agg.calls > 0) {
                std::string sched_ns = scheduler_type_to_string(
                        static_cast<SchedulerType>(agg.scheduler_type));
                std::transform(sched_ns.begin(), sched_ns.end(), sched_ns.begin(),
                               [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                const double calls = static_cast<double>(agg.calls);
                ojson sa;
                // Ядро (у всех шедулеров).
                sa["calls"] = agg.calls;
                sa["solve_time_ms_avg"] = agg.solve_time_ms_sum / calls;
                sa["solve_time_ms_max"] = agg.solve_time_ms_max;
                {
                    const auto &series = scheduler_series_data();
                    if (!series.empty()) {
                        std::vector<double> solve_sorted;
                        solve_sorted.reserve(series.size());
                        for (const auto &s: series) {
                            solve_sorted.push_back(s.solve_time_ms);
                        }
                        std::sort(solve_sorted.begin(), solve_sorted.end());
                        sa["solve_time_ms_p50"] = percentile_sorted_ms(solve_sorted, 0.50);
                        sa["solve_time_ms_p95"] = percentile_sorted_ms(solve_sorted, 0.95);
                    }
                }
                sa["agents_without_task_avg"] = static_cast<double>(agg.agents_without_task_sum) / calls;
                sa["agents_without_task_max"] = agg.agents_without_task_max;
                sa["n_agents_max"] = agg.n_agents_max;
                // dp-common (DpScheduler-семейство): затор очереди + дефицит бюджета.
                if (agg.free_tasks_max > 0 || agg.free_agents_max > 0) {
                    sa["free_tasks_avg"] = static_cast<double>(agg.free_tasks_sum) / calls;
                    sa["free_tasks_max"] = agg.free_tasks_max;
                    sa["free_agents_avg"] = static_cast<double>(agg.free_agents_sum) / calls;
                    sa["free_agents_max"] = agg.free_agents_max;
                    sa["fixed_taken_avg"] = static_cast<double>(agg.fixed_taken_sum) / calls;
                    // avg/min бюджета — по run'ам с реальной DP-работой (budget_runs),
                    // без tick0 DEFAULT-нуля (см. scheduler_series.hpp).
                    sa["budget_remaining_time_ms_avg"] = agg.budget_runs > 0 ? agg.budget_remaining_time_ms_sum / static_cast<double>(agg.budget_runs) : nan_v;
                    if (agg.budget_seen) {
                        sa["budget_remaining_time_ms_min"] = agg.budget_remaining_time_ms_min;
                    }
                }
                // TOPK-специфика: сполз ли в greedy-fallback (hungarian_share) + объём
                // кандидат-задач (topk_unique). refine_churn гейтим ОТДЕЛЬНО по своей
                // сумме — refine выключен по умолчанию, иначе вечный 0-столбец.
                if (agg.mode_known_runs > 0) {
                    sa["hungarian_share"] = static_cast<double>(agg.hungarian_runs) / static_cast<double>(agg.mode_known_runs);
                    sa["topk_unique_tasks_avg"] = static_cast<double>(agg.topk_unique_tasks_sum) / calls;
                }
                if (agg.refine_churn_sum > 0) {
                    sa["refine_churn_avg"] = static_cast<double>(agg.refine_churn_sum) / calls;
                }
                // LNS-специфика (объём оптимизации).
                if (agg.lns_iters_sum > 0) {
                    sa["lns_iters_avg"] = static_cast<double>(agg.lns_iters_sum) / calls;
                    sa["lns_accepted_avg"] = static_cast<double>(agg.lns_accepted_sum) / calls;
                }
                // rebuild_dp starvation (DpScheduler-семейство): rdp_exit_deadline>0 =
                // воркер бросил пересборку dp[r] по дедлайну → назначения на устаревших
                // дистанциях. coverage = processed/free_robots (на флагмане deadline=0 = здоров).
                if (agg.rdp_robots_processed_sum > 0) {
                    sa["rdp_exit_deadline_sum"] = agg.rdp_exit_deadline_sum;
                    sa["rdp_exit_deadline_avg"] = static_cast<double>(agg.rdp_exit_deadline_sum) / calls;
                    sa["rdp_robots_processed_avg"] = static_cast<double>(agg.rdp_robots_processed_sum) / calls;
                }
                // TOPK Hungarian real/dummy + тайминги. dummy_share растёт = matcher не
                // находит реальных top-K задач → greedy step-4 (ТИХИЙ сполз в greedy при
                // mode_used==1, чего mode_used не видит). build vs JV = где «горит» solve_ms.
                const long long hungarian_total = agg.hungarian_assigned_real_sum + agg.hungarian_assigned_dummy_sum;
                if (hungarian_total > 0) {
                    sa["hungarian_assigned_real_avg"] = static_cast<double>(agg.hungarian_assigned_real_sum) / calls;
                    sa["hungarian_assigned_dummy_avg"] = static_cast<double>(agg.hungarian_assigned_dummy_sum) / calls;
                    sa["hungarian_dummy_share"] = static_cast<double>(agg.hungarian_assigned_dummy_sum) / static_cast<double>(hungarian_total);
                    sa["topk_build_time_ms_avg"] = agg.topk_build_time_ms_sum / calls;
                    sa["hungarian_solve_time_ms_avg"] = agg.hungarian_solve_time_ms_sum / calls;
                }
                if (!metrics.contains("scheduler")) {
                    metrics["scheduler"] = ojson::object();
                }
                metrics["scheduler"][sched_ns] = sa;
                metrics["scheduler"]["active"] = sa;  // стабильный mirror для CSV
            }
        }

        // === Executor-агрегат за прогон → metrics.executor.<тип_executor'а> (под
        // -DLORR_STATS; calls==0 → блок пропускается). Namespace = ТОЧНЫЙ тип executor'а
        // в lowercase: priority_tpg / rolling / chain_push / smart / default. + executor.active
        // (стабильный mirror для CSV). avg_ms/max_ms (из executorTimes, выше) остаются плоско
        // на metrics.executor (универсальный wall-time, не из этого канала). ВАЖНО: диагностика
        // считается на уровне диспатча next_command (поведение флота: go/stop/stuck/delay/
        // headguard) — одинаковая по форме для всех executor-политик; namespace по типу — для
        // консистентности с planner.<тип>/scheduler.<тип>. В STEP-режиме политика executor'а
        // обходится (EPIBTX отдаёт horizon напрямую), тип = сконфигурированный.
        {
            std::lock_guard<std::mutex> lk(executor_series_mutex());
            const auto &agg = executor_aggregate();
            if (agg.calls > 0) {
                std::string exec_ns = executor_type_to_string(
                        static_cast<ExecutorType>(agg.executor_type));
                std::transform(exec_ns.begin(), exec_ns.end(), exec_ns.begin(),
                               [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                const double calls = static_cast<double>(agg.calls);
                ojson ex;
                ex["calls"] = agg.calls;
                ex["agents_go_avg"] = static_cast<double>(agg.agents_go_sum) / calls;
                ex["agents_go_max"] = agg.agents_go_max;
                ex["agents_stop_avg"] = static_cast<double>(agg.agents_stop_sum) / calls;
                ex["agents_stop_max"] = agg.agents_stop_max;
                ex["n_agents_max"] = agg.n_agents_max;
                // Диагностика давления/застоя по тикам (head-conflict, delay, soft-deadlock).
                ex["headguard_rewrites_avg"] = static_cast<double>(agg.headguard_rewrites_sum) / calls;
                ex["headguard_rewrites_max"] = agg.headguard_rewrites_max;
                ex["agents_in_delay_avg"] = static_cast<double>(agg.agents_in_delay_sum) / calls;
                ex["agents_in_delay_max"] = agg.agents_in_delay_max;
                ex["agents_stuck_avg"] = static_cast<double>(agg.agents_stuck_sum) / calls;
                ex["agents_stuck_max"] = agg.agents_stuck_max;
                if (!metrics.contains("executor")) {
                    metrics["executor"] = ojson::object();
                }
                metrics["executor"][exec_ns] = ex;
                metrics["executor"]["active"] = ex;  // стабильный mirror для CSV
            }
        }

        // === Environment per-tick агрегат → metrics.environment.* (под -DLORR_STATS;
        // без флага environment_observe — no-op → calls==0 → блок пропускается).
        // Физическое состояние карты по тикам: агентов в движении / в ожидании
        // (снимок env->system_states, не executor-команды). occupied_cells убрана:
        // == n_agents всегда (агенты не делят клетку), нулевая диагностичность.
        {
            std::lock_guard<std::mutex> lk(environment_series_mutex());
            const auto &agg = environment_aggregate();
            if (agg.calls > 0) {
                ojson env;
                env["calls"] = agg.calls;
                env["agents_moving_avg"] = static_cast<double>(agg.agents_moving_sum) / static_cast<double>(agg.calls);
                env["agents_moving_max"] = agg.agents_moving_max;
                env["agents_waiting_avg"] = static_cast<double>(agg.agents_waiting_sum) / static_cast<double>(agg.calls);
                env["agents_waiting_max"] = agg.agents_waiting_max;
                metrics["environment"] = env;
            }
        }

        // === Planner dispatch-агрегат → metrics.planner.dispatch. Собирается ВНУТРИ
        // straple::bridge::detail::Planner (planner_dispatch.cpp) на каждый solver-run.
        // Наполняется только в PlannerMode::DEFAULT (bridge-driven); в STEP/TICK calls==0.
        {
            const auto &pm = straple::bridge::detail::active_planner_metrics();
            if (pm.calls > 0) {
                ojson dp;
                dp["calls"] = static_cast<long long>(pm.calls);
                dp["solve_ms_avg"] = pm.solve_ms_sum / static_cast<double>(pm.calls);
                dp["solve_ms_max"] = pm.solve_ms_max;
                dp["horizon_cells_avg"] =
                        static_cast<double>(pm.horizon_cells_sum) / static_cast<double>(pm.calls);
                dp["empty_share"] =
                        static_cast<double>(pm.empty_runs) / static_cast<double>(pm.calls);
                if (!metrics.contains("planner")) {
                    metrics["planner"] = ojson::object();
                }
                metrics["planner"]["dispatch"] = dp;
            }
        }

        // === Scheduler dispatch-агрегат → metrics.scheduler.dispatch. Собирается ВНУТРИ
        // straple::bridge::detail::Scheduler (scheduler_dispatch.cpp) на каждый scheduler-run.
        // В отличие от planner.dispatch.* (0 в STEP-режиме), scheduler гоняется на S-треке
        // каждый scheduler-tick, поэтому наполняется и в стандартном smoke.
        {
            const auto &sm = straple::bridge::detail::active_scheduler_metrics();
            if (sm.calls > 0) {
                ojson sd;
                sd["calls"] = static_cast<long long>(sm.calls);
                sd["solve_ms_avg"] = sm.solve_ms_sum / static_cast<double>(sm.calls);
                sd["solve_ms_max"] = sm.solve_ms_max;
                sd["assigned_agents_avg"] =
                        static_cast<double>(sm.assigned_agents_sum) / static_cast<double>(sm.calls);
                sd["update_ms_avg"] = sm.update_ms_sum / static_cast<double>(sm.calls);
                sd["rebuild_dp_time_ms_avg"] = sm.rebuild_dp_time_ms_sum / static_cast<double>(sm.calls);
                sd["solve_phase_ms_avg"] = sm.solve_phase_ms_sum / static_cast<double>(sm.calls);
                if (!metrics.contains("scheduler")) {
                    metrics["scheduler"] = ojson::object();
                }
                metrics["scheduler"]["dispatch"] = sd;
            }
        }

        // === Reassign-thrash диагностика → metrics.scheduler.reassign (задача 47) —
        // метрика «как работал шедулер» (reassign — его механика). Под-неймспейс scheduler
        // (рядом с scheduler.dispatch/series); viewer.html/collectMetricSeries подхватывает
        // вложенный scheduler.reassign.series отдельным слоем, кривые накладываются на
        // metrics.throughput.series по общей оси tick.
        // Собирается на MAIN-thread в schedule_impl по committed-расписанию env: как
        // часто агенту меняют ещё НЕначатую (idx_next_loc==0) живую задачу до того,
        // как он к ней доехал (switch_before_open = истинный thrash), vs легитимный
        // оборот (switch_after_gone = прежняя задача завершилась). Live-счётчик,
        // точнее пост-хок reassignment_rate (тот считает по actualSchedule и не
        // различает before-open). Нужен для валидации гипотезы «reassign кружит».
        {
            const auto &rt = straple::bridge::detail::active_reassign_thrash_metrics();
            if (rt.observed_ticks > 0) {
                ojson rj;
                rj["observed_ticks"] = static_cast<long long>(rt.observed_ticks);
                rj["committed_switch_total"] = static_cast<long long>(rt.committed_switch_total);
                rj["switch_before_open_total"] = static_cast<long long>(rt.switch_before_open_total);
                rj["switch_after_gone_total"] = static_cast<long long>(rt.switch_after_gone_total);
                rj["agents_ever_thrashed"] = static_cast<long long>(rt.agents_ever_thrashed);
                rj["max_switches_before_open"] = static_cast<long long>(rt.max_switches_before_open);
                // Нормировка «thrash-смен на тик» — сравнимо между картами/прогонами.
                rj["switch_before_open_per_tick"] =
                        static_cast<double>(rt.switch_before_open_total)
                        / static_cast<double>(rt.observed_ticks);
                // Per-tick кривые (под -DLORR_STATS; submission → пусто). Формат SoA как
                // metrics.throughput.series → viewer накладывает thrash на throughput по
                // общей оси X (tick). switch_before_open — главная кривая «reassign кружит».
                const auto rseries = straple::bridge::detail::active_reassign_thrash_series();
                if (!rseries.tick.empty()) {
                    ojson s_tick = ojson::array(), s_sbo = ojson::array(),
                          s_cs = ojson::array(), s_sag = ojson::array(),
                          s_awt = ojson::array();
                    for (size_t i = 0; i < rseries.tick.size(); i++) {
                        s_tick.push_back(rseries.tick[i]);
                        s_sbo.push_back(rseries.switch_before_open[i]);
                        s_cs.push_back(rseries.committed_switch[i]);
                        s_sag.push_back(rseries.switch_after_gone[i]);
                        s_awt.push_back(rseries.agents_with_task[i]);
                    }
                    ojson ser;
                    ser["tick"] = s_tick;
                    ser["switch_before_open"] = s_sbo;         // главная кривая thrash
                    ser["committed_switch"] = s_cs;            // вся reassign-активность
                    ser["switch_after_gone"] = s_sag;          // легитимный оборот
                    ser["agents_with_task"] = s_awt;           // нормировка
                    rj["series"] = ser;
                }
                if (!metrics.contains("scheduler")) {
                    metrics["scheduler"] = ojson::object();
                }
                metrics["scheduler"]["reassign"] = rj;
            }
        }

        // === World observe-only трекер → metrics.world (задача 59, Phase 1) —
        // валидация наблюдателя связки агент↔задача: суммарные счётчики (hard_commit/
        // done/observed_ticks/delay) + разреженный SoA-поток detected-событий
        // {tick,agent,task_id,seq,kind} для офлайн-джойна с harness-ground-truth
        // js["events"] на (agent, task_id, seq). Появляется только если world.observe
        // был включён (observed_ticks>0). event-массивы наполняются под -DLORR_STATS.
        {
            const auto wm = straple::bridge::detail::active_world_metrics();
            if (wm.observed_ticks > 0) {
                ojson wj;
                wj["observed_ticks"] = wm.observed_ticks;
                wj["hard_commit_total"] = wm.hard_commit_total;
                wj["done_total"] = wm.done_total;
                wj["agents_in_delay_ticks"] = wm.agents_in_delay_ticks;
                wj["max_delay_bracket"] = static_cast<long long>(wm.max_delay_bracket);
                wj["max_delay_age"] = static_cast<long long>(wm.max_delay_age);
                wj["fresh_goal_idx_bumps"] = wm.fresh_goal_idx_bumps;
                wj["validate_failures"] = wm.validate_failures;
                if (!wm.event_tick.empty()) {
                    ojson e_tick = ojson::array(), e_agent = ojson::array(),
                          e_task = ojson::array(), e_seq = ojson::array(),
                          e_kind = ojson::array();
                    for (size_t i = 0; i < wm.event_tick.size(); i++) {
                        e_tick.push_back(wm.event_tick[i]);
                        e_agent.push_back(wm.event_agent[i]);
                        e_task.push_back(wm.event_task_id[i]);
                        e_seq.push_back(wm.event_seq[i]);
                        e_kind.push_back(wm.event_kind[i]);  // 1=hard_commit, 2=done
                    }
                    ojson events;
                    events["tick"] = e_tick;
                    events["agent"] = e_agent;
                    events["task_id"] = e_task;
                    events["seq"] = e_seq;
                    events["kind"] = e_kind;
                    wj["events"] = events;
                }
                metrics["world"] = wj;
            }
        }

        // === EPIBTX per-boundary серии (под -DLORR_STATS, т.е. по дефолту вкл.,
        // submission/compile.sh OFF): рекурсия (число+глубина), LNS-свипы, planned
        // F/W, solve_ms ПО ТИКАМ — кривые «как работал планер» для
        // scripts/metrics_viewer.html.
#ifdef LORR_STATS
        {
            std::lock_guard<std::mutex> lk(epibtx_series_mutex());
            const auto &data = epibtx_series_data();
            if (!data.empty()) {
                ojson tk = ojson::array(), rec = ojson::array(), pf = ojson::array(),
                      pw = ojson::array(), sm = ojson::array(), cd = ojson::array(),
                      brj = ojson::array(), bto = ojson::array(), opc = ojson::array(),
                      opa = ojson::array(), awf = ojson::array(), ski = ojson::array(),
                      prp = ojson::array();
                // LNS-серии эмитим только когда серийный LNS реально работал
                // (any sweeps>0). В MT-режиме (PEPIBTX_LNS) серийный LNS не запускается
                // → sweeps=0 → блок не эмитим (иначе пустые нулевые кривые lns.*).
                const bool is_lns = std::any_of(data.begin(), data.end(),
                        [](const EpibtxInfo &s) { return s.lns.sweeps > 0; });
                ojson lsw = ojson::array(), lac = ojson::array(), lrec = ojson::array(),
                      ltm = ojson::array();
                // MT-серии — только когда MT реально гонялся (иначе нулевой шум).
                const bool is_mt = std::any_of(data.begin(), data.end(), [](const EpibtxInfo &s) {
                    return s.mt.workers > 0;
                });
                ojson mit = ojson::array(), mac = ojson::array(), mcf = ojson::array(),
                      mcb = ojson::array(), mov = ojson::array(), mst = ojson::array(),
                      mrd = ojson::array(), mct = ojson::array(), mlt = ojson::array(),
                      mcd = ojson::array(), mno = ojson::array();
                // Пооператорные ALNS-времена MT-LNS-фазы (какие «шаги» и сколько
                // работали): [0]=replace [1]=gap [2]=stuck [3]=hot [4]=cluster.
                std::array<ojson, EpibtxMtInfo::kAlnsOps> alns_time_arr, alns_att_arr;
                for (auto &a : alns_time_arr) { a = ojson::array(); }
                for (auto &a : alns_att_arr) { a = ojson::array(); }
                for (const auto &s: data) {
                    tk.push_back(s.tick);
                    rec.push_back(s.recursion);
                    pf.push_back(s.planned_forward);
                    pw.push_back(s.planned_wait);
                    sm.push_back(s.solve_time_ms);
                    prp.push_back(s.preprocess_time_ms);
                    cd.push_back(s.max_chain_depth);
                    brj.push_back(s.build_rejected);
                    bto.push_back(s.build_timeout);
                    opc.push_back(s.op_considered);
                    opa.push_back(s.op_accepted);
                    awf.push_back(s.agents_wait_final);
                    ski.push_back(s.agents_skipped_init);
                    if (is_lns) {
                        lsw.push_back(s.lns.sweeps);
                        lac.push_back(s.lns.sweeps_accepted);
                        lrec.push_back(s.lns.recursion);
                        ltm.push_back(s.lns.solve_time_ms);
                    }
                    if (is_mt) {
                        mit.push_back(s.mt.iterations);
                        mac.push_back(s.mt.chains_accepted);
                        mcf.push_back(s.mt.commits_failed);
                        mcb.push_back(s.mt.claim_busy);
                        mov.push_back(s.mt.overlay_overflows);
                        mst.push_back(s.mt.stale_aborts);
                        mrd.push_back(s.mt.rounds);
                        mct.push_back(s.mt.construct_time_ms);  // время базового построения
                        mlt.push_back(s.mt.lns_time_ms);        // время MT-LNS-фазы
                        mcd.push_back(s.mt.committed_delta);
                        mno.push_back(s.mt.commits_noop);
                        for (uint32_t op = 0; op < EpibtxMtInfo::kAlnsOps; op++) {
                            alns_time_arr[op].push_back(s.mt.alns_time_ms[op]);
                            alns_att_arr[op].push_back(s.mt.alns_attempts[op]);
                        }
                    }
                }
                ojson series;
                series["tick"] = tk;
                series["recursion"] = rec;
                series["chain_depth"] = cd;
                series["planned_forward"] = pf;
                series["planned_wait"] = pw;
                series["solve_time_ms"] = sm;
                series["preprocess_time_ms"] = prp;
                series["build_rejected"] = brj;
                series["build_timeout"] = bto;
                series["op_considered"] = opc;
                series["op_accepted"] = opa;
                series["agents_wait_final"] = awf;
                series["agents_skipped_init"] = ski;
                // Инкапсуляция по слою солвера: series.lns.* — надстройка EPIBTX_LNS
                // (серийный destroy/repair), series.mt.* — движок PEPIBTX_LNS
                // (параллельные воркеры). Viewer рекурсит на 1 уровень → показывает
                // «lns.solve_time_ms» / «mt.lns_time_ms» с провенансом, а не плоский
                // mt_/lns_ префикс. Пустые слои не эмитятся (не грузят легенду).
                if (is_lns) {
                    ojson lns_ser;
                    lns_ser["sweeps"] = lsw;
                    lns_ser["sweeps_accepted"] = lac;
                    lns_ser["recursion"] = lrec;
                    lns_ser["solve_time_ms"] = ltm;
                    series["lns"] = lns_ser;
                }
                if (is_mt) {
                    ojson mt_ser;
                    mt_ser["iterations"] = mit;
                    mt_ser["chains_accepted"] = mac;
                    mt_ser["commits_failed"] = mcf;
                    mt_ser["commits_noop"] = mno;
                    mt_ser["claim_busy"] = mcb;
                    mt_ser["overlay_overflows"] = mov;
                    mt_ser["stale_aborts"] = mst;
                    mt_ser["rounds"] = mrd;
                    mt_ser["construct_time_ms"] = mct;
                    mt_ser["lns_time_ms"] = mlt;
                    mt_ser["committed_delta"] = mcd;
                    static const char *kAlnsOpNames[EpibtxMtInfo::kAlnsOps] = {
                            "replace", "gap", "stuck", "hot", "cluster"};
                    for (uint32_t op = 0; op < EpibtxMtInfo::kAlnsOps; op++) {
                        mt_ser[std::string("alns_") + kAlnsOpNames[op] + "_time_ms"] = alns_time_arr[op];
                        mt_ser[std::string("alns_") + kAlnsOpNames[op] + "_attempts"] = alns_att_arr[op];
                    }
                    series["mt"] = mt_ser;
                }
                if (!metrics.contains("planner")) {
                    metrics["planner"] = ojson::object();
                }
                metrics["planner"]["series"] = series;
            }
        }
#endif

        // === Scheduler per-tick серии → metrics.scheduler.series (под -DLORR_STATS):
        // solve_ms, idle/free агентов и задач ПО scheduler-run'ам — кривые «как
        // работал шедулер» для scripts/metrics_viewer.html.
#ifdef LORR_STATS
        {
            std::lock_guard<std::mutex> lk(scheduler_series_mutex());
            const auto &data = scheduler_series_data();
            if (!data.empty()) {
                ojson tk = ojson::array(), sm = ojson::array(), aw = ojson::array(),
                      mu = ojson::array(), rc = ojson::array(),
                      ft = ojson::array(), fa = ojson::array(), br = ojson::array(),
                      prp = ojson::array(), rdp = ojson::array();
                for (const auto &s: data) {
                    tk.push_back(s.tick);
                    sm.push_back(s.solve_time_ms);
                    prp.push_back(s.preprocess_time_ms);
                    rdp.push_back(s.rebuild_dp_time_ms);
                    aw.push_back(s.agents_without_task);
                    mu.push_back(s.mode_used);
                    rc.push_back(s.refine_churn);
                    ft.push_back(s.free_tasks);
                    fa.push_back(s.free_agents);
                    br.push_back(s.budget_remaining_time_ms);
                }
                ojson series;
                series["tick"] = tk;
                series["solve_time_ms"] = sm;
                series["preprocess_time_ms"] = prp;
                series["rebuild_dp_time_ms"] = rdp;
                series["agents_without_task"] = aw;
                series["mode_used"] = mu;
                series["refine_churn"] = rc;
                series["free_tasks"] = ft;
                series["free_agents"] = fa;
                series["budget_remaining_time_ms"] = br;
                if (!metrics.contains("scheduler")) {
                    metrics["scheduler"] = ojson::object();
                }
                metrics["scheduler"]["series"] = series;
            }
        }
#endif

        // === Executor per-tick серии → metrics.executor.series (под -DLORR_STATS):
        // агентов поехало/встало ПО sim-тикам — кривые поведения диспатча для
        // scripts/metrics_viewer.html.
#ifdef LORR_STATS
        {
            std::lock_guard<std::mutex> lk(executor_series_mutex());
            const auto &data = executor_series_data();
            if (!data.empty()) {
                ojson tk = ojson::array(), go = ojson::array(), st = ojson::array(),
                      hg = ojson::array(), idl = ojson::array(), stk = ojson::array();
                for (const auto &s: data) {
                    tk.push_back(s.tick);
                    go.push_back(s.agents_go);
                    st.push_back(s.agents_stop);
                    hg.push_back(s.headguard_rewrites);
                    idl.push_back(s.agents_in_delay);
                    stk.push_back(s.agents_stuck);
                }
                ojson series;
                series["tick"] = tk;
                series["agents_go"] = go;
                series["agents_stop"] = st;
                series["headguard_rewrites"] = hg;
                series["agents_in_delay"] = idl;
                series["agents_stuck"] = stk;
                if (!metrics.contains("executor")) {
                    metrics["executor"] = ojson::object();
                }
                metrics["executor"]["series"] = series;
            }
        }
#endif

        // === Environment per-tick серии → metrics.environment.series (под
        // -DLORR_STATS): агентов в движении / в ожидании ПО sim-тикам — кривые
        // физического состояния карты для scripts/metrics_viewer.html.
#ifdef LORR_STATS
        {
            std::lock_guard<std::mutex> lk(environment_series_mutex());
            const auto &data = environment_series_data();
            if (!data.empty()) {
                ojson tk = ojson::array(), mv = ojson::array(), wt = ojson::array();
                for (const auto &s: data) {
                    tk.push_back(s.tick);
                    mv.push_back(s.agents_moving);
                    wt.push_back(s.agents_waiting);
                }
                ojson series;
                series["tick"] = tk;
                series["agents_moving"] = mv;
                series["agents_waiting"] = wt;
                if (!metrics.contains("environment")) {
                    metrics["environment"] = ojson::object();
                }
                metrics["environment"]["series"] = series;
            }
        }
#endif

        // === Ресурсы процесса (RSS/CPU/threads) → metrics.resources (под
        // -DLORR_STATS): агрегаты max/avg (→ CSV resources_*) + per-сэмпл серия
        // (~1 Гц, ось X = sim-тик) для кривых в viewer.html / metrics_viewer.html.
        // Сэмплер — utils/resource_series.hpp (фоновый поток, /proc/self).
#ifdef LORR_STATS
        {
            std::lock_guard<std::mutex> lk(straple::resource_series_mutex());
            const auto &data = straple::resource_series_data();
            if (!data.empty()) {
                double mem_max = 0.0, mem_sum = 0.0, cpu_max = 0.0, cpu_sum = 0.0;
                long long threads_max = 0;
                ojson tk = ojson::array(), mem = ojson::array(), cpu = ojson::array(),
                      thr_alive = ojson::array();
                for (const auto &s: data) {
                    tk.push_back(s.tick);
                    mem.push_back(s.mem_rss_gb);
                    cpu.push_back(s.cpu_threads_used);
                    thr_alive.push_back(s.threads_alive);
                    mem_sum += s.mem_rss_gb;
                    cpu_sum += s.cpu_threads_used;
                    mem_max = std::max(mem_max, s.mem_rss_gb);
                    cpu_max = std::max(cpu_max, s.cpu_threads_used);
                    threads_max = std::max<long long>(threads_max, s.threads_alive);
                }
                const double inv = 1.0 / static_cast<double>(data.size());
                ojson res;
                res["samples"] = static_cast<long long>(data.size());
                res["mem_rss_gb_max"] = mem_max;
                res["mem_rss_gb_avg"] = mem_sum * inv;
                res["cpu_threads_used_max"] = cpu_max;
                res["cpu_threads_used_avg"] = cpu_sum * inv;
                res["threads_alive_max"] = threads_max;
                ojson series;
                series["tick"] = tk;
                series["mem_rss_gb"] = mem;
                series["cpu_threads_used"] = cpu;
                series["threads_alive"] = thr_alive;
                res["series"] = series;
                metrics["resources"] = res;
            }
        }
#endif

        // === TrafficFlow guide-сервис → metrics.trafficFlow (под -DLORR_STATS):
        // per-cycle серия (ось X = sim-тик) — время цикла, перестроено/кандидатов,
        // deadline-timeout, отставание guide (релевантность) и доля агентов на своём
        // guide-пути (следование). Источник — planner/traffic_flow/traffic_flow_series.hpp
        // (наполняется в TrafficFlow::compute_presence). Кривые — плашка trafficFlow.
#ifdef LORR_STATS
        {
            std::lock_guard<std::mutex> lk(straple::tflow_series_mutex());
            const auto &data = straple::tflow_series_data();
            if (!data.empty()) {
                ojson tk = ojson::array(), cms = ojson::array(), rb = ojson::array(),
                      cand = ojson::array(), tout = ojson::array(),
                      lavg = ojson::array(), lmax = ojson::array(),
                      onp = ojson::array(), plen = ojson::array();
                double cms_max = 0.0, cms_sum = 0.0, onp_sum = 0.0;
                long long rb_sum = 0;
                long lag_worst = 0;
                for (const auto &s: data) {
                    tk.push_back(s.tick);
                    cms.push_back(s.compute_ms);
                    rb.push_back(s.rebuilt);
                    cand.push_back(s.candidates);
                    tout.push_back(s.timed_out);
                    lavg.push_back(s.lag_avg);
                    lmax.push_back(s.lag_max);
                    onp.push_back(s.on_path_frac);
                    plen.push_back(s.path_len_avg);
                    cms_sum += s.compute_ms;
                    cms_max = std::max(cms_max, s.compute_ms);
                    rb_sum += s.rebuilt;
                    lag_worst = std::max(lag_worst, s.lag_max);
                    onp_sum += s.on_path_frac;
                }
                const double inv = 1.0 / static_cast<double>(data.size());
                ojson tf;
                tf["cycles"] = static_cast<long long>(data.size());
                tf["compute_ms_max"] = cms_max;
                tf["compute_ms_avg"] = cms_sum * inv;
                tf["rebuilt_total"] = rb_sum;
                tf["lag_max"] = lag_worst;
                tf["on_path_frac_avg"] = onp_sum * inv;
                ojson series;
                series["tick"] = tk;
                series["compute_ms"] = cms;
                series["rebuilt"] = rb;
                series["candidates"] = cand;
                series["timed_out"] = tout;
                series["lag_avg"] = lavg;
                series["lag_max"] = lmax;
                series["on_path_frac"] = onp;
                series["path_len_avg"] = plen;
                tf["series"] = series;
                metrics["trafficFlow"] = tf;
            }
        }
#endif

        // === Loiter: агенты, залипшие в маленькой области надолго (пробки/
        // livelock/дедлок у bottleneck'ов — как agent 1833, топтавшийся в кармане
        // 3x4 ~2400 тиков). Для каждого агента считаем ЧИСЛО УНИКАЛЬНЫХ клеток
        // (позиция реконструируется из actualPaths, см. reconstruct_cells) в окне
        // LW тиков; окно "confined", если distinct <= LD; подряд идущие
        // confined-окна суммарно >= LME тиков = ЭПИЗОД loiter'а. mid-task (в это
        // время была невыполненная задача) = патология, в отличие от «припаркован
        // без задачи». HEADLINE: agent_ticks_frac — доля всех agent-тиков в
        // loiter'е (прокси congestion; коррелирует с throughput: здоровый флагман
        // ~10%, дедлок ~85%). series — число loiter-агентов по окнам (таймлайн для
        // scripts/metrics_viewer.html). Тюнинг без пересборки: LORR_LOITER_WINDOW,
        // LORR_LOITER_MOVE_FRAC (% от вместимости окна window/amc), LORR_LOITER_
        // MIN_EPISODE, LORR_LOITER_DISTINCT_FLOOR; LORR_LOITER_DISTINCT — явный
        // абсолютный override порога.
        {
            const auto env_pos_int = [](const char *name, int dflt) -> int {
                const char *raw = std::getenv(name);
                if (raw == nullptr || *raw == '\0') {
                    return dflt;
                }
                const int v = std::atoi(raw);
                return v > 0 ? v : dflt;
            };
            const int loiter_window = env_pos_int("LORR_LOITER_WINDOW", 300);
            const int loiter_min_episode = env_pos_int("LORR_LOITER_MIN_EPISODE", 600);
            int action_cost = 1;
            if (js.contains("agentMaxCounter")) {
                action_cost = std::max(1, js["agentMaxCounter"].get<int>());
            }
            // Порог confined-окна amc-НЕЗАВИСИМ: окно «confined», если агент
            // покрыл <= LORR_LOITER_MOVE_FRAC% от «вместимости» окна (window /
            // action_cost — макс. клеток при чистом F). Иначе на картах с большим
            // action_cost (медленное движение per-tick, напр. room amc=10)
            // фиксированный distinct-порог ложно метил бы едущих агентов. Явный
            // LORR_LOITER_DISTINCT (если задан >0) — абсолютный override.
            int loiter_distinct;
            {
                const char *distinct_abs = std::getenv("LORR_LOITER_DISTINCT");
                if (distinct_abs != nullptr && *distinct_abs != '\0'
                        && std::atoi(distinct_abs) > 0) {
                    loiter_distinct = std::atoi(distinct_abs);
                } else {
                    const int move_frac = env_pos_int("LORR_LOITER_MOVE_FRAC", 20);
                    const int distinct_floor = env_pos_int("LORR_LOITER_DISTINCT_FLOOR", 4);
                    const int capacity = std::max(1, loiter_window / action_cost);
                    loiter_distinct = std::max(distinct_floor, move_frac * capacity / 100);
                }
            }
            const int nbins = std::max(1, (makespan + loiter_window - 1) / loiter_window);
            const bool has_sched = js.contains("actualSchedule") && js["actualSchedule"].is_array()
                    && static_cast<int>(js["actualSchedule"].size()) == n;

            long long loiter_ticks = 0;
            long long loiter_episodes = 0, loiter_midtask = 0, loiter_max = 0;
            int worst_agent = -1;
            long long worst_agent_ticks = 0;
            // series: сколько агентов в КВАЛИФИЦИРОВАННОМ loiter-эпизоде в окне b
            // (таймлайн залипаний; loitering_midtask — из них с активной задачей).
            std::vector<long long> loiter_bin_count(static_cast<size_t>(nbins), 0);
            std::vector<long long> loiter_bin_midtask(static_cast<size_t>(nbins), 0);

            constexpr int kCellKeyMult = 1000000;  // уникальный ключ клетки row*M+col
            std::vector<char> confined(static_cast<size_t>(nbins));
            std::vector<long long> scratch;
            scratch.reserve(static_cast<size_t>(loiter_window));

            for (int a = 0; a < n; a++) {
                if (!apaths[a].is_string()) {
                    continue;
                }
                const std::vector<long long> pos =
                        reconstruct_cells(apaths[a].get<std::string>(), action_cost, makespan, kCellKeyMult);
                // distinct уникальных клеток в каждом окне; confined, если <= порога
                // (застрял/крутится в маленьком наборе клеток vs едет через много новых).
                for (int b = 0; b < nbins; b++) {
                    const int t0 = b * loiter_window;
                    const int t1 = std::min(makespan, t0 + loiter_window);
                    scratch.clear();
                    for (int t = t0; t < t1; t++) {
                        const long long cell = pos[static_cast<size_t>(t)];
                        if (cell >= 0) {
                            scratch.push_back(cell);
                        }
                    }
                    if (scratch.empty()) {
                        confined[static_cast<size_t>(b)] = 0;
                        continue;
                    }
                    std::sort(scratch.begin(), scratch.end());
                    const long long distinct = static_cast<long long>(
                            std::unique(scratch.begin(), scratch.end()) - scratch.begin());
                    confined[static_cast<size_t>(b)] = (distinct <= loiter_distinct) ? 1 : 0;
                }
                std::vector<std::pair<int, int>> sched;
                if (has_sched && js["actualSchedule"][a].is_string()) {
                    sched = parse_schedule(js["actualSchedule"][a].get<std::string>());
                }
                const auto midtask_in = [&](int t0, int t1) -> bool {
                    for (size_t k = 0; k < sched.size(); k++) {
                        if (sched[k].second < 0) {
                            continue;
                        }
                        const int s0 = sched[k].first;
                        const int s1 = (k + 1 < sched.size()) ? sched[k + 1].first : makespan;
                        if (!(s1 <= t0 || s0 >= t1)) {
                            return true;
                        }
                    }
                    return false;
                };
                long long agent_loiter = 0;
                int run_start = -1;
                for (int b = 0; b <= nbins; b++) {
                    if (b < nbins && confined[static_cast<size_t>(b)]) {
                        if (run_start < 0) {
                            run_start = b;
                        }
                    } else if (run_start >= 0) {
                        const int t0 = run_start * loiter_window;
                        int t1 = b * loiter_window;
                        if (t1 > makespan) {
                            t1 = makespan;
                        }
                        const int dur = t1 - t0;
                        if (dur >= loiter_min_episode) {
                            loiter_ticks += dur;
                            loiter_episodes++;
                            agent_loiter += dur;
                            if (dur > loiter_max) {
                                loiter_max = dur;
                            }
                            const bool mid = midtask_in(t0, t1);
                            if (mid) {
                                loiter_midtask++;
                            }
                            for (int bb = run_start; bb < b; bb++) {
                                loiter_bin_count[static_cast<size_t>(bb)]++;
                                if (mid) {
                                    loiter_bin_midtask[static_cast<size_t>(bb)]++;
                                }
                            }
                        }
                        run_start = -1;
                    }
                }
                if (agent_loiter > worst_agent_ticks) {
                    worst_agent_ticks = agent_loiter;
                    worst_agent = a;
                }
            }

            const long long total_agent_ticks = static_cast<long long>(n) * static_cast<long long>(makespan);
            ojson loiter;
            loiter["agent_ticks_frac"] = total_agent_ticks > 0
                    ? static_cast<double>(loiter_ticks) / static_cast<double>(total_agent_ticks)
                    : 0.0;
            loiter["episodes"] = loiter_episodes;
            loiter["midtask_episodes"] = loiter_midtask;
            loiter["max_episode_ticks"] = loiter_max;
            loiter["worst_agent"] = worst_agent;
            loiter["worst_agent_ticks"] = worst_agent_ticks;
            loiter["window"] = loiter_window;
            loiter["distinct_thr"] = loiter_distinct;
            loiter["action_cost"] = action_cost;
            loiter["min_episode"] = loiter_min_episode;
            // Таймлайн залипаний по окнам (как throughput.series): tick = конец
            // окна, loitering = число агентов в loiter-эпизоде, из них midtask.
            {
                ojson tick = ojson::array(), loitering = ojson::array(),
                      loitering_midtask = ojson::array();
                for (int b = 0; b < nbins; b++) {
                    tick.push_back(std::min(makespan, (b + 1) * loiter_window));
                    loitering.push_back(loiter_bin_count[static_cast<size_t>(b)]);
                    loitering_midtask.push_back(loiter_bin_midtask[static_cast<size_t>(b)]);
                }
                ojson series;
                series["tick"] = tick;
                series["loitering"] = loitering;
                series["loitering_midtask"] = loitering_midtask;
                loiter["series"] = series;
            }
            metrics["loiter"] = loiter;
        }

        // ── bee / oscillation («пчёлы»): агент ДВИЖЕТСЯ впустую — кружит туда-сюда,
        // в отличие от loiter (стояние/confined в микрозоне). Окно BW тиков;
        // окно «пчелиное», если агент за окно сделал >= BM cell-переходов (реально
        // ехал, не стоял), но net-смещение <= BE*moves (никуда не доехал) И distinct
        // <= BD*moves (топтал те же клетки — revisit, не длинный детур). net-смещение
        // = manhattan(клетка на входе в окно, клетка на выходе). Тот же reconstruct_
        // cells, что у loiter. HEADLINE agent_ticks_frac (доля agent-тиков в кружении,
        // сопоставимо с loiter); of_moving_frac (доля движущихся окон = холостых);
        // mean_progress_eff (net/moves, 1=прямо к цели). series — число пчёл по окнам
        // (таймлайн для metrics_viewer.html). Тюнинг env LORR_BEE_WINDOW/_MIN_MOVES/
        // _EFF_THR/_DISTINCT_THR/_MIN_EPISODE. Разбор — planner/epibtx/bee_fulfillc_research.md.
        {
            const auto env_pos_int = [](const char *name, int dflt) -> int {
                const char *raw = std::getenv(name);
                if (raw == nullptr || *raw == '\0') {
                    return dflt;
                }
                const int v = std::atoi(raw);
                return v > 0 ? v : dflt;
            };
            const auto env_pos_double = [](const char *name, double dflt) -> double {
                const char *raw = std::getenv(name);
                if (raw == nullptr || *raw == '\0') {
                    return dflt;
                }
                const double v = std::atof(raw);
                return v > 0.0 ? v : dflt;
            };
            const int bee_window = env_pos_int("LORR_BEE_WINDOW", 200);
            const int bee_min_moves = env_pos_int("LORR_BEE_MIN_MOVES", 4);
            const double bee_eff_thr = env_pos_double("LORR_BEE_EFF_THR", 0.34);
            const double bee_distinct_thr = env_pos_double("LORR_BEE_DISTINCT_THR", 0.75);
            const int bee_min_episode = env_pos_int("LORR_BEE_MIN_EPISODE", 1);  // окон подряд
            int bee_action_cost = 1;
            if (js.contains("agentMaxCounter")) {
                bee_action_cost = std::max(1, js["agentMaxCounter"].get<int>());
            }
            constexpr long long kCellKeyMult = 1000000;
            const int bee_nbins = std::max(1, (makespan + bee_window - 1) / bee_window);

            long long bee_ticks = 0;            // сумма пчелиных окон (тики)
            long long bee_moving_ticks = 0;     // сумма движущихся окон (moves >= min)
            double bee_eff_sum = 0.0;
            long long bee_eff_cnt = 0;
            long long bee_episodes = 0, bee_max_episode = 0;
            int bee_worst_agent = -1;
            long long bee_worst_ticks = 0;
            std::vector<long long> bee_bin_count(static_cast<size_t>(bee_nbins), 0);
            std::vector<long long> bee_scratch;
            bee_scratch.reserve(static_cast<size_t>(bee_window));

            for (int a = 0; a < n; a++) {
                if (!apaths[a].is_string()) {
                    continue;
                }
                const std::vector<long long> pos = reconstruct_cells(
                        apaths[a].get<std::string>(), bee_action_cost, makespan, kCellKeyMult);
                long long agent_bee = 0;
                int run_start = -1;  // окно начала подряд-серии пчелиных окон
                for (int b = 0; b <= bee_nbins; b++) {
                    bool is_bee = false;
                    if (b < bee_nbins) {
                        const int t0 = b * bee_window;
                        const int t1 = std::min(makespan, t0 + bee_window);
                        long long start_cell = -1, end_cell = -1, prev = -1, moves = 0;
                        bee_scratch.clear();
                        for (int t = t0; t < t1; t++) {
                            const long long cell = pos[static_cast<size_t>(t)];
                            if (cell < 0) {
                                continue;
                            }
                            if (start_cell < 0) {
                                start_cell = cell;
                            }
                            end_cell = cell;
                            bee_scratch.push_back(cell);
                            if (prev >= 0 && cell != prev) {
                                moves++;
                            }
                            prev = cell;
                        }
                        if (moves >= bee_min_moves && start_cell >= 0) {
                            bee_moving_ticks += (t1 - t0);
                            const long long net_disp =
                                    std::llabs(end_cell / kCellKeyMult - start_cell / kCellKeyMult)
                                    + std::llabs(end_cell % kCellKeyMult - start_cell % kCellKeyMult);
                            const double eff =
                                    static_cast<double>(net_disp) / static_cast<double>(moves);
                            bee_eff_sum += std::min(1.0, eff);
                            bee_eff_cnt++;
                            std::sort(bee_scratch.begin(), bee_scratch.end());
                            const long long distinct = static_cast<long long>(
                                    std::unique(bee_scratch.begin(), bee_scratch.end())
                                    - bee_scratch.begin());
                            if (eff <= bee_eff_thr
                                    && static_cast<double>(distinct)
                                            <= bee_distinct_thr * static_cast<double>(moves)) {
                                is_bee = true;
                                bee_bin_count[static_cast<size_t>(b)]++;
                            }
                        }
                    }
                    // Эпизод = >= bee_min_episode подряд пчелиных окон.
                    if (is_bee) {
                        if (run_start < 0) {
                            run_start = b;
                        }
                    } else if (run_start >= 0) {
                        const int run_len = b - run_start;
                        if (run_len >= bee_min_episode) {
                            const int t0 = run_start * bee_window;
                            const int t1 = std::min(makespan, b * bee_window);
                            const long long dur = t1 - t0;
                            bee_ticks += dur;
                            bee_episodes++;
                            agent_bee += dur;
                            if (dur > bee_max_episode) {
                                bee_max_episode = dur;
                            }
                        }
                        run_start = -1;
                    }
                }
                if (agent_bee > bee_worst_ticks) {
                    bee_worst_ticks = agent_bee;
                    bee_worst_agent = a;
                }
            }

            const long long bee_total_agent_ticks =
                    static_cast<long long>(n) * static_cast<long long>(makespan);
            ojson bee;
            bee["agent_ticks_frac"] = bee_total_agent_ticks > 0
                    ? static_cast<double>(bee_ticks) / static_cast<double>(bee_total_agent_ticks)
                    : 0.0;
            bee["of_moving_frac"] = bee_moving_ticks > 0
                    ? static_cast<double>(bee_ticks) / static_cast<double>(bee_moving_ticks)
                    : 0.0;
            bee["mean_progress_eff"] = bee_eff_cnt > 0
                    ? bee_eff_sum / static_cast<double>(bee_eff_cnt)
                    : 0.0;
            bee["episodes"] = bee_episodes;
            bee["worst_agent"] = bee_worst_agent;
            bee["worst_agent_ticks"] = bee_worst_ticks;
            bee["max_episode_ticks"] = bee_max_episode;
            bee["window"] = bee_window;
            {
                ojson tick = ojson::array(), beeing = ojson::array();
                for (int b = 0; b < bee_nbins; b++) {
                    tick.push_back(std::min(makespan, (b + 1) * bee_window));
                    beeing.push_back(bee_bin_count[static_cast<size_t>(b)]);
                }
                ojson series;
                series["tick"] = tick;
                series["beeing"] = beeing;
                bee["series"] = series;
            }
            metrics["bee"] = bee;
        }

        js["metrics"] = metrics;

        write_back();

        const auto t_end = std::chrono::steady_clock::now();
        const long ms = std::chrono::duration_cast<std::chrono::milliseconds>(t_end - t_start).count();
        std::fprintf(stderr, "[motion_metrics] n=%d makespan=%d planner=%d computed+written in %ld ms\n",
                n, makespan, has_planner ? 1 : 0, ms);
    } catch (...) {
        // Диагностика не должна валить прогон.
    }
#endif
}

} // namespace straple
