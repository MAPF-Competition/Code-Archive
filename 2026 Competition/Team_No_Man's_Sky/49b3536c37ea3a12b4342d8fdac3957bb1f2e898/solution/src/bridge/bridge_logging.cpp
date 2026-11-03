#include <bridge/shared_env_bridge.hpp>
#include <bridge/shared_env_bridge_internal.hpp>

#include "ActionModel.h"
#include "const.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include "Tasks.h"
#include <environment/action_model.hpp>
#include <utils/config.hpp>
#include <utils/debug_log.hpp>
#include <utils/log.hpp>

#include <environment/environment.hpp>
#include <environment/graph.hpp>
#include <environment/graph_guidance.hpp>
#include <environment/guidance_map.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/action_model.hpp>
#include <environment/position.hpp>
#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <utils/assert.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

namespace straple::bridge::detail {

namespace {

[[nodiscard]] bool forward_neighbor_linear(int loc, int ori, int rows, int cols, int &out_next) {
    if (rows <= 0 || cols <= 0 || loc < 0 || loc >= rows * cols) {
        return false;
    }
    const int r = loc / cols;
    const int c = loc % cols;
    if (ori == 0) {
        if (c + 1 >= cols) {
            return false;
        }
        out_next = loc + 1;
        return true;
    }
    if (ori == 1) {
        if (r + 1 >= rows) {
            return false;
        }
        out_next = loc + cols;
        return true;
    }
    if (ori == 2) {
        if (c - 1 < 0) {
            return false;
        }
        out_next = loc - 1;
        return true;
    }
    if (ori == 3) {
        if (r - 1 < 0) {
            return false;
        }
        out_next = loc - cols;
        return true;
    }
    return false;
}

[[nodiscard]] const char *action_name(Action a) {
    if (a == FW) {
        return "FW";
    }
    if (a == CR) {
        return "CR";
    }
    if (a == CCR) {
        return "CCR";
    }
    if (a == W) {
        return "W";
    }
    return "NA";
}

[[nodiscard]] std::unordered_set<int> parse_agent_id_list_env(const char *name) {
    std::unordered_set<int> out;
    const char *p = std::getenv(name);
    if (p == nullptr) {
        return out;
    }
    std::string s(p);
    size_t i = 0;
    while (i < s.size()) {
        while (i < s.size() && (s[i] == ' ' || s[i] == ',')) {
            i++;
        }
        size_t j = i;
        while (j < s.size() && s[j] >= '0' && s[j] <= '9') {
            j++;
        }
        if (j > i) {
            out.insert(std::stoi(s.substr(i, j - i)));
        }
        i = j;
    }
    return out;
}

struct WaitReplacementStats {
    uint64_t total = 0;
    uint64_t from_fw = 0;
    uint64_t from_cr = 0;
    uint64_t from_ccr = 0;
};

WaitReplacementStats g_wait_repl_stats;

[[nodiscard]] bool wait_repl_stats_enabled() {
    // Magic static: env читается один раз, thread-safe (раньше ручной
    // static bool inited + static enabled → data race на первом вызове).
    static const bool enabled = env_flag("LORR_STRAPLE_WAIT_REPLACE_STATS");
    return enabled;
}

} // namespace

void log_curr_vs_system_if_debug(const SharedEnvironment *env) {
    if (!env_flag("LORR_STRAPLE_DEBUG_STATE") || env == nullptr) {
        return;
    }
    const int n = env->num_of_agents;
    if (n <= 0) {
        return;
    }
    std::vector<::State> snap_c;
    std::vector<::State> snap_s;
    snap_c.assign(env->curr_states.begin(),
                  env->curr_states.begin() + static_cast<size_t>(std::min(n, static_cast<int>(env->curr_states.size()))));
    snap_s.assign(env->system_states.begin(),
                  env->system_states.begin() + static_cast<size_t>(std::min(n, static_cast<int>(env->system_states.size()))));
    if (static_cast<int>(snap_c.size()) < n || static_cast<int>(snap_s.size()) < n) {
        DEBUG_LOG("[straple_debug] short curr/system snapshot; skip detailed compare");
        return;
    }
    int mismatches = 0;
    for (int i = 0; i < n; i++) {
        const size_t ui = static_cast<size_t>(i);
        const ::State &c = snap_c[ui];
        const ::State &s = snap_s[ui];
        if (c == s) {
            continue;
        }
        mismatches++;
        DEBUG_LOG("[straple_debug] agent ", i, " curr!=system | curr={", c, ",mp=", action_to_char(lorr_state_to_move_phase(c)),
                  "} | sys={", s, ",mp=", action_to_char(lorr_state_to_move_phase(s)), "}");
    }
    if (mismatches > 0) {
        DEBUG_LOG("[straple_debug] mismatch count this planning call: ", mismatches, " / ", n,
                  " (curr=predict_states vs system=actual sim; large mismatch may indicate async/stale env)");
    }
}

static void log_fw_geo_line(const SharedEnvironment *env, int plan_idx, int agent_id, const ::State &st,
        const std::vector<::Action> *per_agent_action) {
    const int rows = env->rows;
    const int cols = env->cols;
    const size_t msz = env->map.size();
    const size_t ui = static_cast<size_t>(agent_id);
    if (per_agent_action != nullptr) {
        if (ui >= per_agent_action->size() || (*per_agent_action)[ui] != FW) {
            int ac = -1;
            const char *an = "?";
            if (ui < per_agent_action->size()) {
                ac = static_cast<int>((*per_agent_action)[ui]);
                an = action_name((*per_agent_action)[ui]);
            }
            LOG(BRIDGE, DEBUG, "[straple_bridge_geo] plan=", plan_idx, " agent=", agent_id, " planner_action=", an,
                "(", ac, ") phy_snapshot_state=", st);
            return;
        }
    }
    if (st.location < 0 || st.orientation < 0 || st.orientation > 3) {
        LOG(BRIDGE, DEBUG, "[straple_bridge_geo] plan=", plan_idx, " agent=", agent_id, " FW with bad state: ", st);
        return;
    }
    const int loc = st.location;
    const int ori = st.orientation;
    const int r = loc / cols;
    const int c = loc % cols;
    const bool cur_in = (loc >= 0 && loc < rows * cols);
    const bool cur_free = cur_in && static_cast<size_t>(loc) < msz && env->map[static_cast<size_t>(loc)] == 0;
    int next_l = -1;
    const bool has_nb = forward_neighbor_linear(loc, ori, rows, cols, next_l);
    bool next_free = false;
    if (has_nb && next_l >= 0 && static_cast<size_t>(next_l) < msz) {
        next_free = (env->map[static_cast<size_t>(next_l)] == 0);
    }
    int sr = r;
    int sc = c;
    if (ori == 0) {
        sc++;
    } else if (ori == 1) {
        sr++;
    } else if (ori == 2) {
        sc--;
    } else if (ori == 3) {
        sr--;
    }
    const int straple_next_linear = sr * cols + sc;
    const bool straple_in_grid = (sr >= 0 && sr < rows && sc >= 0 && sc < cols);
    std::ostringstream oss;
    oss << "[straple_bridge_geo] plan=" << plan_idx << " agent=" << agent_id << " FW"
        << " lorr_loc=" << loc << " cell(r,c)=(" << r << "," << c << ")"
        << " ori=" << ori << "(E=0,S=1,W=2,N=3)"
        << " lorr_has_fwd_cell=" << (has_nb ? 1 : 0);
    if (has_nb) {
        oss << " next_linear=" << next_l << " next(r,c)=(" << (next_l / cols) << "," << (next_l % cols) << ")";
    }
    oss << " cur_free=" << (cur_free ? 1 : 0) << " next_free=" << (next_free ? 1 : 0)
        << " straple_fwd_cell(r,c)=(" << sr << "," << sc << ") straple_in_grid=" << (straple_in_grid ? 1 : 0);
    if (straple_in_grid) {
        oss << " straple_next_linear=" << straple_next_linear;
    }
    if (has_nb && straple_in_grid && straple_next_linear != next_l) {
        oss << " ***MISMATCH_LORR_VS_STRAPLE_NEXT***";
    }
    if (has_nb && !next_free) {
        oss << " ***FW_INTO_OBSTACLE_OR_BLOCKED***";
    }
    if (!has_nb) {
        oss << " ***FW_OFF_MAP***";
    }
    oss << " state_full=" << st;
    LOG(BRIDGE, DEBUG, oss.str());
}

void log_geo_snapshot(const SharedEnvironment *env, const std::vector<::State> &roll,
        const std::vector<::Action> &lo_actions, int plan_idx) {
    if (!env_flag("LORR_STRAPLE_BRIDGE_GEO_LOG") || env == nullptr) {
        return;
    }
    const int rows = env->rows;
    const int cols = env->cols;
    const int n = env->num_of_agents;
    const std::unordered_set<int> extra = parse_agent_id_list_env("LORR_STRAPLE_BRIDGE_GEO_AGENTS");
    LOG(BRIDGE, DEBUG, "[straple_bridge_geo] plan=", plan_idx, " system_timestep=", env->system_timestep,
        " curr_timestep=", env->curr_timestep, " rows=", rows, " cols=", cols);

    for (int ag : extra) {
        if (ag < 0 || ag >= n) {
            continue;
        }
        const size_t ui = static_cast<size_t>(ag);
        if (ui >= roll.size()) {
            continue;
        }
        LOG(BRIDGE, DEBUG, "[straple_bridge_geo] plan=", plan_idx, " extra_agent_watch id=", ag);
        log_fw_geo_line(env, plan_idx, ag, roll[ui], &lo_actions);
    }

    int lines = 0;
    constexpr int k_max_lines = 48;
    for (int i = 0; i < n && lines < k_max_lines; i++) {
        const size_t ui = static_cast<size_t>(i);
        if (ui >= roll.size() || ui >= lo_actions.size()) {
            continue;
        }
        if (lo_actions[ui] != FW) {
            continue;
        }
        log_fw_geo_line(env, plan_idx, i, roll[ui], &lo_actions);
        lines++;
    }
    if (lines > 0 || !extra.empty()) {
        LOG(BRIDGE, DEBUG, "[straple_bridge_geo] plan=", plan_idx, " summary: printed ", lines,
            " FW rows (cap=", k_max_lines, "); LoRR map 0=free 1=obstacle, orientation per States.h");
    }
}

void log_wait_replacements_if_enabled(const std::vector<::Action> &requested_actions, const std::vector<::Action> &resolved_actions,
        ActionModelWithRotate &model, int tick, int bridge_plan_idx) {
    if (!wait_repl_stats_enabled()) {
        return;
    }

    const std::vector<char> wait_agents = model.get_wait_agents();
    const size_t n = std::min(wait_agents.size(), std::min(requested_actions.size(), resolved_actions.size()));

    uint64_t delta_total = 0;
    uint64_t delta_fw = 0;
    uint64_t delta_cr = 0;
    uint64_t delta_ccr = 0;

    for (size_t i = 0; i < n; i++) {
        if (!wait_agents[i]) {
            continue;
        }
        if (requested_actions[i] == W || resolved_actions[i] != W) {
            continue;
        }
        delta_total++;
        if (requested_actions[i] == FW) {
            delta_fw++;
        } else if (requested_actions[i] == CR) {
            delta_cr++;
        } else if (requested_actions[i] == CCR) {
            delta_ccr++;
        }
    }

    g_wait_repl_stats.total += delta_total;
    g_wait_repl_stats.from_fw += delta_fw;
    g_wait_repl_stats.from_cr += delta_cr;
    g_wait_repl_stats.from_ccr += delta_ccr;

    DEBUG_LOG("[straple_wait_stats] plan_idx=", bridge_plan_idx, " tick=", tick,
              " delta_total=", delta_total,
              " delta_F=", delta_fw,
              " delta_R=", delta_cr,
              " delta_C=", delta_ccr,
              " cum_total=", g_wait_repl_stats.total,
              " cum_F=", g_wait_repl_stats.from_fw,
              " cum_R=", g_wait_repl_stats.from_cr,
              " cum_C=", g_wait_repl_stats.from_ccr);
}

} // namespace straple::bridge::detail
