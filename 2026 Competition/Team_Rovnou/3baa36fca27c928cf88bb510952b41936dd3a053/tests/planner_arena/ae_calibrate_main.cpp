// AE-0 R-2 oracle-calibration driver (docs/ANNEAL_EXEC_PLAN.md §2 AE-0,
// §1.3 R-2): replays REAL executed windows -- fleet-wide, so agents interact
// through the same conflict resolution the real run experienced -- through
// ae_calibrate.h's forward multi-tick model, and checks whether the replayed
// score tracks the real run's actual window completions. This IS the gate,
// not a test: per the plan doc's kill condition, AE-1 is not built unless
// corr >= 0.40 (both maze and random, per term).
//
//   ae_calibrate_main <trace.jsonl> <map.map> <max_counter> <window_ticks>
//                     [lambda=0.1] [skip_ticks=0]
//
// <trace.jsonl>: a LORR_TRACE_OUT capture with the exec layer enabled for
// every agent over a contiguous tick range (LORR_TRACE_AGENTS=all,
// LORR_TRACE_TICKS covering the whole window set) -- contiguous per-agent
// coverage is required by reconstruct_committed_steps (no dropped ticks).
// skip_ticks drops the warmup transient (the completion ramp of the first
// ~100-150 ticks is a shared trend that would inflate any correlation).
//
// Replay fidelity measures (each was a measured infidelity in the first
// pass): per-tick recorded waits are coalesced to whole committed W ops
// (coalesce_wait_steps -- the arena charges a committed W max_counter
// ticks); an action already in flight at the window start is replayed as
// the agent's first op (its next recorded decision was made from that
// action's destination, so skipping it would desynchronize the trajectory
// spatially -- cost: <max_counter ticks of timing error); agents with no
// in-window committed ops still occupy their cells, so they are included as
// one-op {W} idlers with no task rather than dropped (a dropped agent's cell
// would be spuriously free for everyone else).
//
// dev-only; not part of the submission binary.
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "ae_calibrate.h"

using ae::TickRecord;

// Extract the integer value of "key":N from a JSONL line (fixed trace
// format; mirrors tools/replayer/replay_main.cpp's jint).
static bool jint(const std::string& s, const char* key, int& out) {
    const std::string k = std::string("\"") + key + "\":";
    const auto p = s.find(k);
    if (p == std::string::npos) return false;
    out = std::atoi(s.c_str() + p + k.size());
    return true;
}

static void report(const char* name, const std::vector<double>& series,
                   const std::vector<double>& actual) {
    std::printf("[CALIBRATE] %-18s pearson=%7.4f  spearman=%7.4f\n", name,
                ae::pearson_corr(series, actual),
                ae::spearman_corr(series, actual));
}

int main(int argc, char** argv) {
    if (argc < 5) {
        std::fprintf(stderr,
            "usage: ae_calibrate_main <trace.jsonl> <map.map> <max_counter> "
            "<window_ticks> [lambda=0.1] [skip_ticks=0]\n");
        return 2;
    }
    const std::string trace_path = argv[1];
    const std::string map_path = argv[2];
    const int max_counter = std::atoi(argv[3]);
    const int window_ticks = std::atoi(argv[4]);
    const double lambda = argc >= 6 ? std::atof(argv[5]) : 0.1;
    const int skip_ticks = argc >= 7 ? std::atoi(argv[6]) : 0;
    // Delay counterfactual (room TPG x delay experiment): replay each window
    // a second time under a matched delay DISTRIBUTION (arena bernoulli x
    // uniform; statistical, not the recorded realization) averaged over
    // `delay_reps` seeds. The arena has no TPG, so:
    //   Delta1 = replay(no delay) - replay(delay)   = pure delay+conflict
    //   Delta2 = replay(delay)    - actual          = TPG amplification + rest
    const double delay_p = argc >= 8 ? std::atof(argv[7]) : 0.0;
    const int delay_lo = argc >= 9 ? std::atoi(argv[8]) : 1;
    const int delay_hi = argc >= 10 ? std::atoi(argv[9]) : 1;
    const int delay_reps = argc >= 11 ? std::atoi(argv[10]) : 3;

    const arena::Grid grid = ae::load_movingai_map_file(map_path);
    const int cols = grid.cols;
    if (grid.rows <= 0 || grid.cols <= 0) {
        std::fprintf(stderr, "failed to load map %s\n", map_path.c_str());
        return 2;
    }

    std::ifstream in(trace_path);
    if (!in) {
        std::fprintf(stderr, "cannot open %s\n", trace_path.c_str());
        return 2;
    }
    std::map<int, std::vector<TickRecord>> per_agent;
    std::string line;
    while (std::getline(in, line)) {
        if (line.find("\"layer\":\"exec\"") == std::string::npos) continue;
        int tick, agent, x, y, ori, counter, goal;
        if (jint(line, "tick", tick) && jint(line, "agent", agent) &&
            jint(line, "x", x) && jint(line, "y", y) &&
            jint(line, "ori", ori) && jint(line, "counter", counter) &&
            jint(line, "goal", goal)) {
            TickRecord r;
            r.tick = tick;
            r.loc = y * cols + x;
            r.ori = ori;
            r.counter = counter;
            r.goal = goal;
            per_agent[agent].push_back(r);
        }
    }
    if (per_agent.empty()) {
        std::fprintf(stderr, "no exec-layer records found in %s\n", trace_path.c_str());
        return 2;
    }
    for (auto& kv : per_agent) {
        std::sort(kv.second.begin(), kv.second.end(),
                  [](const TickRecord& a, const TickRecord& b) { return a.tick < b.tick; });
    }

    int t_lo = per_agent.begin()->second.front().tick;
    int t_hi = t_lo;
    std::map<int, std::vector<int>> events_by_agent;
    std::map<int, std::vector<ae::CommittedStep>> steps_by_agent;
    for (auto& kv : per_agent) {
        t_lo = std::min(t_lo, kv.second.front().tick);
        t_hi = std::max(t_hi, kv.second.back().tick);
        events_by_agent[kv.first] = ae::completion_ticks(kv.second);
        steps_by_agent[kv.first] = ae::coalesce_wait_steps(
            ae::reconstruct_committed_steps(kv.second), max_counter);
    }

    std::vector<double> e_lambda0, pot_bfs, pot_rot, comb_bfs, comb_rot, actual;
    std::vector<double> replay_delay;

    for (int lo = t_lo + skip_ticks; lo + window_ticks <= t_hi; lo += window_ticks) {
        const int hi = lo + window_ticks;
        std::vector<arena::AgentState> starts;
        std::vector<std::vector<arena::Action>> committed;
        std::vector<int> goals;
        int real_done = 0;

        for (auto& kv : per_agent) {
            const std::vector<TickRecord>& ticks = kv.second;
            const auto it = std::lower_bound(
                ticks.begin(), ticks.end(), lo,
                [](const TickRecord& r, int t) { return r.tick < t; });
            if (it == ticks.end() || it->tick != lo) continue;

            std::vector<arena::Action> acts;
            for (const auto& s : steps_by_agent[kv.first]) {
                const bool in_window = s.tick_start >= lo && s.tick_start < hi;
                // A non-W action mid-flight at the window start: replay it
                // first (see file header). W spans never carry in-flight
                // state (recorded idle ticks have counter == 0).
                const bool in_flight = s.action != arena::Action::W &&
                                       s.tick_start < lo && s.tick_end > lo;
                if (in_window || in_flight) acts.push_back(s.action);
            }

            arena::AgentState st;
            st.loc = it->loc;
            st.ori = it->ori;
            if (it->goal >= 0 && !acts.empty()) {
                starts.push_back(st);
                committed.push_back(acts);
                goals.push_back(it->goal);
                real_done += ae::count_in_window(events_by_agent[kv.first], lo, hi - 1);
            } else {
                // Taskless or op-less this window: still a physical blocker.
                starts.push_back(st);
                committed.push_back({arena::Action::W});
                goals.push_back(-1);
            }
        }
        if (starts.empty()) continue;

        const arena::RunTrace tr = ae::replay_candidate(
            grid, starts, committed, goals, max_counter, window_ticks,
            static_cast<std::uint64_t>(lo));
        const double p_bfs = ae::window_potential(grid, starts, tr.final_states, goals);
        const double p_rot = ae::window_potential_rot(grid, starts, tr.final_states, goals);

        e_lambda0.push_back(ae::replay_score(tr, 0.0, 0.0));
        pot_bfs.push_back(p_bfs);
        pot_rot.push_back(p_rot);
        comb_bfs.push_back(ae::replay_score(tr, p_bfs, lambda));
        comb_rot.push_back(ae::replay_score(tr, p_rot, lambda));
        actual.push_back(static_cast<double>(real_done));

        if (delay_p > 0.0) {
            long long total = 0;
            for (int rep = 0; rep < delay_reps; ++rep) {
                const arena::RunTrace td = ae::replay_candidate(
                    grid, starts, committed, goals, max_counter, window_ticks,
                    static_cast<std::uint64_t>(lo) * 131 + rep + 1,
                    delay_p, delay_lo, delay_hi);
                total += td.errands_done;
            }
            replay_delay.push_back(static_cast<double>(total) / delay_reps);
        }
    }

    double sum_a = 0.0, sum_r = 0.0, mae = 0.0;
    for (std::size_t i = 0; i < actual.size(); ++i) {
        sum_a += actual[i];
        sum_r += e_lambda0[i];
        mae += std::abs(e_lambda0[i] - actual[i]);
    }
    const double n = actual.empty() ? 1.0 : static_cast<double>(actual.size());

    std::printf("[CALIBRATE] windows=%zu window_ticks=%d max_counter=%d "
                "lambda=%.3g skip=%d\n",
                actual.size(), window_ticks, max_counter, lambda, skip_ticks);
    std::printf("[CALIBRATE] mean(actual)=%.2f mean(replay)=%.2f "
                "MAE(completions)=%.2f\n",
                sum_a / n, sum_r / n, mae / n);
    report("completions_only", e_lambda0, actual);
    report("potential_bfs", pot_bfs, actual);
    report("potential_rot", pot_rot, actual);
    report("combined_bfs", comb_bfs, actual);
    report("combined_rot", comb_rot, actual);

    // Lead-lag: the potential term's DESIGN role is pricing NEXT-window value
    // (the Bellman endpoint term -- what survives the window boundary), not
    // predicting the current window's completions. Judge it against its own
    // target: corr(term in window i, actual completions in window i+1).
    // completions_only->next is printed as the autocorrelation baseline a
    // useful endpoint term must beat.
    if (actual.size() >= 3) {
        const std::vector<double> next(actual.begin() + 1, actual.end());
        auto head = [&](const std::vector<double>& v) {
            return std::vector<double>(v.begin(), v.end() - 1);
        };
        std::printf("[CALIBRATE] -- lead-lag (term@i vs actual@i+1) --\n");
        report("compl->next", head(e_lambda0), next);
        report("pot_bfs->next", head(pot_bfs), next);
        report("pot_rot->next", head(pot_rot), next);
    }

    if (delay_p > 0.0 && !replay_delay.empty()) {
        double mae_d = 0.0;
        for (std::size_t i = 0; i < actual.size(); ++i)
            mae_d += std::abs(replay_delay[i] - actual[i]);
        std::printf("[CALIBRATE] -- delay counterfactual: p=%g dur=[%d,%d] "
                    "reps=%d --\n", delay_p, delay_lo, delay_hi, delay_reps);
        report("replay_delay", replay_delay, actual);
        std::printf("[CALIBRATE] MAE(replay_delay)=%.2f\n", mae_d / n);
        // Time thirds: does the TPG residual (Delta2) GROW over the run the
        // way the room gridlock ratchet does?
        const std::size_t third = actual.size() / 3;
        auto mean_of = [&](const std::vector<double>& v, std::size_t a,
                           std::size_t b) {
            double s = 0.0;
            for (std::size_t i = a; i < b; ++i) s += v[i];
            return b > a ? s / static_cast<double>(b - a) : 0.0;
        };
        std::printf("[CALIBRATE] third      actual  nodelay  delayed  "
                    "D1(nod-del)  D2(del-act)\n");
        const char* names[3] = {"early", "mid", "late"};
        for (int t3 = 0; t3 < 3; ++t3) {
            const std::size_t a = t3 * third;
            const std::size_t b = (t3 == 2) ? actual.size() : (t3 + 1) * third;
            const double ma = mean_of(actual, a, b);
            const double mn = mean_of(e_lambda0, a, b);
            const double md = mean_of(replay_delay, a, b);
            std::printf("[CALIBRATE] %-9s %7.2f  %7.2f  %7.2f  %10.2f  %10.2f\n",
                        names[t3], ma, mn, md, mn - md, md - ma);
        }
    }
    return 0;
}
