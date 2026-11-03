// ============================================================================
// arena_main.cpp -- CLI harness for the Track D planner micro-benchmark arena.
//
// Usage:
//   arena <suite> [--seeds N] [--budget_us X] [--planners a,b,c]
//     suite      selftest  kinematics self-test only (hand-traceable asserts)
//                calib     calibration gates only (arena invalid unless green)
//                smoke     selftest + gates + tournament (default 2 seeds)
//                full      selftest + gates + tournament (default 8 seeds)
//     --planners comma list from {pibt1, beam, epibt, epibt_noio}
//
// Tournament matrix: instance_matrix() maps x {nd, hd(p=0.02, dur 15-60)} x
// max_counter {1, 4}, paired seeds (identical delay/task/start streams per
// seed across planners). Episode = 3 planner steps (EPIBT's natural op
// length), commit_len = 4 = ceil(episode_ticks / max_counter) + 1 (the
// contract's suggested default), run length 402 planner steps.
//
// House rules: C++17, stdlib only, deterministic (all entropy from explicit
// seeds through arena_types.h split_seed), English comments.
// ============================================================================

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "arena_grid.h"
#include "arena_maps.h"
#include "arena_metrics.h"
#include "arena_sim.h"
#include "arena_types.h"
#include "planners/beam.h"
#include "planners/epibt.h"
#include "planners/pibt1.h"
#include "planners/wlacam.h"

// Never compiled out (unlike assert): selftest/gates must fire under -O2.
#define ARENA_CHECK(cond, msg)                                              \
    do {                                                                    \
        if (!(cond)) {                                                      \
            std::printf("CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__,  \
                        (msg));                                             \
            std::exit(1);                                                   \
        }                                                                   \
    } while (0)

namespace {

using arena::Action;
using arena::AgentState;
using arena::Grid;
using arena::Metrics;
using arena::Planner;
using arena::RunTrace;
using arena::SimConfig;
using arena::Task;

// ----------------------------------------------------------------------------
// Planner factory
// ----------------------------------------------------------------------------
const std::vector<std::string>& all_planner_keys() {
    static const std::vector<std::string> keys = {"pibt1", "beam", "epibt",
                                                  "epibt_noio", "wlacam"};
    return keys;
}

std::unique_ptr<Planner> make_planner(const std::string& key) {
    if (key == "pibt1") return std::make_unique<arena::Pibt1Planner>();
    if (key == "beam") return std::make_unique<arena::BeamPlanner>();
    if (key == "epibt") return std::make_unique<arena::EPIBT3>();
    if (key == "epibt_noio") return std::make_unique<arena::EPIBT3NoIO>();
    if (key == "wlacam") return std::make_unique<arena::WLaCAMPlanner>();
    return nullptr;
}

// ----------------------------------------------------------------------------
// Selftest scaffolding: scripted planner + fixed-goal task source
// ----------------------------------------------------------------------------
struct ScriptedPlanner final : Planner {
    std::vector<std::vector<Action>> rows;
    const char* name() const override { return "scripted"; }
    arena::PlannerOutput plan(const arena::PlannerInput&) override {
        arena::PlannerOutput o;
        o.ops = rows;
        return o;
    }
};

// Every task is the single fixed errand cell (kept off the agents' paths so
// goal stays active; goals only matter for metrics accounting here).
struct FixedTaskSource {
    int cell = 0;
    int next_id = 0;
    Task next_task(int) {
        Task t;
        t.task_id = next_id++;
        t.errands = {cell};
        t.next_idx = 0;
        return t;
    }
};

AgentState mk_agent(int loc, int ori) {
    AgentState s;
    s.loc = loc;
    s.ori = ori;
    return s;
}

RunTrace run_scripted(const Grid& g, std::vector<AgentState> st,
                      const std::vector<std::vector<Action>>& rows, int M,
                      std::int64_t total_ticks, double delay_p, int dur,
                      std::uint64_t seed, int goal_cell) {
    SimConfig cfg;
    cfg.max_counter = M;
    cfg.delay_p = delay_p;
    cfg.delay_dur_lo = dur;
    cfg.delay_dur_hi = dur;
    cfg.episode_ticks = 64;  // > total_ticks of every scenario: plan() at t=0 only
    std::size_t maxlen = 1;
    for (const auto& r : rows) maxlen = std::max(maxlen, r.size());
    cfg.commit_len = static_cast<int>(maxlen);
    cfg.budget_us = 1000000000;  // effectively unbudgeted
    cfg.seed = seed;
    cfg.total_ticks = total_ticks;
    ScriptedPlanner pl;
    pl.rows = rows;
    FixedTaskSource ts;
    ts.cell = goal_cell;
    return arena::run_sim(g, cfg, std::move(st), ts, pl);
}

// Find a master seed whose stream-0 delay draws give (mirrors the sim's exact
// per-tick decrement-then-draw pipeline; duration lo==hi consumes NO draw):
//   * agent 0: first delay event exactly at tick t_hit (duration dur),
//              and no further event up to `horizon`;
//   * all other agents: never delayed before `horizon`.
std::uint64_t find_delay_seed(int n, double p, int dur, int t_hit, int horizon) {
    for (std::uint64_t s = 1; s < 200000; ++s) {
        std::mt19937 rng(static_cast<std::uint32_t>(arena::split_seed(s, 0)));
        std::vector<int> rem(static_cast<std::size_t>(n), 0);
        bool ok = true, hit_seen = false;
        for (int tick = 0; tick < horizon && ok; ++tick) {
            for (int i = 0; i < n; ++i) {
                if (rem[static_cast<std::size_t>(i)] > 0) --rem[static_cast<std::size_t>(i)];
            }
            for (int i = 0; i < n && ok; ++i) {
                if (rem[static_cast<std::size_t>(i)] != 0) continue;
                if (!arena::delay_event_draw(rng, p)) continue;
                rem[static_cast<std::size_t>(i)] = dur;
                if (i == 0 && tick == t_hit && !hit_seen) hit_seen = true;
                else ok = false;
            }
        }
        if (ok && hit_seen) return s;
    }
    ARENA_CHECK(false, "find_delay_seed: no qualifying seed in 200000");
    return 0;
}

// ----------------------------------------------------------------------------
// SELFTEST -- 3 hand-traceable kinematics scenarios (M = 4 throughout)
// ----------------------------------------------------------------------------
void selftest_rotation_cost() {
    // One agent, scripted {CR}. A committed rotation must consume exactly
    // max_counter ticks: ori unchanged with counter==3 after 3 ticks, effect
    // landing (ori 0 -> 1, counter 0, op popped) on tick 4.
    const Grid g = arena::parse_grid("..\n");
    const std::vector<std::vector<Action>> rows = {{arena::CR}};
    RunTrace t3 = run_scripted(g, {mk_agent(0, 0)}, rows, 4, 3, 0.0, 1, 1, 1);
    ARENA_CHECK(t3.final_states[0].counter == 3, "CR mid-op: counter must be 3");
    ARENA_CHECK(t3.final_states[0].ori == 0, "CR mid-op: ori must be unchanged");
    ARENA_CHECK(t3.final_states[0].current_action == arena::CR,
                "CR mid-op: current_action must be CR");
    RunTrace t4 = run_scripted(g, {mk_agent(0, 0)}, rows, 4, 4, 0.0, 1, 1, 1);
    ARENA_CHECK(t4.final_states[0].ori == 1, "CR done: ori must be 1 (E->S)");
    ARENA_CHECK(t4.final_states[0].counter == 0 &&
                    t4.final_states[0].current_action == arena::NA,
                "CR done: counter reset, action NA");
    ARENA_CHECK(t4.rot_done == 1, "CR done: exactly one completed rotation");
    std::printf("  selftest 1 (rotation costs max_counter ticks)  OK\n");
}

void selftest_delay_freeze_and_block() {
    // 1x6 strip. Agent 0 at cell 1, agent 1 at cell 0, both facing E with one
    // scripted FW. Searched seed: agent 0 hit by a 5-tick delay exactly at
    // tick 2 (mid-FW, counter 2), agent 1 never delayed in the window.
    // Trace (M = 4): counters lockstep 1,2 on ticks 0-1 (legal V3 train);
    // ticks 2-6 agent 0 is a frozen mid-FW wall (counter pinned at 2) and
    // agent 1 is creep-capped at the leader's exit progress (V3/V6) so its
    // counter pins at 2 too; tick 7 both resume; tick 8 both FW complete.
    const Grid g = arena::parse_grid("......\n");
    const std::uint64_t seed = find_delay_seed(2, 0.1, 5, 2, 16);
    const std::vector<std::vector<Action>> rows = {{arena::FW}, {arena::FW}};
    const std::vector<AgentState> start = {mk_agent(1, 0), mk_agent(0, 0)};

    RunTrace t4 = run_scripted(g, start, rows, 4, 4, 0.1, 5, seed, 5);
    ARENA_CHECK(t4.final_states[0].counter == 2 &&
                    t4.final_states[0].current_action == arena::FW,
                "delayed agent: counter frozen at 2 mid-FW");
    ARENA_CHECK(t4.final_states[0].loc == 1,
                "delayed agent: loc stays the source cell");
    ARENA_CHECK(t4.final_states[0].delay_remaining > 0,
                "delayed agent: delay active at tick 4");
    ARENA_CHECK(t4.final_states[1].counter == 2,
                "follower: creep-capped at the frozen leader's exit progress");

    RunTrace t7 = run_scripted(g, start, rows, 4, 7, 0.1, 5, seed, 5);
    ARENA_CHECK(t7.final_states[0].counter == 2 && t7.final_states[0].loc == 1,
                "delayed agent: still frozen after 5 forced-W ticks");
    ARENA_CHECK(t7.final_states[1].counter == 2 && t7.final_states[1].loc == 0,
                "follower: still blocked by the delayed agent's cell");

    RunTrace t12 = run_scripted(g, start, rows, 4, 12, 0.1, 5, seed, 5);
    ARENA_CHECK(t12.final_states[0].loc == 2 && t12.final_states[0].counter == 0,
                "delayed agent: FW completes after the delay ends");
    ARENA_CHECK(t12.final_states[1].loc == 1 && t12.final_states[1].counter == 0,
                "follower: completes right behind");
    ARENA_CHECK(t12.fw_done == 2, "exactly two completed FW steps");
    std::printf("  selftest 2 (delay freezes counter + blocks cell) OK (seed=%llu)\n",
                static_cast<unsigned long long>(seed));
}

void selftest_wedge_both_veto() {
    // Contested empty middle cell from opposite sides (V4): both legally
    // start FW, advance until intrusions sum to M, then EVERY tick vetoes
    // both, forever. Even M = 4 ends symmetric: counters pinned at 2 / 2.
    const Grid g = arena::parse_grid("...\n");
    const std::vector<std::vector<Action>> rows = {{arena::FW}, {arena::FW}};
    const std::vector<AgentState> start = {mk_agent(0, 0), mk_agent(2, 2)};
    RunTrace t = run_scripted(g, start, rows, 4, 20, 0.0, 1, 1, 1);
    ARENA_CHECK(t.final_states[0].loc == 0 && t.final_states[1].loc == 2,
                "wedge: neither agent ever completes the FW");
    ARENA_CHECK(t.final_states[0].counter == 2 && t.final_states[1].counter == 2,
                "wedge: even-M symmetric pin at counter 2/2");
    ARENA_CHECK(t.final_states[0].current_action == arena::FW &&
                    t.final_states[1].current_action == arena::FW,
                "wedge: both stay irreversibly mid-FW");
    ARENA_CHECK(t.fw_done == 0, "wedge: zero completed FW steps");
    std::printf("  selftest 3 (contested empty cell -> permanent both-veto) OK\n");
}

void run_selftest() {
    std::printf("== SELFTEST (hand-traceable kinematics, M=4) ==\n");
    selftest_rotation_cost();
    selftest_delay_freeze_and_block();
    selftest_wedge_both_veto();
    std::printf("SELFTEST: all green\n\n");
}

// ----------------------------------------------------------------------------
// Tournament cell runner
// ----------------------------------------------------------------------------
constexpr int kEpisodeSteps = 3;  // EPIBT(3)'s natural op length
constexpr int kCommitLen = 4;     // ceil(episode_ticks/max_counter)+1
constexpr int kRunSteps = 402;    // planner steps per run (134 episodes)

struct RunResult {
    Metrics m;
    std::int64_t max_streak_ticks = 0;  // max over agents of max stuck streak
    std::int64_t plan_calls = 1;
};

RunResult run_cell(const Grid& g, const std::string& planner_key, int agents,
                   bool hd, int M, int steps, std::int64_t budget_us,
                   std::uint64_t seed) {
    SimConfig cfg;
    cfg.max_counter = M;
    cfg.delay_p = hd ? 0.02 : 0.0;
    cfg.delay_dur_lo = 15;
    cfg.delay_dur_hi = 60;
    cfg.episode_ticks = kEpisodeSteps * M;
    cfg.commit_len = kCommitLen;
    cfg.budget_us = budget_us;
    cfg.seed = seed;
    cfg.total_ticks = static_cast<std::int64_t>(steps) * M;

    std::unique_ptr<Planner> planner = make_planner(planner_key);
    ARENA_CHECK(planner != nullptr, "unknown planner key");
    arena::TaskStream tasks(g, seed, agents);
    std::vector<AgentState> start = arena::make_start_states(g, agents, seed);
    RunTrace tr = arena::run_sim(g, cfg, std::move(start), tasks, *planner);

    RunResult r;
    r.m = arena::compute_metrics(tr, g);
    for (std::int64_t s : tr.max_stuck_streak)
        r.max_streak_ticks = std::max(r.max_streak_ticks, s);
    r.plan_calls = std::max<std::int64_t>(1, tr.plan_calls);
    return r;
}

// ----------------------------------------------------------------------------
// CALIBRATION GATES -- the arena is invalid unless ALL pass.
// ----------------------------------------------------------------------------
bool run_gates() {
    std::printf("== CALIBRATION GATES ==\n");
    bool all_ok = true;
    const int gate_seeds = 4;

    // Gate 1: pibt1 on corridor_strip x hd must reproduce the jam pathology:
    // stuck30_frac >= 0.10 and near-zero resolution (some stuck episode
    // lasting >= 300 ticks). M = 4 so the stuck30 threshold (120 ticks)
    // cannot be tripped by a single delay draw (max 60 ticks) -- only jams.
    {
        const Grid g = arena::make_instance_grid("corridor_strip");
        double stuck_sum = 0.0;
        std::int64_t max_streak = 0;
        for (int s = 0; s < gate_seeds; ++s) {
            RunResult r = run_cell(g, "pibt1", 10, /*hd=*/true, /*M=*/4,
                                   /*steps=*/600, 5000, static_cast<std::uint64_t>(s + 1));
            stuck_sum += r.m.stuck30_frac;
            max_streak = std::max(max_streak, r.max_streak_ticks);
        }
        const double stuck_mean = stuck_sum / gate_seeds;
        const bool ok = stuck_mean >= 0.10 && max_streak >= 300;
        std::printf(
            "  gate 1 pibt1 corridor_strip/hd/M4: stuck30_frac mean=%.3f "
            "(need >= 0.10), max stuck streak=%lld ticks (need >= 300)  %s\n",
            stuck_mean, static_cast<long long>(max_streak), ok ? "PASS" : "FAIL");
        all_ok = all_ok && ok;
    }

    // Gate 2: pibt1 on open8 at low density (4 agents, no delays, M = 1)
    // must be near-optimal: stretch_p50 <= 1.3.
    {
        const Grid g = arena::make_instance_grid("open8");
        double p50_sum = 0.0;
        for (int s = 0; s < gate_seeds; ++s) {
            RunResult r = run_cell(g, "pibt1", 4, /*hd=*/false, /*M=*/1,
                                   kRunSteps, 5000, static_cast<std::uint64_t>(s + 1));
            p50_sum += r.m.stretch_p50;
        }
        const double p50_mean = p50_sum / gate_seeds;
        const bool ok = p50_mean <= 1.3;
        std::printf(
            "  gate 2 pibt1 open8/nd/M1 low density: stretch_p50 mean=%.3f "
            "(need <= 1.3)  %s\n",
            p50_mean, ok ? "PASS" : "FAIL");
        all_ok = all_ok && ok;
    }

    // Gate 3: every planner stays inside a 5000 us budget on open8
    // (overrun_count == 0; budget honesty across the whole field).
    {
        const Grid g = arena::make_instance_grid("open8");
        for (const std::string& key : all_planner_keys()) {
            int overruns = 0;
            for (int s = 0; s < 2; ++s) {
                RunResult r = run_cell(g, key, 8, /*hd=*/true, /*M=*/4,
                                       kRunSteps, 5000, static_cast<std::uint64_t>(s + 1));
                overruns += r.m.overrun_count;
            }
            const bool ok = overruns == 0;
            std::printf(
                "  gate 3 %-10s open8/hd/M4 @5000us: overrun_count=%d "
                "(need 0)  %s\n",
                key.c_str(), overruns, ok ? "PASS" : "FAIL");
            all_ok = all_ok && ok;
        }
    }

    std::printf(all_ok ? "GATES: all green\n\n"
                       : "GATES: FAILED -- arena results are NOT valid\n\n");
    return all_ok;
}

// ----------------------------------------------------------------------------
// Tournament: instance matrix x {nd, hd} x M {1,4} x paired seeds
// ----------------------------------------------------------------------------
void run_tournament(int seeds, std::int64_t budget_us,
                    const std::vector<std::string>& keys, std::FILE* csv) {
    std::printf("== TOURNAMENT (seeds=%d, budget_us=%lld, %d steps/run, "
                "episode=%d steps, commit_len=%d) ==\n",
                seeds, static_cast<long long>(budget_us), kRunSteps,
                kEpisodeSteps, kCommitLen);
    for (const arena::InstanceDef& inst : arena::instance_matrix()) {
        const Grid g = arena::parse_grid(inst.map_text);
        ARENA_CHECK(arena::grid_connected(g), "map must be a single component");
        for (int hd = 0; hd <= 1; ++hd) {
            for (const int M : {1, 4}) {
                std::printf("--- %s | %s | M=%d | agents=%d ---\n", inst.name,
                            hd ? "hd(p=0.02,dur 15-60)" : "nd", M,
                            inst.suggested_agents);
                std::printf("  %-10s %8s %8s %9s %7s %8s %4s\n", "planner",
                            "thr", "p50", "stuck30%", "wait%", "us/ep", "ovr");
                std::vector<std::vector<double>> thr_by_planner;
                for (const std::string& key : keys) {
                    double thr = 0, p50 = 0, stuck = 0, wait = 0;
                    std::int64_t us = 0, calls = 0;
                    int ovr = 0;
                    std::vector<double> thr_seeds;
                    for (int s = 0; s < seeds; ++s) {
                        RunResult r =
                            run_cell(g, key, inst.suggested_agents, hd != 0, M,
                                     kRunSteps, budget_us,
                                     static_cast<std::uint64_t>(s + 1));
                        thr += r.m.throughput;
                        p50 += r.m.stretch_p50;
                        stuck += r.m.stuck30_frac;
                        wait += r.m.wait_frac;
                        us += r.m.compute_us_total;
                        calls += r.plan_calls;
                        ovr += r.m.overrun_count;
                        thr_seeds.push_back(r.m.throughput);
                        if (csv) {  // one raw row per run for offline stats
                            std::fprintf(
                                csv,
                                "%s,%s,%d,%lld,%s,%d,%.6f,%.4f,%.4f,%.6f,"
                                "%.6f,%lld,%lld,%d,%lld\n",
                                inst.name, hd ? "hd" : "nd", M,
                                static_cast<long long>(budget_us), key.c_str(),
                                s + 1, r.m.throughput, r.m.stretch_p50,
                                r.m.stretch_p90, r.m.stuck30_frac,
                                r.m.wait_frac,
                                static_cast<long long>(r.m.compute_us_total),
                                static_cast<long long>(r.plan_calls),
                                r.m.overrun_count,
                                static_cast<long long>(r.max_streak_ticks));
                        }
                    }
                    const double ds = static_cast<double>(seeds);
                    std::printf("  %-10s %8.3f %8.2f %9.1f %7.1f %8lld %4d\n",
                                key.c_str(), thr / ds, p50 / ds,
                                100.0 * stuck / ds, 100.0 * wait / ds,
                                static_cast<long long>(us / std::max<std::int64_t>(1, calls)),
                                ovr);
                    thr_by_planner.push_back(std::move(thr_seeds));
                }
                // Paired throughput comparison vs pibt1 (same seeds cancel
                // the delay/task/start streams -- arena_metrics contract).
                const auto base_it =
                    std::find(keys.begin(), keys.end(), std::string("pibt1"));
                if (base_it != keys.end() && seeds >= 2) {
                    const std::size_t b =
                        static_cast<std::size_t>(base_it - keys.begin());
                    for (std::size_t k = 0; k < keys.size(); ++k) {
                        if (k == b) continue;
                        const arena::PairedCompare pc = arena::paired_compare(
                            thr_by_planner[k], thr_by_planner[b]);
                        std::printf(
                            "  paired thr vs pibt1: %-10s diff=%+.3f "
                            "ci95=[%+.3f,%+.3f] wins %d-%d-%d sign_p=%.3f\n",
                            keys[k].c_str(), pc.mean_diff, pc.ci_lo, pc.ci_hi,
                            pc.wins_a, pc.ties, pc.wins_b, pc.sign_p);
                    }
                }
            }
        }
    }
}

// ----------------------------------------------------------------------------
// CLI
// ----------------------------------------------------------------------------
void usage() {
    std::printf(
        "usage: arena <selftest|calib|smoke|full> [--seeds N] [--budget_us X]"
        " [--planners a,b,c] [--csv FILE]\n"
        "  planners: pibt1 beam epibt epibt_noio\n"
        "  --csv appends one raw row per tournament run (header if empty)\n");
}

std::vector<std::string> split_csv(const std::string& s) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : s) {
        if (c == ',') {
            if (!cur.empty()) out.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    if (!cur.empty()) out.push_back(cur);
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        usage();
        return 2;
    }
    const std::string suite = argv[1];
    int seeds = -1;
    std::int64_t budget_us = 5000;
    std::vector<std::string> keys = all_planner_keys();
    const char* csv_path = nullptr;
    for (int a = 2; a < argc; ++a) {
        const std::string arg = argv[a];
        if (arg == "--seeds" && a + 1 < argc) {
            seeds = std::atoi(argv[++a]);
        } else if (arg == "--budget_us" && a + 1 < argc) {
            budget_us = std::atoll(argv[++a]);
        } else if (arg == "--planners" && a + 1 < argc) {
            keys = split_csv(argv[++a]);
        } else if (arg == "--csv" && a + 1 < argc) {
            csv_path = argv[++a];
        } else {
            usage();
            return 2;
        }
    }
    ARENA_CHECK(budget_us > 0, "--budget_us must be positive");
    ARENA_CHECK(!keys.empty(), "--planners must not be empty");
    for (const std::string& k : keys)
        ARENA_CHECK(make_planner(k) != nullptr, "unknown planner in --planners");

    if (suite == "selftest") {
        run_selftest();
        return 0;
    }
    if (suite == "calib") {
        return run_gates() ? 0 : 1;
    }
    if (suite == "smoke" || suite == "full") {
        if (seeds <= 0) seeds = (suite == "smoke") ? 2 : 8;
        run_selftest();
        if (!run_gates()) return 1;
        std::FILE* csv = nullptr;
        if (csv_path) {
            csv = std::fopen(csv_path, "a");
            ARENA_CHECK(csv != nullptr, "--csv: cannot open output file");
            if (std::ftell(csv) == 0) {
                std::fprintf(csv,
                             "instance,cond,M,budget_us,planner,seed,"
                             "throughput,stretch_p50,stretch_p90,stuck30_frac,"
                             "wait_frac,compute_us_total,plan_calls,"
                             "overrun_count,max_streak_ticks\n");
            }
        }
        run_tournament(seeds, budget_us, keys, csv);
        if (csv) std::fclose(csv);
        return 0;
    }
    usage();
    return 2;
}
