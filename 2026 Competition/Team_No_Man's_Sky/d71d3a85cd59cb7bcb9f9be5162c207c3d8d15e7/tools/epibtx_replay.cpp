// epibtx_replay — оффлайн-стенд для семейства EPIBTX.
//
// Грузит env.json сценария (map / gg / config — см.
// solution/src/planner/epibtx_snapshot/epibtx_snapshot.hpp), пересобирает глобальное
// состояние straple и строит HeuristicMatrix ОДИН раз, затем прогоняет один
// или ВСЕ тики сценария через выбранный планер (EPIBTX / EPIBTX_LNS /
// PEPIBTX / PEPIBTX_LNS), печатая score и сверяя с эталоном (ref_score).
//
// Использование:
//   epibtx_replay --dir <scenario_dir>  [--planner ...] [--budget-ms N] [--threads N] [--quiet]
//   epibtx_replay <scenario_dir>/snap_t<tick>.json [...]   (один тик; env.json берётся рядом)
//
// Для дампа снимков: lifelong с LORR_EPIBTX_SNAPSHOT_DUMP=1 (см. epibtx_snapshot.hpp).

#include <planner/epibtx/epibtx.hpp>
#include <planner/epibtx_lns/epibtx_lns.hpp>
#include <planner/pepibtx/pepibtx_lns2.hpp>
#include <planner/epibtx_snapshot/epibtx_snapshot.hpp>

#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/robot.hpp>
#include <planner/epibt/operations.hpp>
#include <planner/epibt/operations_map.hpp>
#include <utils/config.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>
#include <vector>


namespace {

void print_usage() {
    std::cerr << "usage:\n"
                 "  epibtx_replay --dir <scenario_dir> [--planner EPIBTX|EPIBTX_LNS|PEPIBTX|PEPIBTX_LNS]"
                 " [--budget-ms N] [--threads N] [--quiet]\n"
                 "  epibtx_replay <scenario_dir>/snap_t<tick>.json [...]\n";
}

// Throughput-коррелирующие метрики, считаемые ПОВЕРХ результата solve() на
// HM-only стенде (см. loop_ideas/epibtx_snap/iter2/METRIC_SPEC.md). Печатаются
// доп-колонками при LORR_EPIBTX_REPLAY_METRICS=1 (default off → REPLAY-строка
// байт-в-байт прежняя). Цель — обогнать одношаговый old_score по монотонной
// корреляции с реальным numTaskFinished.
struct ReplayMetrics {
    double old_score = 0.0;            // anchor: == replay_score (cur_score)
    double motion_ratio_free = 1.0;    // FREE-агенты с op[0]==FORWARD / |FREE|
    uint32_t free_cnt = 0;             // |FREE & reachable| (для down-weight)
    double forward_commit_ratio = 0.0; // HM-сокращающие FORWARD-шаги / (active·depth)
    double path_progress_forward = 0.0;// Σ HM-reduction по FORWARD, clamp≥0
    double path_progress_forward_mean = 0.0;
    long long goal_arrival_count = 0;  // # агентов, op-путь которых попадает в цель
    double goal_arrival_credit = 0.0;  // Σ (depth − arrive_step)
    double unproductive_wait_share = 0.0; // FREE, WAIT при наличии FORWARD-альтернативы
    double proximity_weighted_progress = 0.0; // signed one-step prog · вес близости
    double spin_share = 0.0;           // вращение на месте без прогресса
};

// Один O(N·depth) проход по роботам. Читает только публичные getter'ы солвера
// (наследуются EPIBTX_LNS/MT) + read-only глобалы. Каждый hm.get защищён от
// kInvalidDist (disconnected-источники, ср. project_bos_disconnected_crash).
[[nodiscard]] ReplayMetrics compute_replay_metrics(const straple::EPIBTX &solver,
                                                   const straple::Robots &robots) {
    using straple::ActionType;
    ReplayMetrics m;
    m.old_score = solver.get_score();

    const std::vector<uint32_t> desires = solver.get_desires();
    const auto &robot_desires = solver.get_robot_desires_ref();
    const auto &smart_dist_dp = solver.get_smart_dist_dp_ref();
    const auto &operations = straple::get_operations();
    const auto &graph = straple::get_graph();
    straple::HeuristicMatrix &hm = straple::get_hm();

    const uint32_t depth = straple::get_config().planner.epibt.depth;
    const double ops_size = static_cast<double>(std::max<std::size_t>(1, operations.size()));
    const uint32_t kInvalid = straple::HeuristicMatrix::kInvalidDist;
    const double prox_scale = 10.0;

    uint32_t free_forward = 0;     // motion_ratio_free numerator (FREE & reachable)
    long long fc_num = 0;          // forward_commit numerator
    long long fc_denom = 0;        // forward_commit denominator (active · depth)
    uint32_t active_cnt = 0;
    uint32_t freereach_cnt = 0;    // FreeReach для wait/spin shares
    uint32_t unproductive_wait = 0;
    uint32_t spin = 0;

    const uint32_t n = static_cast<uint32_t>(robots.size());
    for (uint32_t r = 0; r < n; r++) {
        const straple::Robot &rob = robots[r];
        if (rob.is_disable() || rob.target == 0) {
            continue;  // не active (нет задачи / отключён)
        }
        active_cnt++;
        const uint32_t op_idx = (r < desires.size()) ? desires[r] : 0u;
        const straple::Operation &op = operations[op_idx];
        const ActionType first = op.empty() ? ActionType::WAIT : op[0];

        const uint32_t h0 = hm.get(rob.node, rob.target);
        const bool reachable = (h0 != kInvalid && h0 > 0);
        const bool is_free = !rob.is_disable() && !rob.in_delay &&
                             rob.move_phase == ActionType::WAIT;
        const bool free_reach = is_free && reachable;

        if (free_reach) {
            m.free_cnt++;
            if (first == ActionType::FORWARD) {
                free_forward++;
            }
        }

        // forward_commit_ratio + path_progress_forward (по всему op-пути).
        const straple::Path &nodes_path = straple::oneshot_nodes_path(rob.node, op_idx);
        fc_denom += depth;
        uint32_t prev_node = rob.node;
        bool has_forward = false;
        for (uint32_t d = 0; d < depth; d++) {
            const uint32_t cur_node = (d < nodes_path.size()) ? nodes_path[d] : prev_node;
            const ActionType a = (d < op.size()) ? op[d] : ActionType::WAIT;
            if (a == ActionType::FORWARD) {
                has_forward = true;
                const uint32_t hp = hm.get(prev_node, rob.target);
                const uint32_t hc = hm.get(cur_node, rob.target);
                if (hp != kInvalid && hc != kInvalid && hc < hp) {
                    fc_num++;
                    m.path_progress_forward += static_cast<double>(hp - hc);
                }
            }
            prev_node = cur_node;
        }

        // goal_arrival: op-путь попадает в target-клетку за горизонт.
        const straple::Path &poses_path = straple::oneshot_poses_path(rob.node, op_idx);
        for (uint32_t d = 0; d < depth && d < poses_path.size(); d++) {
            if (poses_path[d] == rob.target) {
                m.goal_arrival_count++;
                m.goal_arrival_credit += static_cast<double>(depth - d);
                break;
            }
        }

        // proximity_weighted_progress (signed one-step prog, вес близости).
        if (reachable && r < smart_dist_dp.size() && op_idx < smart_dist_dp[r].size()) {
            const double prog_cells =
                    static_cast<double>(smart_dist_dp[r][0] - smart_dist_dp[r][op_idx]) / ops_size;
            const double w = 1.0 / (1.0 + static_cast<double>(h0) / prox_scale);
            m.proximity_weighted_progress += prog_cells * w;
        }

        // unproductive_wait_share + spin_share (только FREE & reachable).
        if (free_reach) {
            freereach_cnt++;
            bool had_move = false;
            if (r < robot_desires.size()) {
                for (const uint32_t cand : robot_desires[r]) {
                    if (cand < operations.size() && !operations[cand].empty() &&
                        operations[cand][0] == ActionType::FORWARD) {
                        had_move = true;
                        break;
                    }
                }
            }
            if (first != ActionType::FORWARD && had_move) {
                unproductive_wait++;
            }
            bool has_rot = false;
            for (uint32_t d = 0; d < depth && d < op.size(); d++) {
                if (op[d] == ActionType::ROTATE || op[d] == ActionType::COUNTER_ROTATE) {
                    has_rot = true;
                    break;
                }
            }
            const uint32_t end_cell = nodes_path.empty()
                    ? rob.pos.get_pos()
                    : graph.get_pos(nodes_path.back()).get_pos();
            const bool net_shift = (end_cell != rob.pos.get_pos());
            if (!has_forward && !net_shift && has_rot) {
                spin++;
            }
        }
    }

    m.motion_ratio_free = (m.free_cnt == 0)
            ? 1.0
            : static_cast<double>(free_forward) / static_cast<double>(m.free_cnt);
    m.forward_commit_ratio = (fc_denom == 0)
            ? 0.0
            : static_cast<double>(fc_num) / static_cast<double>(fc_denom);
    m.path_progress_forward_mean = (active_cnt == 0)
            ? 0.0
            : m.path_progress_forward / static_cast<double>(active_cnt);
    m.unproductive_wait_share = (freereach_cnt == 0)
            ? 0.0
            : static_cast<double>(unproductive_wait) / static_cast<double>(freereach_cnt);
    m.spin_share = (freereach_cnt == 0)
            ? 0.0
            : static_cast<double>(spin) / static_cast<double>(freereach_cnt);
    return m;
}

[[nodiscard]] double run_planner(const std::string &planner, straple::Robots &robots,
                                 straple::TimePoint end_time, int threads,
                                 ReplayMetrics &out_metrics,
                                 straple::EpibtxMtInfo *mt_out = nullptr) {
    const std::vector<uint32_t> seed(robots.size(), 0u);
    if (planner == "EPIBTX") {
        // Зеркалит double-pass EPIBTX из run_micro_solver / async_step_planner:
        // solve() + (solve_passes-1) доп-проходов, score-gated (стоп когда прирост
        // <= 1e-9). op_inherit off (HM-only pipeline) → без warm-start.
        straple::EPIBTX solver(robots, end_time, seed, straple::get_config().threads);
        solver.solve();
        const uint32_t max_passes = straple::get_config().planner.epibtx.solve_passes;
        double prev_score = solver.get_score();
        for (uint32_t pass = 1; pass < max_passes; pass++) {
            solver.solve();
            const double cur_score = solver.get_score();
            if (cur_score <= prev_score + 1e-9) {
                break;
            }
            prev_score = cur_score;
        }
        out_metrics = compute_replay_metrics(solver, robots);
        return solver.get_score();
    }
    if (planner == "EPIBTX_LNS") {
        straple::EPIBTX_LNS solver(robots, end_time, seed, straple::get_config().threads);
        solver.solve(0xC0FFEEULL);
        out_metrics = compute_replay_metrics(solver, robots);
        return solver.get_score();
    }
    if (planner == "PEPIBTX" || planner == "PEPIBTX_LNS" || planner == "PEPIBTX_LNS2") {
        // Один движок PEPIBTX_LNS2 (MT-постройка раундами до сходимости), флаг фазы:
        // PEPIBTX → set_mt_mode(false) только постройка; PEPIBTX_LNS / PEPIBTX_LNS2 →
        // set_mt_mode(true) постройка + MT-LNS до end_time. Зеркалит planner_dispatch.cpp.
        const uint32_t worker_threads =
                threads >= 0 ? static_cast<uint32_t>(threads)
                             : straple::get_config().planner.pepibtx_lns2.threads;
        straple::PEPIBTX_LNS2 solver(robots, end_time, seed, worker_threads);
        solver.set_mt_mode(planner == "PEPIBTX_LNS" || planner == "PEPIBTX_LNS2");
        solver.solve_mt();
        out_metrics = compute_replay_metrics(solver, robots);
        if (mt_out != nullptr) {
            solver.get_mt_diag(*mt_out);
        }
        return solver.get_score();
    }
    throw std::runtime_error("unknown planner: " + planner);
}

[[nodiscard]] bool env_off(const straple::EpibtxEnv &env, const std::string &key) {
    for (const auto &kv : env.env) {
        if (kv.first == key) {
            return kv.second == "0" || kv.second == "0.0" || kv.second == "0.00";
        }
    }
    return true;// не захвачено → считаем выключенным (flagship default off)
}

} // namespace

int main(int argc, char **argv) {
    std::string dir_path;
    std::string snapshot_path;
    std::string planner = "EPIBTX";
    long long budget_override_ms = -1;
    int threads = -1;
    int parallel = 1;
    bool quiet = false;

    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        if (arg == "--dir" && i + 1 < argc) {
            dir_path = argv[++i];
        } else if (arg == "--planner" && i + 1 < argc) {
            planner = argv[++i];
        } else if (arg == "--budget-ms" && i + 1 < argc) {
            budget_override_ms = std::atoll(argv[++i]);
        } else if (arg == "--threads" && i + 1 < argc) {
            threads = std::atoi(argv[++i]);
        } else if (arg == "--parallel" && i + 1 < argc) {
            parallel = std::max(1, std::atoi(argv[++i]));
        } else if (arg == "--quiet") {
            quiet = true;
        } else if (arg == "-h" || arg == "--help") {
            print_usage();
            return 0;
        } else if (!arg.empty() && arg[0] != '-') {
            snapshot_path = arg;
        } else {
            std::cerr << "epibtx_replay: unknown argument '" << arg << "'\n";
            print_usage();
            return 2;
        }
    }

    namespace fs = std::filesystem;
    std::string env_path;
    std::vector<std::string> tick_paths;
    const bool single = dir_path.empty();
    if (!dir_path.empty()) {
        env_path = (fs::path(dir_path) / "env.json").string();
        for (const auto &entry : fs::directory_iterator(dir_path)) {
            const std::string name = entry.path().filename().string();
            if (name.rfind("snap_t", 0) == 0 && entry.path().extension() == ".json") {
                tick_paths.push_back(entry.path().string());
            }
        }
        std::sort(tick_paths.begin(), tick_paths.end(), [](const std::string &a, const std::string &b) {
            auto tick_of = [](const std::string &p) {
                const std::string n = fs::path(p).filename().string();
                try {
                    return std::stoll(n.substr(n.find("snap_t") + 6));
                } catch (...) {
                    return 0LL;
                }
            };
            return tick_of(a) < tick_of(b);
        });
    } else if (!snapshot_path.empty()) {
        env_path = (fs::path(snapshot_path).parent_path() / "env.json").string();
        tick_paths.push_back(snapshot_path);
    } else {
        print_usage();
        return 2;
    }
    if (tick_paths.empty()) {
        std::cerr << "epibtx_replay: no snap_t*.json found in '" << dir_path << "'\n";
        return 1;
    }

    straple::EpibtxEnv env;
    std::vector<straple::EpibtxTick> ticks;
    try {
        env = straple::epibtx_load_env(env_path);
        for (const std::string &p : tick_paths) {
            ticks.push_back(straple::epibtx_load_tick(p));
        }
    } catch (const std::exception &ex) {
        std::cerr << "epibtx_replay: " << ex.what() << "\n";
        return 1;
    }

    // Конфиг воспроизводится через захваченные LORR_* — setenv ДО первого чтения
    // config (происходит в rebuild_globals).
    for (const auto &kv : env.env) {
        setenv(kv.first.c_str(), kv.second.c_str(), 1);
    }
    setenv("LORR_PLANNER", planner.c_str(), 1);
    if (threads >= 0) {
        setenv("LORR_PEPIBTX_LNS2_THREADS", std::to_string(threads).c_str(), 1);
    }
    // HM-only пайплайн: DHM (congestion-Дейкстра), movement-heatmap (stuck) и
    // кросс-тиковый op-inheritance одним снимком не воспроизвести — форсим off.
    setenv("LORR_EPIBTX_DIJKSTRA_LAMBDA", "0", 1);
    setenv("LORR_EPIBTX_STUCK_LAMBDA", "0", 1);
    setenv("LORR_EPIBTX_OP_INHERIT", "0", 1);

    // Графы/HM/operations — ОДИН раз на сценарий.
    straple::epibtx_rebuild_globals(env);

    // HM-строки — ОДИН раз для union целей всех тиков (на warehouse Lazy-HM это
    // главный выигрыш: иначе строилось бы заново на каждый тик).
    std::vector<uint32_t> union_targets;
    for (const auto &t : ticks) {
        for (const auto &sr : t.robots) {
            union_targets.push_back(sr.target);
            for (const uint32_t w : sr.targets) {
                union_targets.push_back(w);
            }
        }
    }
    straple::epibtx_sync_targets(union_targets);

    const bool hm_clean = env_off(env, "LORR_EPIBTX_DIJKSTRA_LAMBDA") &&
                          env_off(env, "LORR_EPIBTX_STUCK_LAMBDA") &&
                          env_off(env, "LORR_EPIBTX_OP_INHERIT");
    const bool same_planner = (planner == env.planner_type);
    const bool enforce_match = same_planner && hm_clean;

    // --parallel = сколько тиков решать одновременно (thread-pool по тикам).
    // Каждый тик — независимый EPIBTX-solver на своих Robots; общие graph/HM/
    // operations read-only (HM-строки предстроены sync'ом выше), commit'ы DHM/
    // stuck в solve() в HM-only выключены → параллель безопасна.
    // --threads — внутренние worker-потоки планера (только PEPIBTX / PEPIBTX_LNS).
    // Итоговая нагрузка = parallel × threads; предупреждаем при oversubscription
    // (исказил бы wall-clock-бюджет LNS).
    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    const int planner_threads =
            (planner == "PEPIBTX" || planner == "PEPIBTX_LNS")
                    ? (threads >= 0 ? threads
                                    : static_cast<int>(straple::get_config().planner.pepibtx_lns2.threads))
                    : 1;
    if (static_cast<long long>(parallel) * std::max(1, planner_threads) > static_cast<long long>(hw)) {
        std::cerr << "epibtx_replay: WARNING parallel(" << parallel << ") x planner-threads("
                  << std::max(1, planner_threads) << ") = "
                  << static_cast<long long>(parallel) * std::max(1, planner_threads)
                  << " > cores(" << hw << ") — oversubscription исказит бюджет LNS.\n";
    }

    struct TickResult {
        int tick = 0;
        std::size_t agents = 0;
        double ref_score = 0.0;
        double replay_score = 0.0;
        double rel_diff_pct = 0.0;
        double solve_ms = 0.0;
        bool exact = false;
        bool ok = true;
        ReplayMetrics metrics;
        straple::EpibtxMtInfo mt;
    };
    std::vector<TickResult> results(ticks.size());
    std::atomic<std::size_t> next_idx{0};

    auto worker = [&]() {
        std::size_t i;
        while ((i = next_idx.fetch_add(1)) < ticks.size()) {
            const straple::EpibtxTick &t = ticks[i];
            TickResult res;
            res.tick = t.tick;
            res.agents = t.robots.size();
            res.ref_score = t.ref_score;
            try {
                straple::Robots robots(static_cast<uint32_t>(t.robots.size()));
                straple::epibtx_fill_robots(t, robots);
                long long budget_ms = budget_override_ms >= 0 ? budget_override_ms : t.budget_ms;
                if (budget_ms <= 0) {
                    budget_ms = 1000;
                }
                const straple::TimePoint solve_started = straple::get_now();
                const straple::TimePoint end_time =
                        solve_started + std::chrono::milliseconds(budget_ms);
                res.replay_score = run_planner(planner, robots, end_time, threads, res.metrics, &res.mt);
                res.solve_ms = std::chrono::duration<double, std::milli>(
                                       straple::get_now() - solve_started)
                                       .count();
            } catch (const std::exception &ex) {
                std::cerr << "epibtx_replay: tick " << t.tick << ": " << ex.what() << "\n";
                res.ok = false;
            }
            const double abs_diff = res.replay_score - res.ref_score;
            const double denom = std::max(1.0, std::fabs(res.ref_score));
            res.rel_diff_pct = abs_diff / denom * 100.0;
            res.exact = std::fabs(abs_diff) <= 1e-6 * denom;
            results[i] = res;
        }
    };

    const unsigned worker_count =
            std::min<unsigned>(static_cast<unsigned>(parallel), static_cast<unsigned>(ticks.size()));
    if (worker_count <= 1) {
        worker();
    } else {
        std::vector<std::thread> pool;
        pool.reserve(worker_count);
        for (unsigned w = 0; w < worker_count; w++) {
            pool.emplace_back(worker);
        }
        for (std::thread &th : pool) {
            th.join();
        }
    }

    // MT op-статистика ALNS (LORR_EPIBTX_REPLAY_MT_STATS=1): агрегат get_mt_diag
    // по всем тикам сценария → stderr (не трогает REPLAY-stdout). Показывает, какие
    // destroy-операторы реально коммитят (wrote%), их суммарную дельту и стоимость —
    // прокси на roulette-вес (delta/ms). Пусто при не-MT планере (workers=0).
    const char *mt_stats_env = std::getenv("LORR_EPIBTX_REPLAY_MT_STATS");
    const bool emit_mt_stats = mt_stats_env != nullptr && mt_stats_env[0] != '\0' &&
                               !(mt_stats_env[0] == '0' && mt_stats_env[1] == '\0');
    if (emit_mt_stats) {
        static const char *kOpNames[straple::EpibtxMtInfo::kAlnsOps] = {"replace", "gap", "stuck",
                                                                        "hot", "cluster"};
        std::array<long long, straple::EpibtxMtInfo::kAlnsOps> att{};
        std::array<long long, straple::EpibtxMtInfo::kAlnsOps> wrote{};
        std::array<double, straple::EpibtxMtInfo::kAlnsOps> delta{};
        std::array<double, straple::EpibtxMtInfo::kAlnsOps> time_ms{};
        long long iters = 0, commits_ok = 0, commits_noop = 0, accepted = 0, mt_ticks = 0;
        double committed_delta = 0.0, lns_time_ms = 0.0;
        for (const TickResult &res : results) {
            if (!res.ok || res.mt.workers == 0) {
                continue;
            }
            mt_ticks++;
            iters += res.mt.iterations;
            commits_ok += res.mt.commits_ok;
            commits_noop += res.mt.commits_noop;
            accepted += res.mt.chains_accepted;
            committed_delta += res.mt.committed_delta;
            lns_time_ms += res.mt.lns_time_ms;
            for (uint32_t op = 0; op < straple::EpibtxMtInfo::kAlnsOps; op++) {
                att[op] += res.mt.alns_attempts[op];
                wrote[op] += res.mt.alns_wrote[op];
                delta[op] += res.mt.alns_delta[op];
                time_ms[op] += res.mt.alns_time_ms[op];
            }
        }
        if (mt_ticks > 0) {
            const double noop_share =
                    commits_ok > 0 ? static_cast<double>(commits_noop) / static_cast<double>(commits_ok) : 0.0;
            std::cerr << "MT_STATS\tticks=" << mt_ticks << "\titer=" << iters
                      << "\taccepted=" << accepted << "\tcommit_ok=" << commits_ok
                      << "\tnoop=" << commits_noop << "\tnoop_share=" << noop_share
                      << "\tdelta=" << committed_delta << "\tlns_ms=" << lns_time_ms << "\n";
            long long att_total = 0;
            for (uint32_t op = 0; op < straple::EpibtxMtInfo::kAlnsOps; op++) {
                att_total += att[op];
            }
            for (uint32_t op = 0; op < straple::EpibtxMtInfo::kAlnsOps; op++) {
                const double att_share =
                        att_total > 0 ? static_cast<double>(att[op]) / static_cast<double>(att_total) : 0.0;
                const double wrote_rate =
                        att[op] > 0 ? static_cast<double>(wrote[op]) / static_cast<double>(att[op]) : 0.0;
                const double delta_per_ms = time_ms[op] > 0.0 ? delta[op] / time_ms[op] : 0.0;
                std::cerr << "MT_OP\t" << kOpNames[op] << "\tatt=" << att[op]
                          << "\tatt_share=" << att_share << "\twrote=" << wrote[op]
                          << "\twrote_rate=" << wrote_rate << "\tdelta=" << delta[op]
                          << "\ttime_ms=" << time_ms[op] << "\tdelta_per_ms=" << delta_per_ms << "\n";
            }
        }
    }

    // Расширенные throughput-метрики печатаются доп-колонками ТОЛЬКО при
    // LORR_EPIBTX_REPLAY_METRICS=1. Default off → REPLAY-строка байт-в-байт
    // прежняя (parse_replay в epibtx_snapshot_bench.py читает ровно 10 полей).
    const char *metrics_env = std::getenv("LORR_EPIBTX_REPLAY_METRICS");
    const bool emit_metrics = metrics_env != nullptr && metrics_env[0] != '\0' &&
                              !(metrics_env[0] == '0' && metrics_env[1] == '\0');

    int mismatches = 0;
    for (const TickResult &res : results) {
        if (!res.ok) {
            continue;
        }
        if (enforce_match && !res.exact) {
            mismatches++;
        }
        if (single && !quiet) {
            std::cout << "env           : " << env_path << "\n";
            std::cout << "tick          : " << res.tick << "\n";
            std::cout << "map_type      : " << env.map_type << "\n";
            std::cout << "agents        : " << res.agents << "\n";
            std::cout << "ref_planner   : " << env.planner_type << "\n";
            std::cout << "replay_planner: " << planner << "\n";
            std::cout << "ref_score     : " << res.ref_score << "\n";
            std::cout << "replay_score  : " << res.replay_score << "\n";
            std::cout << "rel_diff      : " << res.rel_diff_pct << " %\n";
            std::cout << "solve_ms      : " << res.solve_ms << "\n";
            if (enforce_match) {
                std::cout << "verdict       : " << (res.exact ? "OK (exact match)" : "MISMATCH") << "\n";
            } else if (!same_planner) {
                std::cout << "verdict       : (replay planner != ref planner; diff expected)\n";
            } else {
                std::cout << "verdict       : (ref dumped with cross-tick layers; HM-only diff expected)\n";
            }
        }
        // Машинная строка (grep "^REPLAY"). Базовые поля: tick agents map_type
        // ref_planner replay_planner ref_score replay_score rel_diff_pct solve_ms.
        std::cout << "REPLAY\t" << res.tick << "\t" << res.agents << "\t" << env.map_type << "\t"
                  << env.planner_type << "\t" << planner << "\t" << res.ref_score << "\t"
                  << res.replay_score << "\t" << res.rel_diff_pct << "\t" << res.solve_ms;
        if (emit_metrics) {
            // Доп-колонки (фиксированный порядок, см. METRIC_SPEC.md §2.3):
            // old_score motion_ratio_free free_cnt forward_commit_ratio
            // path_progress_forward path_progress_forward_mean goal_arrival_count
            // goal_arrival_credit unproductive_wait_share proximity_weighted_progress
            // spin_share
            const ReplayMetrics &mt = res.metrics;
            std::cout << "\t" << mt.old_score
                      << "\t" << mt.motion_ratio_free
                      << "\t" << mt.free_cnt
                      << "\t" << mt.forward_commit_ratio
                      << "\t" << mt.path_progress_forward
                      << "\t" << mt.path_progress_forward_mean
                      << "\t" << mt.goal_arrival_count
                      << "\t" << mt.goal_arrival_credit
                      << "\t" << mt.unproductive_wait_share
                      << "\t" << mt.proximity_weighted_progress
                      << "\t" << mt.spin_share;
        }
        std::cout << "\n";
    }

    if (enforce_match && mismatches > 0) {
        std::cerr << "epibtx_replay: " << mismatches << "/" << ticks.size()
                  << " ticks mismatched ref_score (reproduction broken)\n";
        return 3;
    }
    return 0;
}
