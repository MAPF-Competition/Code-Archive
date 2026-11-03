#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <mutex>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "gg_solver_core.h"
#include "gg_static_consumer.h"
#include "nlohmann/json.hpp"
#include "../src/dp_fork/lane_field.h"
#include "../src/dp_fork/map_weights.h"
#include "../src/dp_fork/offline_guidance.h"

namespace fs = std::filesystem;
namespace L = DPFork::Lacam;
using json = nlohmann::json;

namespace {

struct Options {
    std::string simulator = "./build/lifelong";
    std::string input = "example_problems/warehouse.domain/fulfill-example_2500.json";
    std::string output = "results/gg_solver/best.w";
    std::string workdir = "results/gg_solver";
    std::string init = "offline";
    int ticks = 500;
    int iterations = 16;
    int threads = 1;
    int penalty = 5;
    int samples = 4000;
    int perturb_count = 32;
    int max_weight = 50;
    std::uint32_t seed = 1;
    // "wlns" evaluates candidates through the dormant winner-LNS arm;
    // "static" evaluates through the PRODUCTION StaticGuide path
    // (LORRW001 + LORR_STATIC_GUIDE_LAMBDA composite read) so the baked
    // field is directly per-map pinnable.
    std::string consumer = "wlns";
    int lambda_pct = 100;
};

struct EvalResult {
    bool ok = false;
    double score = -std::numeric_limits<double>::infinity();
    long long tasks = 0;
    long long usage_sum_squares = 0;
    int eval_id = -1;
};

struct SharedBest {
    std::mutex mutex;
    double score = -std::numeric_limits<double>::infinity();
    long long tasks = 0;
    long long usage_sum_squares = 0;
    int eval_id = -1;
    L::MapWeights weights;
};

std::string shell_quote(const std::string& s) {
    std::string out = "'";
    for (char ch : s) {
        if (ch == '\'') out += "'\\''";
        else out += ch;
    }
    out += "'";
    return out;
}

std::string resolve_problem(const std::string& name) {
    if (name == "warehouse")
        return "example_problems/warehouse.domain/fulfill-example_2500.json";
    if (name == "random")
        return "example_problems/random.domain/random-example_400.json";
    if (name == "city")
        return "example_problems/city.domain/bos-example_600.json";
    if (name == "game")
        return "example_problems/game.domain/orz-example_1800.json";
    if (name == "maze")
        return "example_problems/maze.domain/maze-example_40.json";
    if (name == "room")
        return "example_problems/room.domain/room-example_150.json";
    return name;
}

void usage(const char* argv0) {
    std::cerr
        << "usage: " << argv0 << " [--problem warehouse|random|...] [options]\n"
        << "  --sim PATH          simulator binary (default ./build/lifelong)\n"
        << "  --input PATH        input problem json\n"
        << "  --ticks N           simulation ticks (default 500)\n"
        << "  --out PATH          best .w output (default results/gg_solver/best.w)\n"
        << "  --workdir DIR       candidate/result/log directory\n"
        << "  --threads N         worker threads\n"
        << "  --iters N           total candidate evaluations after init\n"
        << "  --init offline|highway|lane|uniform|FILE.w\n"
        << "  --penalty N         initial penalty for highway/offline\n"
        << "  --samples N         offline shortest-path samples\n"
        << "  --seed N            deterministic solver seed\n"
        << "  --consumer wlns|static  candidate consumer (static = production\n"
        << "                      StaticGuide LORRW001 + lambda composite read,\n"
        << "                      fail-closed on the [GUIDE_BAKE] load banner)\n"
        << "  --lambda N          LORR_STATIC_GUIDE_LAMBDA percent for\n"
        << "                      --consumer static (default 100)\n";
}

Options parse_options(int argc, char** argv) {
    Options opt;
    const unsigned hw = std::thread::hardware_concurrency();
    opt.threads = hw == 0 ? 1 : static_cast<int>(std::min<unsigned>(hw, 4));
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto need = [&](const char* name) -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(std::string("missing value for ") + name);
            return argv[++i];
        };
        if (a == "--help" || a == "-h") {
            usage(argv[0]);
            std::exit(0);
        } else if (a == "--sim") {
            opt.simulator = need("--sim");
        } else if (a == "--input" || a == "-i") {
            opt.input = need("--input");
        } else if (a == "--problem") {
            opt.input = resolve_problem(need("--problem"));
        } else if (a == "--ticks" || a == "-s") {
            opt.ticks = std::stoi(need("--ticks"));
        } else if (a == "--out" || a == "-o") {
            opt.output = need("--out");
        } else if (a == "--workdir") {
            opt.workdir = need("--workdir");
        } else if (a == "--threads") {
            opt.threads = std::stoi(need("--threads"));
        } else if (a == "--iters") {
            opt.iterations = std::stoi(need("--iters"));
        } else if (a == "--init") {
            opt.init = need("--init");
        } else if (a == "--penalty") {
            opt.penalty = std::stoi(need("--penalty"));
        } else if (a == "--samples") {
            opt.samples = std::stoi(need("--samples"));
        } else if (a == "--seed") {
            opt.seed = static_cast<std::uint32_t>(std::stoul(need("--seed")));
        } else if (a == "--perturb") {
            opt.perturb_count = std::stoi(need("--perturb"));
        } else if (a == "--max-weight") {
            opt.max_weight = std::stoi(need("--max-weight"));
        } else if (a == "--consumer") {
            opt.consumer = need("--consumer");
        } else if (a == "--lambda") {
            opt.lambda_pct = std::stoi(need("--lambda"));
        } else if (!a.empty() && a[0] != '-') {
            opt.input = resolve_problem(a);
        } else {
            throw std::runtime_error("unknown argument " + a);
        }
    }
    if (opt.ticks <= 0 || opt.iterations < 0 || opt.threads <= 0 ||
        opt.penalty < 1 || opt.samples < 1 || opt.perturb_count < 1 ||
        opt.max_weight < 1 || opt.lambda_pct < 0) {
        throw std::runtime_error("numeric options must be positive");
    }
    if (opt.consumer != "wlns" && opt.consumer != "static") {
        throw std::runtime_error("--consumer must be wlns or static");
    }
    return opt;
}

L::Grid load_grid_from_input(const std::string& input_path) {
    std::ifstream in(input_path);
    if (!in) throw std::runtime_error("cannot open input " + input_path);
    const json data = json::parse(in);
    const fs::path input_fs(input_path);
    const fs::path map_path =
        input_fs.parent_path() / data.at("mapFile").get<std::string>();

    std::ifstream map_in(map_path);
    if (!map_in) throw std::runtime_error("cannot open map " + map_path.string());
    std::string tok;
    int rows = 0, cols = 0;
    while (map_in >> tok) {
        if (tok == "height") map_in >> rows;
        else if (tok == "width") map_in >> cols;
        else if (tok == "map") break;
    }
    if (rows <= 0 || cols <= 0) throw std::runtime_error("bad map header");
    map_in.ignore();
    L::Grid grid(rows, cols);
    grid.walk.assign(static_cast<std::size_t>(rows) * cols, 0);
    std::string line;
    for (int r = 0; r < rows; ++r) {
        if (!std::getline(map_in, line)) throw std::runtime_error("short map body");
        for (int c = 0; c < cols && c < static_cast<int>(line.size()); ++c) {
            const char ch = line[static_cast<std::size_t>(c)];
            grid.walk[static_cast<std::size_t>(r) * cols + c] =
                (ch == '.' || ch == 'G' || ch == 'S') ? 1 : 0;
        }
    }
    return grid;
}

L::MapWeights lane_weights(const L::Grid& grid) {
    struct Env {
        int rows = 0;
        int cols = 0;
        std::vector<int> map;
    } env;
    struct Cfg {
        const char* name = "gg_solver";
        bool lanes = true;
    } cfg;
    env.rows = grid.rows;
    env.cols = grid.cols;
    env.map.assign(static_cast<std::size_t>(grid.cells()), 1);
    for (int c = 0; c < grid.cells(); ++c) env.map[c] = grid.is_free(c) ? 0 : 1;

    DPFork::LaneField field;
    field.init_impl(&env, cfg, true);
    L::MapWeights weights;
    weights.move_w.assign(static_cast<std::size_t>(grid.cells()) * 4, 1);
    for (int cell = 0; cell < grid.cells(); ++cell)
        for (int dir = 0; dir < 4; ++dir)
            weights.move_w[static_cast<std::size_t>(cell) * 4 + dir] =
                field.weight(cell, dir);
    return weights;
}

L::MapWeights initial_weights(const Options& opt, const L::Grid& grid) {
    if (opt.init == "offline")
        return L::make_offline_weights(grid, opt.samples, opt.penalty, opt.seed);
    if (opt.init == "highway")
        return L::make_highway_weights(grid, opt.penalty);
    if (opt.init == "lane")
        return lane_weights(grid);
    if (opt.init == "uniform")
        return L::make_uniform_weights(grid);
    return L::MapWeights::load(opt.init, grid);
}

L::MapWeights mutate_weights(const L::MapWeights& base, const Options& opt,
                             std::mt19937& rng) {
    L::MapWeights candidate = base;
    if (candidate.move_w.empty()) return candidate;
    std::uniform_int_distribution<std::size_t> pick_idx(
        0, candidate.move_w.size() - 1);
    std::uniform_int_distribution<int> pick_delta(-opt.penalty, opt.penalty);
    std::uniform_int_distribution<int> pick_mode(0, 1);

    for (int i = 0; i < opt.perturb_count; ++i) {
        if (pick_mode(rng) == 0) {
            const std::size_t idx = pick_idx(rng);
            int delta = pick_delta(rng);
            if (delta == 0) delta = 1;
            candidate.move_w[idx] =
                std::max(1, std::min(opt.max_weight, candidate.move_w[idx] + delta));
        } else {
            const std::size_t a = pick_idx(rng);
            const std::size_t b = pick_idx(rng);
            std::swap(candidate.move_w[a], candidate.move_w[b]);
        }
    }
    return candidate;
}

EvalResult evaluate_candidate(const Options& opt, const L::Grid& grid,
                              const L::MapWeights& weights, int eval_id) {
    fs::create_directories(opt.workdir);
    const fs::path cand_w = fs::path(opt.workdir) /
                            ("candidate_" + std::to_string(eval_id) + ".w");
    const fs::path result_json = fs::path(opt.workdir) /
                                 ("candidate_" + std::to_string(eval_id) + ".json");
    const fs::path usage_txt = fs::path(opt.workdir) /
                               ("candidate_" + std::to_string(eval_id) + ".usage");
    const fs::path log_txt = fs::path(opt.workdir) /
                             ("candidate_" + std::to_string(eval_id) + ".log");
    EvalResult eval;
    eval.eval_id = eval_id;
    std::string env_prefix;
    if (opt.consumer == "static") {
        const auto field =
            LorrGgSolver::weights_to_base_field(weights, grid.cells());
        const auto saved = LorrGgSolver::save_static_candidate(
            cand_w.string(), grid.rows, grid.cols, field);
        if (!saved.ok) {
            std::cerr << "[GG_SOLVER eval=" << eval_id
                      << " save_error=" << saved.error << "]\n";
            return eval;
        }
        env_prefix = "LORR_STATIC_GUIDE=on LORR_STATIC_GUIDE_FILE=" +
                     shell_quote(cand_w.string()) +
                     " LORR_STATIC_GUIDE_LAMBDA=" +
                     std::to_string(opt.lambda_pct);
    } else {
        weights.save(cand_w.string(), grid);
        env_prefix = "LORR_WLNS=on LORR_WLNS_W_FILE=" +
                     shell_quote(cand_w.string());
    }

    const std::string command =
        env_prefix +
        " LORR_GG_USAGE_FILE=" + shell_quote(usage_txt.string()) + " " +
        shell_quote(opt.simulator) + " --inputFile " + shell_quote(opt.input) +
        " -o " + shell_quote(result_json.string()) + " --simulationTime " +
        std::to_string(opt.ticks) + " -c 3 > " + shell_quote(log_txt.string()) +
        " 2>&1";

    const int rc = std::system(command.c_str());
    if (rc != 0) {
        std::cerr << "[GG_SOLVER eval=" << eval_id << " rc=" << rc
                  << " log=" << log_txt.string() << "]\n";
        return eval;
    }
    if (opt.consumer == "static" &&
        !LorrGgSolver::log_reports_guide_load_ok(
            LorrGgSolver::read_text_file(log_txt.string()))) {
        // Fail closed: a candidate the production loader did not accept must
        // never be scored (an unengaged arm is indistinguishable from null).
        std::cerr << "[GG_SOLVER eval=" << eval_id
                  << " engagement=fail log=" << log_txt.string() << "]\n";
        return eval;
    }
    eval.tasks = LorrGgSolver::read_num_task_finished(result_json.string());
    eval.usage_sum_squares =
        LorrGgSolver::read_usage_sum_squares(usage_txt.string());
    eval.score = LorrGgSolver::full_score(eval.tasks, eval.usage_sum_squares,
                                          grid.cells(), opt.ticks);
    eval.ok = true;
    return eval;
}

void save_best(const Options& opt, const L::Grid& grid, SharedBest& best) {
    const fs::path output_parent = fs::path(opt.output).parent_path();
    if (!output_parent.empty()) {
        fs::create_directories(output_parent);
    }
    if (opt.consumer == "static") {
        // The pinnable deliverable is the LORRW001 artifact; the MapWeights
        // sidecar exists only so --init can resume the SA state.
        const auto field =
            LorrGgSolver::weights_to_base_field(best.weights, grid.cells());
        const auto saved = LorrGgSolver::save_static_candidate(
            opt.output, grid.rows, grid.cols, field);
        if (!saved.ok) {
            std::cerr << "[GG_SOLVER save_best error=" << saved.error << "]\n";
        }
        best.weights.save(opt.output + ".mapw", grid);
        return;
    }
    best.weights.save(opt.output, grid);
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options opt = parse_options(argc, argv);
        const L::Grid grid = load_grid_from_input(opt.input);
        const L::MapWeights init = initial_weights(opt, grid);

        SharedBest best;
        best.weights = init;
        const EvalResult init_eval = evaluate_candidate(opt, grid, init, 0);
        if (!init_eval.ok) throw std::runtime_error("initial evaluation failed");
        best.score = init_eval.score;
        best.tasks = init_eval.tasks;
        best.usage_sum_squares = init_eval.usage_sum_squares;
        best.eval_id = 0;
        save_best(opt, grid, best);

        std::cerr << "[GG_SOLVER init eval=0 score=" << best.score
                  << " tasks=" << best.tasks
                  << " usage2=" << best.usage_sum_squares
                  << " out=" << opt.output << "]\n";

        std::atomic<int> next_eval{1};
        std::vector<std::thread> workers;
        for (int tid = 0; tid < opt.threads; ++tid) {
            workers.emplace_back([&, tid] {
                std::mt19937 rng(opt.seed + 1000003u * static_cast<std::uint32_t>(tid + 1));
                L::MapWeights current = init;
                double current_score = init_eval.score;
                std::uniform_real_distribution<double> unit(0.0, 1.0);
                while (true) {
                    const int eval_id = next_eval.fetch_add(1);
                    if (eval_id > opt.iterations) break;
                    L::MapWeights candidate = mutate_weights(current, opt, rng);
                    const EvalResult eval =
                        evaluate_candidate(opt, grid, candidate, eval_id);
                    if (!eval.ok) continue;

                    double best_score_snapshot = 0.0;
                    bool improved_global = false;
                    {
                        std::lock_guard<std::mutex> lock(best.mutex);
                        best_score_snapshot = best.score;
                        if (eval.score > best.score) {
                            best.score = eval.score;
                            best.tasks = eval.tasks;
                            best.usage_sum_squares = eval.usage_sum_squares;
                            best.eval_id = eval.eval_id;
                            best.weights = candidate;
                            save_best(opt, grid, best);
                            improved_global = true;
                        }
                    }

                    const double accept_p =
                        LorrGgSolver::nms_accept_probability(best_score_snapshot,
                                                             eval.score);
                    if (eval.score >= current_score || unit(rng) < accept_p) {
                        current = std::move(candidate);
                        current_score = eval.score;
                    }
                    std::cerr << "[GG_SOLVER eval=" << eval_id
                              << " tid=" << tid
                              << " score=" << eval.score
                              << " tasks=" << eval.tasks
                              << " usage2=" << eval.usage_sum_squares
                              << " accept_p=" << accept_p
                              << " best=" << (improved_global ? 1 : 0) << "]\n";
                }
            });
        }
        for (std::thread& worker : workers) worker.join();

        std::lock_guard<std::mutex> lock(best.mutex);
        std::cerr << "[GG_SOLVER done best_eval=" << best.eval_id
                  << " score=" << best.score
                  << " tasks=" << best.tasks
                  << " usage2=" << best.usage_sum_squares
                  << " out=" << opt.output << "]\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "gg_solver: " << e.what() << "\n";
        return 1;
    }
}
