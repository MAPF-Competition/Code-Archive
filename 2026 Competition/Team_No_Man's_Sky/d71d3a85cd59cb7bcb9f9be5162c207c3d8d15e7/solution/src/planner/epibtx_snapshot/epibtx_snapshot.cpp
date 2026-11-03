#include <planner/epibtx_snapshot/epibtx_snapshot.hpp>

#include <environment/graph.hpp>
#include <environment/graph_guidance.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/position.hpp>
#include <planner/epibt/operations.hpp>
#include <planner/epibt/operations_map.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>
#include <utils/time.hpp>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

#if defined(__APPLE__)
#include <crt_externs.h>
#else
extern char **environ;
#endif


namespace straple {

namespace {

using json = nlohmann::json;

char **snapshot_environ() {
#if defined(__APPLE__)
    return *_NSGetEnviron();
#else
    return environ;
#endif
}

[[nodiscard]] bool env_truthy(const char *value) {
    return value != nullptr && value[0] != '\0' && !(value[0] == '0' && value[1] == '\0');
}

[[nodiscard]] std::vector<std::pair<std::string, std::string>> capture_lorr_env() {
    std::vector<std::pair<std::string, std::string>> out;
    char **env = snapshot_environ();
    if (env == nullptr) {
        return out;
    }
    for (char **entry = env; *entry != nullptr; entry++) {
        const std::string_view item(*entry);
        if (item.rfind("LORR", 0) != 0) {
            continue;
        }
        const auto eq = item.find('=');
        if (eq == std::string_view::npos) {
            continue;
        }
        // Dump-флаги в replay не нужны — не сохраняем.
        const std::string_view key = item.substr(0, eq);
        if (key.rfind("LORR_EPIBTX_SNAPSHOT", 0) == 0) {
            continue;
        }
        out.emplace_back(std::string(key), std::string(item.substr(eq + 1)));
    }
    std::sort(out.begin(), out.end());
    return out;
}

[[nodiscard]] std::string snapshot_dir() {
    const char *dir_env = std::getenv("LORR_EPIBTX_SNAPSHOT_DIR");
    return (dir_env != nullptr && dir_env[0] != '\0') ? dir_env : "agents_snapshots";
}

void write_env_json_once(const std::string &dir, const Robots &robots, const char *planner_type) {
    const std::string path = dir + "/env.json";
    if (std::filesystem::exists(path)) {
        return;
    }
    const Map &map = get_map();
    const uint32_t rows = map.get_rows();
    const uint32_t cols = map.get_cols();

    std::vector<int> grid;
    grid.reserve(static_cast<size_t>(rows) * cols);
    for (uint32_t r = 0; r < rows; r++) {
        for (uint32_t c = 0; c < cols; c++) {
            grid.push_back(map.is_free(r * cols + c + 1) ? 0 : 1);
        }
    }
    std::ostringstream gg_stream;
    gg_stream << get_gg();

    json j;
    j["format_version"] = kEpibtxSnapshotFormatVersion;
    j["planner_type"] = planner_type;
    j["map_type"] = map_type_to_string(get_map_type());
    j["rows"] = static_cast<int>(rows);
    j["cols"] = static_cast<int>(cols);
    j["map"] = grid;
    j["guidance_enabled"] = (get_config().guidance.type != GraphGuidanceType::DISABLE);
    j["gg"] = gg_stream.str();
    j["num_agents"] = static_cast<int>(robots.size());

    json env_obj = json::object();
    for (const auto &kv : capture_lorr_env()) {
        env_obj[kv.first] = kv.second;
    }
    j["env"] = std::move(env_obj);

    std::ofstream out(path);
    if (!out) {
        LOG(PLAN, ERROR, "[epibtx_snapshot] failed to write env.json: '", path, "'");
        return;
    }
    out << j.dump();
    out.flush();
    LOG(PLAN, DEBUG, "[epibtx_snapshot] wrote env.json (map ", rows, "x", cols,
        ", ", robots.size(), " agents) -> '", path, "'");
}

} // namespace

bool epibtx_snapshot_dump_enabled() {
    static const bool enabled = env_truthy(std::getenv("LORR_EPIBTX_SNAPSHOT_DUMP"));
    return enabled;
}

bool epibtx_snapshot_should_dump(int tick) {
    static const std::vector<int> explicit_ticks = [] {
        std::vector<int> ticks;
        const char *raw = std::getenv("LORR_EPIBTX_SNAPSHOT_TICKS");
        if (raw == nullptr || raw[0] == '\0') {
            return ticks;
        }
        std::stringstream stream(raw);
        std::string token;
        while (std::getline(stream, token, ',')) {
            if (!token.empty()) {
                ticks.push_back(std::atoi(token.c_str()));
            }
        }
        return ticks;
    }();
    static const int every = [] {
        const char *raw = std::getenv("LORR_EPIBTX_SNAPSHOT_EVERY");
        const int value = (raw != nullptr && raw[0] != '\0') ? std::atoi(raw) : 50;
        return value > 0 ? value : 50;
    }();
    static const int max_files = [] {
        const char *raw = std::getenv("LORR_EPIBTX_SNAPSHOT_MAX");
        const int value = (raw != nullptr && raw[0] != '\0') ? std::atoi(raw) : 50;
        return value > 0 ? value : 50;
    }();
    static int dumped = 0;
    static long long last_bucket = -1;

    if (dumped >= max_files) {
        return false;
    }
    bool match = false;
    if (!explicit_ticks.empty()) {
        match = std::find(explicit_ticks.begin(), explicit_ticks.end(), tick) != explicit_ticks.end();
    } else {
        // Bucket-семантика «каждые EVERY тиков»: один снимок на EVERY-тиковое окно
        // (первый solve в окне). В STEP mode солвер зовётся не каждый тик.
        const long long bucket = static_cast<long long>(tick) / every;
        if (bucket != last_bucket) {
            last_bucket = bucket;
            match = true;
        }
    }
    if (match) {
        dumped++;
        return true;
    }
    return false;
}

void epibtx_dump_snapshot(const Robots &robots, int tick, long long budget_ms,
                          double ref_score, const char *planner_type) {
    if (get_map().get_rows() == 0 || get_map().get_cols() == 0) {
        return;
    }
    const std::string dir = snapshot_dir();
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);

    write_env_json_once(dir, robots, planner_type);

    json j;
    j["tick"] = tick;
    j["budget_ms"] = budget_ms;
    j["ref_score"] = ref_score;
    json robots_arr = json::array();
    for (uint32_t r = 0; r < robots.size(); r++) {
        const Robot &rb = robots[r];
        json jr;
        jr["cell"] = rb.pos.get_pos();
        jr["dir"] = rb.pos.get_dir();
        jr["task_id"] = rb.task_id;
        jr["target"] = rb.target;
        jr["targets"] = rb.targets;
        jr["task_opened"] = rb.task_opened;
        jr["priority"] = rb.priority;
        jr["move_phase"] = static_cast<int>(rb.move_phase);
        jr["primitive_progress"] = static_cast<int>(rb.primitive_progress);
        jr["primitive_duration"] = static_cast<int>(rb.primitive_duration);
        jr["in_delay"] = rb.in_delay;
        jr["delay_prefix_ticks"] = static_cast<int>(rb.delay_prefix_ticks);
        robots_arr.push_back(std::move(jr));
    }
    j["robots"] = std::move(robots_arr);

    const std::string path = dir + "/snap_t" + std::to_string(tick) + ".json";
    std::ofstream out(path);
    if (!out) {
        LOG(PLAN, ERROR, "[epibtx_snapshot] failed to open '", path, "' for writing");
        return;
    }
    out << j.dump();
    out.flush();
    LOG(PLAN, DEBUG, "[epibtx_snapshot] dumped tick=", tick, " n=", robots.size(),
        " ref_score=", ref_score, " -> '", path, "'");
}

EpibtxEnv epibtx_load_env(const std::string &path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("epibtx_load_env: cannot open '" + path + "'");
    }
    json j;
    in >> j;
    EpibtxEnv env;
    env.format_version = j.value("format_version", kEpibtxSnapshotFormatVersion);
    env.planner_type = j.value("planner_type", std::string("EPIBTX"));
    env.map_type = j.at("map_type").get<std::string>();
    env.rows = j.at("rows").get<int>();
    env.cols = j.at("cols").get<int>();
    env.map = j.at("map").get<std::vector<int>>();
    env.guidance_enabled = j.value("guidance_enabled", false);
    env.gg = j.value("gg", std::string());
    env.num_agents = j.value("num_agents", 0);
    if (j.contains("env")) {
        for (auto it = j["env"].begin(); it != j["env"].end(); ++it) {
            env.env.emplace_back(it.key(), it.value().get<std::string>());
        }
    }
    return env;
}

EpibtxTick epibtx_load_tick(const std::string &path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("epibtx_load_tick: cannot open '" + path + "'");
    }
    json j;
    in >> j;
    EpibtxTick tick;
    tick.tick = j.value("tick", 0);
    tick.budget_ms = j.value("budget_ms", 0LL);
    tick.ref_score = j.value("ref_score", 0.0);
    for (const auto &jr : j.at("robots")) {
        SnapshotRobot sr;
        sr.cell = jr.at("cell").get<uint32_t>();
        sr.dir = jr.at("dir").get<uint32_t>();
        sr.task_id = jr.value("task_id", static_cast<uint32_t>(-1));
        sr.target = jr.at("target").get<uint32_t>();
        sr.targets = jr.value("targets", std::vector<uint32_t>{});
        sr.task_opened = jr.value("task_opened", false);
        sr.priority = jr.value("priority", static_cast<uint32_t>(-1));
        sr.move_phase = jr.value("move_phase", 3);
        sr.primitive_progress = jr.value("primitive_progress", 0);
        sr.primitive_duration = jr.value("primitive_duration", 0);
        sr.in_delay = jr.value("in_delay", false);
        sr.delay_prefix_ticks = jr.value("delay_prefix_ticks", 0);
        tick.robots.push_back(std::move(sr));
    }
    return tick;
}

void epibtx_rebuild_globals(const EpibtxEnv &env) {
    get_map_type() = string_to_map_type(env.map_type);
    get_map().load_from_lorr_grid(env.rows, env.cols, env.map);

    GraphGuidance gg;
    if (!env.gg.empty()) {
        std::istringstream gg_stream(env.gg);
        gg_stream >> gg;
    } else {
        gg = GraphGuidance(static_cast<uint32_t>(env.rows), static_cast<uint32_t>(env.cols));
    }
    get_gg() = std::move(gg);

    get_graph() = Graph(get_map(), get_gg());
    init_hm(get_graph(), 0);
    init_operations();
}

void epibtx_sync_targets(const std::vector<uint32_t> &targets) {
    const uint32_t map_size = get_map().get_size();
    std::vector<uint32_t> active;
    active.reserve(targets.size());
    for (const uint32_t t : targets) {
        if (t != 0 && t < map_size) {
            active.push_back(t);
        }
    }
    std::sort(active.begin(), active.end());
    active.erase(std::unique(active.begin(), active.end()), active.end());
    get_hm().sync_targets(active, TimePoint::max());
}

void epibtx_fill_robots(const EpibtxTick &tick, Robots &robots) {
    for (uint32_t r = 0; r < robots.size() && r < tick.robots.size(); r++) {
        const SnapshotRobot &sr = tick.robots[r];
        Robot &rb = robots[r];
        rb.pos = Position(sr.cell, sr.dir);
        rb.node = get_graph().get_node(rb.pos);
        rb.task_id = sr.task_id;
        rb.target = sr.target;
        rb.targets = sr.targets;
        rb.task_opened = sr.task_opened;
        rb.priority = sr.priority;
        rb.move_phase = static_cast<ActionType>(sr.move_phase);
        rb.primitive_progress = static_cast<int16_t>(sr.primitive_progress);
        rb.primitive_duration = static_cast<int16_t>(sr.primitive_duration);
        rb.in_delay = sr.in_delay;
        rb.delay_prefix_ticks = static_cast<int16_t>(sr.delay_prefix_ticks);
    }
}

} // namespace straple
