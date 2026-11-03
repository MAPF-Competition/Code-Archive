#include "lever_config.h"

#include <cstdlib>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <vector>
#include <sys/stat.h>
#include <unistd.h>

#include "nlohmann/json.hpp"

// POSIX path handling (no <filesystem>) so this builds on g++-7 (polimi farm) as
// well as g++-13 (mevspace) and the eval toolchain.
using json = nlohmann::json;

namespace lever_config {
namespace {

struct Entry {
    json value;          // resolved scalar (number / bool / string)
    const char* source;  // "map" | "default" | "env(at get)"
};

std::map<std::string, Entry> g_cfg;     // resolved key -> value
int g_num_agents = 0;
int g_traversable = 0;
std::string g_loaded_path;

// ---- path resolution ----------------------------------------------------
std::string exe_dir() {
    char buf[4096];
    ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0) return "";
    buf[n] = '\0';
    std::string p(buf);
    auto s = p.find_last_of('/');
    return s == std::string::npos ? "" : p.substr(0, s);
}

bool path_exists(const std::string& p) {
    struct stat st;
    return ::stat(p.c_str(), &st) == 0;
}

std::string config_dir() {
    if (const char* d = getenv("LORR_CONFIG_DIR")) {
        if (*d) return std::string(d);
    }
    std::string ed = exe_dir();
    std::vector<std::string> cands = { "config/maps" };           // CWD/config/maps
    if (!ed.empty()) {
        cands.push_back(ed + "/config/maps");                     // alongside binary
        cands.push_back(ed + "/../config/maps");                  // repo-root/config (binary in build/)
    }
    for (const auto& c : cands)
        if (path_exists(c)) return c;
    return cands.front();   // report the canonical one even if missing (load() logs)
}

std::string map_stem(const std::string& map_name) {
    std::string s = map_name;
    auto slash = s.find_last_of('/');
    if (slash != std::string::npos) s = s.substr(slash + 1);
    auto dot = s.rfind(".map");
    if (dot != std::string::npos && dot == s.size() - 4) s = s.substr(0, dot);
    return s;
}

// ---- conditional resolution ---------------------------------------------
// scalar -> itself; object -> resolved scalar using fleet size / traversable.
json resolve(const json& v) {
    if (!v.is_object()) return v;
    if (v.contains("when_agents_gte")) {
        int thr = v.at("when_agents_gte").get<int>();
        const json& hit = v.contains("value") ? v.at("value") : json(0);
        const json& els = v.contains("else") ? v.at("else") : json(0);
        return g_num_agents >= thr ? resolve(hit) : resolve(els);
    }
    if (v.contains("frac")) {
        double f = v.at("frac").get<double>();
        long val = std::lround(f * g_num_agents);
        if (v.contains("min")) val = std::max<long>(val, v.at("min").get<long>());
        if (v.contains("max")) val = std::min<long>(val, v.at("max").get<long>());
        return json(static_cast<long long>(val));
    }
    if (v.contains("frac_trav")) {
        double f = v.at("frac_trav").get<double>();
        return json(static_cast<long long>(std::lround(f * g_traversable)));
    }
    // unknown object shape: pass through (dump will show it)
    return v;
}

void overlay(const json& obj, const std::string& track, const char* src) {
    if (!obj.is_object()) return;
    for (auto it = obj.begin(); it != obj.end(); ++it) {
        if (it.key() == "track_overrides") continue;
        g_cfg[it.key()] = Entry{resolve(it.value()), src};
    }
    if (obj.contains("track_overrides")) {
        const json& to = obj.at("track_overrides");
        if (to.is_object() && to.contains(track)) {
            const json& tb = to.at(track);
            for (auto it = tb.begin(); it != tb.end(); ++it)
                g_cfg[it.key()] = Entry{resolve(it.value()), src};
        }
    }
}

json load_file(const std::string& p) {
    std::ifstream f(p);
    if (!f) return json::object();
    // allow // and /* */ comments so per-map files can be self-documenting.
    try { return json::parse(f, nullptr, /*allow_exceptions=*/true, /*ignore_comments=*/true); }
    catch (const std::exception& e) {
        std::cerr << "[lever_config] PARSE ERROR " << p << ": " << e.what() << "\n";
        return json::object();
    }
}

}  // namespace

void load(const std::string& map_name, int num_agents, int traversable,
          const std::string& track) {
    g_cfg.clear();
    g_num_agents = num_agents;
    g_traversable = traversable;
    g_loaded_path.clear();

    std::string dir = config_dir();
    std::string def_path = dir + "/default.json";
    json def = load_file(def_path);
    if (def.empty())
        std::cerr << "[lever_config] WARNING: no/empty " << def_path
                  << " — every get_* will report MISSING unless env-set\n";
    overlay(def, track, "default");

    std::string mf = dir + "/" + map_stem(map_name) + ".json";
    if (path_exists(mf)) {
        overlay(load_file(mf), track, "map");
        g_loaded_path = mf;
    } else {
        std::cerr << "[lever_config] no per-map file for '" << map_name
                  << "' (" << mf << ") — using default.json baseline\n";
    }

    if (getenv("LORR_CONFIG_DUMP"))
        std::cerr << "[lever_config] map=" << map_stem(map_name) << " track=" << track
                  << " agents=" << num_agents << " trav=" << traversable << "\n"
                  << dump_json() << "\n";
}

bool has(const char* key) {
    return getenv(key) != nullptr || g_cfg.count(key) != 0;
}

// env always wins (farm A/B); else resolved file value; else MISSING -> 0/""/false.
int get_int(const char* key) {
    if (const char* v = getenv(key)) return std::atoi(v);
    auto it = g_cfg.find(key);
    if (it == g_cfg.end()) { std::cerr << "[lever_config] MISSING int key " << key << "\n"; return 0; }
    const json& j = it->second.value;
    if (j.is_string()) return std::atoi(j.get<std::string>().c_str());
    if (j.is_boolean()) return j.get<bool>() ? 1 : 0;
    return j.is_number() ? static_cast<int>(std::llround(j.get<double>())) : 0;
}

double get_double(const char* key) {
    if (const char* v = getenv(key)) return std::atof(v);
    auto it = g_cfg.find(key);
    if (it == g_cfg.end()) { std::cerr << "[lever_config] MISSING double key " << key << "\n"; return 0.0; }
    const json& j = it->second.value;
    if (j.is_string()) return std::atof(j.get<std::string>().c_str());
    return j.is_number() ? j.get<double>() : 0.0;
}

bool get_bool(const char* key) {
    return get_int(key) != 0;
}

std::string get_str(const char* key) {
    if (const char* v = getenv(key)) return std::string(v);
    auto it = g_cfg.find(key);
    if (it == g_cfg.end()) { std::cerr << "[lever_config] MISSING str key " << key << "\n"; return ""; }
    const json& j = it->second.value;
    if (j.is_string()) return j.get<std::string>();
    return j.dump();
}

std::string dump_json() {
    json out = json::object();
    for (const auto& kv : g_cfg)
        out[kv.first] = {{"value", kv.second.value}, {"source", kv.second.source}};
    return out.dump(2);
}

const std::string& loaded_path() { return g_loaded_path; }

}  // namespace lever_config
