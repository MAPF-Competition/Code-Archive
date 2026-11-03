// Static per-cell lane scores loader. See lanes.h for the design.

#include "lanes.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace DefaultPlanner {
namespace lanes {

namespace {

std::vector<std::uint32_t> g_scores;
std::vector<std::uint8_t>  g_dirs;
std::string                g_loaded_for;  // map name we currently have

// Strip directory + ".map" extension from a map name. The map_name field
// from the kit is the file basename (e.g. "Boston_0_256.map"); we trim
// the extension to derive the data filename.
std::string base_name(const std::string& mn) {
    auto slash = mn.find_last_of('/');
    std::string s = (slash == std::string::npos) ? mn : mn.substr(slash + 1);
    auto dot = s.find_last_of('.');
    if (dot != std::string::npos) s = s.substr(0, dot);
    return s;
}

// Try a few candidate paths for the data file. Different working dirs
// (contest evaluator vs local) need different resolutions.
bool try_load(const std::string& path,
              std::uint32_t* rows_out,
              std::uint32_t* cols_out,
              std::vector<std::uint32_t>* scores_out)
{
    std::ifstream f(path, std::ios::binary);
    if (!f.good()) return false;
    std::uint32_t rows = 0, cols = 0, count = 0;
    f.read(reinterpret_cast<char*>(&rows),  sizeof(rows));
    f.read(reinterpret_cast<char*>(&cols),  sizeof(cols));
    f.read(reinterpret_cast<char*>(&count), sizeof(count));
    if (!f.good() || count != rows * cols) return false;
    scores_out->assign(count, 0);
    f.read(reinterpret_cast<char*>(scores_out->data()),
           sizeof(std::uint32_t) * count);
    if (!f.good()) return false;
    *rows_out = rows;
    *cols_out = cols;
    return true;
}

}  // anonymous namespace

// Load uint8 dir data: same header (rows, cols, count) followed by
// count bytes.
bool try_load_dirs(const std::string& path,
                   std::uint32_t* rows_out,
                   std::uint32_t* cols_out,
                   std::vector<std::uint8_t>* dirs_out)
{
    std::ifstream f(path, std::ios::binary);
    if (!f.good()) return false;
    std::uint32_t rows = 0, cols = 0, count = 0;
    f.read(reinterpret_cast<char*>(&rows),  sizeof(rows));
    f.read(reinterpret_cast<char*>(&cols),  sizeof(cols));
    f.read(reinterpret_cast<char*>(&count), sizeof(count));
    if (!f.good() || count != rows * cols) return false;
    dirs_out->assign(count, 0);
    f.read(reinterpret_cast<char*>(dirs_out->data()), count);
    if (!f.good()) return false;
    *rows_out = rows;
    *cols_out = cols;
    return true;
}

void load_for_map(const SharedEnvironment* env) {
    const std::string mn = base_name(env->map_name);
    if (g_loaded_for == mn) return;  // already loaded
    g_loaded_for = mn;
    g_scores.clear();
    g_dirs.clear();

    std::uint32_t rows = 0, cols = 0;
    std::vector<std::uint32_t> scratch;

    // Lane scores
    const std::string lane_candidates[] = {
        "default_planner/lane_data/" + mn + ".lanes",
        "lane_data/" + mn + ".lanes",
        "./default_planner/lane_data/" + mn + ".lanes",
    };
    for (const auto& p : lane_candidates) {
        if (try_load(p, &rows, &cols, &scratch)) {
            if ((int)rows == (int)env->map.size() / env->cols &&
                (int)cols == env->cols) {
                g_scores = std::move(scratch);
                std::fprintf(stderr,
                             "[lanes] loaded %zu cells from %s\n",
                             g_scores.size(), p.c_str());
                break;
            }
        }
    }

    // Direction map
    std::vector<std::uint8_t> dirs_scratch;
    const std::string dirs_candidates[] = {
        "default_planner/lane_data/" + mn + ".dirs",
        "lane_data/" + mn + ".dirs",
        "./default_planner/lane_data/" + mn + ".dirs",
    };
    for (const auto& p : dirs_candidates) {
        if (try_load_dirs(p, &rows, &cols, &dirs_scratch)) {
            if ((int)rows == (int)env->map.size() / env->cols &&
                (int)cols == env->cols) {
                g_dirs = std::move(dirs_scratch);
                std::fprintf(stderr,
                             "[lanes] loaded %zu directions from %s\n",
                             g_dirs.size(), p.c_str());
                break;
            }
        }
    }

    if (g_scores.empty() && g_dirs.empty()) {
        std::fprintf(stderr, "[lanes] no data for map %s\n", mn.c_str());
    }
}

int score(int cell) {
    if (g_scores.empty() || cell < 0 || cell >= (int)g_scores.size()) return 0;
    return (int)g_scores[cell];
}

bool available() {
    return !g_scores.empty();
}

int preferred_dir(int cell) {
    if (g_dirs.empty() || cell < 0 || cell >= (int)g_dirs.size()) return DIR_NONE;
    return (int)g_dirs[cell];
}

bool dirs_available() {
    return !g_dirs.empty();
}

}  // namespace lanes
}  // namespace DefaultPlanner
