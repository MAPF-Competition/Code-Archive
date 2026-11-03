#include "iron/planner.hpp"
#include <cstdlib>
#include <string>
#include <algorithm>
#include <cctype>

namespace iron {

bool handles(SharedEnvironment* env) {
    if (getenv("IRON_OFF")) return false;
    if (env == nullptr) return false;
    std::string n = env->map_name;
    std::transform(n.begin(), n.end(), n.begin(), [](unsigned char c){ return (char)std::tolower(c); });
    if (n.find("iron") != std::string::npos) return true;
    if (n.find("scene_mp") != std::string::npos) return true;
    if (n.find("scene mp") != std::string::npos) return true;
    if (n.find("harvest") != std::string::npos) return true;

    if ((long long)env->rows * (long long)env->cols > 1000000LL) return true;
    return false;
}

}
