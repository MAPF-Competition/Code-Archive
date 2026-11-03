#include "city/planner.hpp"

#include <cstdlib>
#include <string>
#include <algorithm>
#include <cctype>

namespace city_map {

bool handles(SharedEnvironment* env) {
    if (std::getenv("CITY_OFF")) return false;
    if (env == nullptr) return false;

    std::string n = env->map_name;
    std::transform(n.begin(), n.end(), n.begin(), [](unsigned char c){ return (char)std::tolower(c); });
    if (n.find("boston") != std::string::npos) return true;
    if (n.find("city")   != std::string::npos) return true;
    return false;
}

}
