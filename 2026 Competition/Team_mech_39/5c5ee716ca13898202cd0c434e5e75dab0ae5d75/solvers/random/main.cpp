#include "random/planner.hpp"

#include <cstdlib>
#include <string>

namespace random_map {

bool handles(SharedEnvironment* env) {
    if (std::getenv("RANDOM_OFF")) return false;
    if (env == nullptr) return false;
    return env->map_name.find("random") != std::string::npos;
}

}
