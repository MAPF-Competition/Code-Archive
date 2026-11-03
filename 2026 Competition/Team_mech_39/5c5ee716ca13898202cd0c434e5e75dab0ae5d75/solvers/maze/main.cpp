#include "maze/planner.hpp"

#include <cstdlib>
#include <string>

namespace maze {

bool handles(SharedEnvironment* env) {
    if (std::getenv("MAZE_OFF")) return false;
    if (env == nullptr) return false;
    const std::string& n = env->map_name;
    return n.find("maze") != std::string::npos;
}

}
