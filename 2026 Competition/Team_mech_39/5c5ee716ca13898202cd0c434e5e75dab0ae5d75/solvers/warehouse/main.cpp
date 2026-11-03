#include "warehouse/planner.hpp"

#include <cstdlib>
#include <string>

namespace warehouse {

bool handles(SharedEnvironment* env) {
    if (std::getenv("WAREHOUSE_OFF")) return false;
    if (env == nullptr) return false;
    const std::string& n = env->map_name;
    return (n.find("warehouse") != std::string::npos) ||
           (n.find("sortation") != std::string::npos) ||
           (n.find("fulfill")   != std::string::npos);
}

}
