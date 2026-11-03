#include "game/planner.hpp"
#include <cstdlib>
#include <string>

namespace game {

bool handles(SharedEnvironment* env) {
    if (std::getenv("GAME_OFF")) return false;
    if (env == nullptr) return false;
    const std::string& n = env->map_name;
    if (n.find("orz")  != std::string::npos) return true;
    if (n.find("game") != std::string::npos) return true;
    return false;
}

}
