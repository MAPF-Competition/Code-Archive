#include "room/planner.hpp"

#include <cstdlib>
#include <string>
#include <algorithm>
#include <cctype>

namespace room {

bool handles(SharedEnvironment* env) {
    if (std::getenv("ROOM_OFF")) return false;
    if (env == nullptr) return false;
    {
        std::string nm = env->map_name;
        std::transform(nm.begin(), nm.end(), nm.begin(), [](unsigned char c){ return (char)std::tolower(c); });
        if (nm.find("room") != std::string::npos) return true;
    }
    const int R = env->rows, C = env->cols;
    const long NL = (long)R * (long)C;
    if (R < 8 || C < 8 || (long)env->map.size() != NL) return false;

    long freec = 0;
    for (long i = 0; i < NL; i++) if (env->map[i] == 0) freec++;
    if ((double)freec < 0.80 * (double)NL) return false;

    int wall_rows = 0, wall_cols = 0;
    for (int r = 1; r < R - 1; r++) {
        int w = 0; for (int c = 0; c < C; c++) if (env->map[(long)r * C + c] != 0) w++;
        if (w * 2 >= C) wall_rows++;
    }
    for (int c = 1; c < C - 1; c++) {
        int w = 0; for (int r = 0; r < R; r++) if (env->map[(long)r * C + c] != 0) w++;
        if (w * 2 >= R) wall_cols++;
    }
    return wall_rows >= 2 && wall_cols >= 2;
}

}
