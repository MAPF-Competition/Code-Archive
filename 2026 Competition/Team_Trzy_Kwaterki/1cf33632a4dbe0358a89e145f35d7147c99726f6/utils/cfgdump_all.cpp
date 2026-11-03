// Standalone per-map config resolver — dumps exactly what each eval map will run,
// for both tracks, without launching a sim. Build+run on the farm to verify the
// per-map files resolve to the intended bakes. Not part of the planner binary.
//   g++ -std=c++17 -Iinc -Imy_planner utils/cfgdump_all.cpp my_planner/lever_config.cpp -o /tmp/cfgdump
#include "lever_config.h"
#include <cstdio>
#include <string>
#include <vector>

struct M { const char* map; int agents; int trav; };

int main() {
    // eval "A" agent counts; trav only matters for frac_trav (warehouse = 38643).
    std::vector<M> maps = {
        {"maze-32-32-2",                50,    1000},
        {"room-64-64-16",               200,   3232},
        {"random-64-64-10",             1500,  3270},
        {"Boston_0_256",                2000,  47540},
        {"orz900d",                     4000,  96603},
        {"warehouse_long_corridor_large", 10000, 38643},
        {"scene_mp_2p_01",              10000, 3439960},
    };
    for (const char* track : {"combined", "sched"}) {
        for (const auto& m : maps) {
            lever_config::load(m.map, m.agents, m.trav, track);
            std::printf("\n===== %s  agents=%d  track=%s =====\n", m.map, m.agents, track);
            std::printf("loaded: %s\n", lever_config::loaded_path().c_str());
            std::printf("%s\n", lever_config::dump_json().c_str());
        }
    }
    return 0;
}
