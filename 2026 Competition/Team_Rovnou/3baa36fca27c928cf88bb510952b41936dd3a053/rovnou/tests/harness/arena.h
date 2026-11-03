#pragma once
#include <deque>
#include <sstream>
#include <string>
#include <vector>

#include "../../core/grid.h"
#include "../../core/oracle.h"
#include "../../sim/microsim.h"

namespace rovnou::test {

struct ArenaEpisode {
    Grid grid;
    Oracle oracle;
    std::vector<Cell> starts;
    std::deque<std::deque<Cell>> tasks;
    long long work_limit = 4000;
};

inline ArenaEpisode make_corridor_episode() {
    ArenaEpisode episode;
    Grid::parse("type o\nheight 1\nwidth 7\nmap\n.......\n", episode.grid);
    episode.oracle.build(episode.grid, 1);
    episode.starts = {0};
    episode.tasks.push_back(std::deque<Cell>{3, 6});
    return episode;
}

inline std::string run_action_log(const ArenaEpisode& episode, int ticks) {
    MicroSim sim(episode.grid, episode.oracle, episode.starts, episode.tasks,
                 episode.work_limit);
    std::ostringstream out;
    for (int tick = 0; tick < ticks; ++tick) {
        out << "tick=" << tick;
        for (size_t agent = 0; agent < sim.pos.size(); ++agent) {
            out << " a" << agent << "=" << sim.pos[agent];
        }
        out << " done=" << sim.completed_tasks << "\n";
        sim.tick();
    }
    out << "completed_tasks=" << sim.completed_tasks << "\n";
    out << "completed_errands=" << sim.completed_errands << "\n";
    return out.str();
}

}  // namespace rovnou::test
