#pragma once

#include <algorithm>
#include <cstdint>
#include <random>
#include <vector>

#include "path_table.h"

namespace DPFork {
namespace WLns {

class NeighborGenerator {
   public:
    std::vector<int> select(const std::vector<int>& movable,
                            const std::vector<Path>& paths,
                            const PathTable& table, int neighbor_size,
                            std::mt19937& rng, bool have_conf) const {
        const int k = std::min(neighbor_size, static_cast<int>(movable.size()));
        std::vector<int> nbhd;
        if (k <= 0) return nbhd;
        std::vector<std::uint8_t> in(paths.size(), 0);

        if (have_conf) {
            int seed = movable[0];
            long long worst = -1;
            for (int agent : movable) {
                const long long conflicts =
                    table.path_conflicts_for_agent(agent, paths[agent]);
                if (conflicts > worst) {
                    worst = conflicts;
                    seed = agent;
                }
            }
            add(seed, in, nbhd);
            for (int agent : table.conflicting_agents(paths[seed], seed)) {
                if (static_cast<int>(nbhd.size()) >= k) break;
                add(agent, in, nbhd);
            }
        }

        while (static_cast<int>(nbhd.size()) < k) {
            const int agent = movable[rng() % movable.size()];
            add(agent, in, nbhd);
        }
        return nbhd;
    }

   private:
    static void add(int agent, std::vector<std::uint8_t>& in,
                    std::vector<int>& nbhd) {
        if (agent < 0 || agent >= static_cast<int>(in.size()) || in[agent]) return;
        in[agent] = 1;
        nbhd.push_back(agent);
    }
};

}  // namespace WLns
}  // namespace DPFork
