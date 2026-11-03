#pragma once
#include <planner/causal_pibt/types.hpp>


namespace straple {

namespace CausalPlanner {
    int get_d(int diff, const Environment *env);

    bool validateMove(int loc, int loc2, const Environment *env);

    int manhattanDistance(int loc, int loc2, const Environment *env);

    void getNeighborLocs(const Neighbors *ns, std::vector<int> &neighbors, int location);

    void getNeighborLocs(const Neighbors *ns, int neighbors[], int location);
}// namespace CausalPlanner

} // namespace straple

