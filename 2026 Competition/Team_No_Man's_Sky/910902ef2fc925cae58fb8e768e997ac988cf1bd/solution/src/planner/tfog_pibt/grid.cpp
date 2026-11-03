#include <planner/tfog_pibt/grid.hpp>


namespace straple {

namespace tfog_pibt {

void build_adjacency(const Environment *env, AdjacencyList &out) {
    const int rows = env->rows;
    const int cols = env->cols;
    const int cells = rows * cols;
    out.assign(static_cast<size_t>(cells), {});
    for (int row = 0; row < rows; row++) {
        for (int col = 0; col < cols; col++) {
            const int location = row * cols + col;
            if (env->map[static_cast<size_t>(location)] != 0) {
                continue;
            }
            std::vector<int> &neighbors = out[static_cast<size_t>(location)];
            if (col + 1 < cols && env->map[static_cast<size_t>(location + 1)] == 0) {
                neighbors.push_back(location + 1);
            }
            if (row + 1 < rows && env->map[static_cast<size_t>(location + cols)] == 0) {
                neighbors.push_back(location + cols);
            }
            if (col - 1 >= 0 && env->map[static_cast<size_t>(location - 1)] == 0) {
                neighbors.push_back(location - 1);
            }
            if (row - 1 >= 0 && env->map[static_cast<size_t>(location - cols)] == 0) {
                neighbors.push_back(location - cols);
            }
        }
    }
}

int direction_of(int location, int neighbor_location, int cols) {
    const int diff = neighbor_location - location;
    if (diff == 1) {
        return 0;// east
    }
    if (diff == cols) {
        return 1;// south
    }
    if (diff == -1) {
        return 2;// west
    }
    if (diff == -cols) {
        return 3;// north
    }
    return -1;
}

}// namespace tfog_pibt

}// namespace straple
