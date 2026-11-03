#include "lorr_lib/Preprocess.h"

#include <algorithm>
#include <random>
#include <unordered_set>

namespace lorr::preprocess {

std::vector<int> sample_key_cells(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& task_endpoints, int max_keys) {

    std::unordered_set<int> seen;
    std::vector<int> keys;

    // Include free task endpoints first (highest priority).
    for (int cell : task_endpoints) {
        if (cell < 0 || cell >= rows * cols) continue;
        if (grid[cell] != 0) continue;  // skip obstacles
        if (seen.insert(cell).second) keys.push_back(cell);
        if ((int)keys.size() >= max_keys) return keys;
    }

    // Uniform grid samples to cover map if task set is sparse.
    std::mt19937_64 rng(12345);
    int attempts = 0, max_attempts = (rows * cols) * 2;
    while ((int)keys.size() < max_keys && attempts++ < max_attempts) {
        int c = rng() % (rows * cols);
        if (grid[c] != 0) continue;
        if (seen.insert(c).second) keys.push_back(c);
    }

    return keys;
}

}  // namespace lorr::preprocess
