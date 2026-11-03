#include "lorr_lib/Preprocess.h"

#ifdef _OPENMP
#include <omp.h>
#else
inline int omp_get_thread_num() { return 0; }
#endif

#include <random>

namespace lorr::preprocess {

std::vector<float> random_walk_traffic(
    const std::vector<int>& grid, int rows, int cols,
    int walks, int walk_length, uint64_t seed) {

    std::vector<float> counts(rows * cols, 0.0f);
    std::vector<int> free_cells;
    free_cells.reserve(rows * cols);
    for (int i = 0; i < rows * cols; ++i) if (grid[i] == 0) free_cells.push_back(i);
    if (free_cells.empty()) return counts;

    static constexpr int DX[4] = { 0, 0, 1, -1 };
    static constexpr int DY[4] = { 1, -1, 0, 0 };

    #pragma omp parallel
    {
        std::mt19937_64 rng(seed + omp_get_thread_num() * 7919ULL);
        std::vector<float> local(rows * cols, 0.0f);

        #pragma omp for schedule(dynamic)
        for (int w = 0; w < walks; ++w) {
            int pos = free_cells[rng() % free_cells.size()];
            for (int step = 0; step < walk_length; ++step) {
                local[pos] += 1.0f;
                int r = pos / cols, co = pos % cols;
                int tries = 0;
                while (tries++ < 4) {
                    int k = rng() % 4;
                    int nr = r + DX[k], nc = co + DY[k];
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    int ni = nr * cols + nc;
                    if (grid[ni] != 0) continue;
                    pos = ni;
                    break;
                }
            }
        }
        #pragma omp critical
        for (int i = 0; i < rows * cols; ++i) counts[i] += local[i];
    }

    float total = 0;
    for (float v : counts) total += v;
    if (total > 0) for (float& v : counts) v /= total;
    return counts;
}

std::vector<float> build_prefix_sum(
    const std::vector<float>& traffic, int rows, int cols) {

    std::vector<float> ps((rows + 1) * (cols + 1), 0.0f);
    for (int r = 1; r <= rows; ++r) {
        for (int c = 1; c <= cols; ++c) {
            ps[r * (cols + 1) + c] =
                traffic[(r - 1) * cols + (c - 1)]
              + ps[(r - 1) * (cols + 1) + c]
              + ps[r * (cols + 1) + (c - 1)]
              - ps[(r - 1) * (cols + 1) + (c - 1)];
        }
    }
    return ps;
}

}  // namespace lorr::preprocess
