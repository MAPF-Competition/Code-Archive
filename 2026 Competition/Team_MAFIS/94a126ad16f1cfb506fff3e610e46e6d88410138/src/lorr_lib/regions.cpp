#include "lorr_lib/Preprocess.h"

namespace lorr::preprocess {

std::vector<RegionClass> classify_regions(
    const std::vector<int>& grid, int rows, int cols) {

    static constexpr int DX[4] = { 0, 0, 1, -1 };
    static constexpr int DY[4] = { 1, -1, 0, 0 };

    std::vector<RegionClass> out(rows * cols, RegionClass::UNKNOWN);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            int idx = r * cols + c;
            if (grid[idx] != 0) { out[idx] = RegionClass::UNKNOWN; continue; }
            int deg = 0;
            for (int k = 0; k < 4; ++k) {
                int nr = r + DX[k], nc = c + DY[k];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                if (grid[nr * cols + nc] == 0) deg++;
            }
            if (deg <= 2) out[idx] = RegionClass::CORRIDOR;
            else if (deg == 3) out[idx] = RegionClass::INTERSECTION;
            else out[idx] = RegionClass::OPEN;
        }
    }
    return out;
}

}  // namespace lorr::preprocess
