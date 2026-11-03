#pragma once
#include <cstdlib>
#include <limits>

#include "../core/grid.h"
#include "../slow/field_phi.h"

namespace rovnou {

struct GuideFollow {
    static Cell choose_next(const Grid& grid, const FieldPhi& field,
                            Cell from, Cell target) {
        Cell best = from;
        float best_score = score(grid, field, from, target);
        Cell nb[4];
        const int count = grid.neighbors(from, nb);
        for (int i = 0; i < count; ++i) {
            const float candidate = score(grid, field, nb[i], target);
            if (candidate < best_score ||
                (candidate == best_score && nb[i] < best)) {
                best = nb[i];
                best_score = candidate;
            }
        }
        return best;
    }

  private:
    static float score(const Grid& grid, const FieldPhi& field, Cell cell,
                       Cell target) {
        const int dr = std::abs(cell / grid.cols - target / grid.cols);
        const int dc = std::abs(cell % grid.cols - target % grid.cols);
        return static_cast<float>(dr + dc) - 0.001F * field.bias_for_cell(cell);
    }
};

}  // namespace rovnou
