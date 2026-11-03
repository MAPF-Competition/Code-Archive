#include <Objects/Environment/graph_guidance.hpp>

#include <Objects/Basic/assert.hpp>
#include <Objects/Basic/position.hpp>

#include <algorithm>

namespace {
constexpr uint32_t PENALTY_WEIGHT = 200;
constexpr uint32_t OK_WEIGHT = 20;
}

void GraphGuidance::set_rect(uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1,
                             uint32_t dir, uint32_t action, uint32_t value) {
    if (rows == 0 || cols == 0) {
        return;
    }
    x1 = std::min(x1, rows - 1);
    y1 = std::min(y1, cols - 1);
    for (uint32_t x = x0; x <= x1; ++x) {
        for (uint32_t y = y0; y <= y1; ++y) {
            const uint32_t pos = x * cols + y + 1;
            ASSERT(pos < graph.size(), "invalid pos");
            graph[pos][dir][action] = value;
        }
    }
}

void GraphGuidance::set_default() {
    for (uint32_t pos = 1; pos < graph.size(); ++pos) {
        for (uint32_t dir = 0; dir < 4; ++dir) {
            for (uint32_t action = 0; action < 4; ++action) {
                graph[pos][dir][action] = 1;
            }
        }
    }
}

void GraphGuidance::set_lane_guidance() {
    for (uint32_t x = 0; x < rows; ++x) {
        if (x & 1U) {
            set_rect(x, 0, x, cols - 1, 0, 0, PENALTY_WEIGHT);
            set_rect(x, 0, x, cols - 1, 2, 0, OK_WEIGHT);
        } else {
            set_rect(x, 0, x, cols - 1, 2, 0, PENALTY_WEIGHT);
            set_rect(x, 0, x, cols - 1, 0, 0, OK_WEIGHT);
        }
    }

    for (uint32_t y = 0; y < cols; ++y) {
        if (y & 1U) {
            set_rect(0, y, rows - 1, y, 1, 0, PENALTY_WEIGHT);
            set_rect(0, y, rows - 1, y, 3, 0, OK_WEIGHT);
        } else {
            set_rect(0, y, rows - 1, y, 3, 0, PENALTY_WEIGHT);
            set_rect(0, y, rows - 1, y, 1, 0, OK_WEIGHT);
        }
    }
}

void GraphGuidance::set_walls() {
    for (uint32_t x = 0; x < rows; ++x) {
        for (uint32_t y = 0; y < cols; ++y) {
            const uint32_t pos = x * cols + y + 1;
            for (uint32_t dir = 0; dir < 4; ++dir) {
                for (uint32_t action = 0; action < 4; ++action) {
                    if (!Position(x, y, dir).is_valid()) {
                        graph[pos][dir][action] = 0;
                    }
                }
            }
        }
    }
}

GraphGuidance::GraphGuidance(uint32_t rows, uint32_t cols)
    : graph(rows * cols + 1), rows(rows), cols(cols) {
}

GraphGuidance::GraphGuidance(const SharedEnvironment &env)
    : graph(env.rows * env.cols + 1), rows(env.rows), cols(env.cols) {
    set_default();
#ifdef ENABLE_GG
    set_lane_guidance();
#endif
    set_walls();
}

uint32_t GraphGuidance::get(uint32_t pos, uint32_t dir, uint32_t action) const {
    ASSERT(pos < graph.size(), "invalid pos");
    ASSERT(dir < 4, "invalid dir");
    ASSERT(action < 4, "invalid action");
    return graph[pos][dir][action];
}

void GraphGuidance::set(uint32_t pos, uint32_t dir, uint32_t action, uint32_t weight) {
    ASSERT(pos < graph.size(), "invalid pos");
    ASSERT(dir < 4, "invalid dir");
    ASSERT(action < 4, "invalid action");
    graph[pos][dir][action] = weight;
}

uint32_t GraphGuidance::get_size() const {
    return graph.size();
}

uint32_t GraphGuidance::get_rows() const {
    return rows;
}

uint32_t GraphGuidance::get_cols() const {
    return cols;
}

GraphGuidance &get_gg() {
    static GraphGuidance gg;
    return gg;
}
