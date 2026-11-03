#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include <SharedEnv.h>

class GraphGuidance {
    std::vector<std::array<std::array<uint32_t, 4>, 4>> graph;
    uint32_t rows = 0;
    uint32_t cols = 0;

    void set_default();
    void set_lane_guidance();
    void set_walls();
    void set_rect(uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1,
                  uint32_t dir, uint32_t action, uint32_t value);

public:
    GraphGuidance() = default;
    GraphGuidance(uint32_t rows, uint32_t cols);
    explicit GraphGuidance(const SharedEnvironment &env);

    [[nodiscard]] uint32_t get(uint32_t pos, uint32_t dir, uint32_t action) const;
    void set(uint32_t pos, uint32_t dir, uint32_t action, uint32_t weight);

    [[nodiscard]] uint32_t get_size() const;
    [[nodiscard]] uint32_t get_rows() const;
    [[nodiscard]] uint32_t get_cols() const;
};

GraphGuidance &get_gg();
