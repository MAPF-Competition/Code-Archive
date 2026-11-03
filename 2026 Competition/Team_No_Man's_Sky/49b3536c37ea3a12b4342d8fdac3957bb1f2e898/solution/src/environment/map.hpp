#pragma once

#include <cstdint>
#include <iostream>
#include <vector>

namespace straple {

// contains information about map:
// rows, cols, is_free
class Map {
    uint32_t rows = 0;
    uint32_t cols = 0;

    std::vector<bool> map;

public:
    Map() = default;

    [[nodiscard]] uint32_t get_rows() const;

    [[nodiscard]] uint32_t get_cols() const;

    [[nodiscard]] uint32_t get_size() const;

    [[nodiscard]] bool is_free(uint32_t pos) const;

    // LoRR SharedEnvironment: map[i]==0 free, 1 obstacle; linear index row-major, 0-based.
    void load_from_lorr_grid(int rows_, int cols_, const std::vector<int> &lorr_map01);

    friend std::istream &operator>>(std::istream &input, Map &map);
};

Map &get_map();

} // namespace straple
