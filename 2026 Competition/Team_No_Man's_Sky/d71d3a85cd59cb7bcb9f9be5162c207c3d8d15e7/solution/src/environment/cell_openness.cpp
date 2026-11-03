#include <environment/cell_openness.hpp>

#include <environment/map.hpp>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <vector>


namespace straple {

const std::vector<uint8_t> &get_cell_constrainedness(uint32_t radius) {
    static std::vector<uint8_t> field;
    static std::atomic<bool> ready{false};
    static std::mutex build_mtx;

    if (ready.load(std::memory_order_acquire)) {
        return field;
    }
    std::lock_guard<std::mutex> lock(build_mtx);
    if (ready.load(std::memory_order_relaxed)) {
        return field;
    }

    const Map &map = get_map();
    const uint32_t map_size = static_cast<uint32_t>(map.get_size());
    const int32_t rows = static_cast<int32_t>(map.get_rows());
    const int32_t cols = static_cast<int32_t>(map.get_cols());
    const int32_t r_window = static_cast<int32_t>(radius == 0u ? 1u : radius);
    const uint32_t window_cells =
            static_cast<uint32_t>((2 * r_window + 1) * (2 * r_window + 1) - 1);

    field.assign(map_size, 0u);
    for (uint32_t cell = 1u; cell < map_size; cell++) {
        if (!map.is_free(cell)) {
            continue;
        }
        const int32_t cr = static_cast<int32_t>((cell - 1u) / static_cast<uint32_t>(cols));
        const int32_t cc = static_cast<int32_t>((cell - 1u) % static_cast<uint32_t>(cols));
        uint32_t free_neighbors = 0u;
        for (int32_t dr = -r_window; dr <= r_window; dr++) {
            for (int32_t dc = -r_window; dc <= r_window; dc++) {
                if (dr == 0 && dc == 0) {
                    continue;
                }
                const int32_t nr = cr + dr;
                const int32_t nc = cc + dc;
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) {
                    continue;
                }
                const uint32_t npos = static_cast<uint32_t>(nr) * static_cast<uint32_t>(cols)
                                      + static_cast<uint32_t>(nc) + 1u;
                if (map.is_free(npos)) {
                    free_neighbors++;
                }
            }
        }
        const double openness = window_cells == 0u
                                        ? 1.0
                                        : static_cast<double>(free_neighbors)
                                                  / static_cast<double>(window_cells);
        const double constrained = 1.0 - openness;
        const double scaled = constrained * 255.0 + 0.5;
        field[cell] = static_cast<uint8_t>(scaled < 0.0 ? 0.0 : (scaled > 255.0 ? 255.0 : scaled));
    }

    ready.store(true, std::memory_order_release);
    return field;
}

} // namespace straple
