#include <environment/parking_field.hpp>

#include <environment/map.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <queue>
#include <vector>

namespace straple {

namespace {

struct NeighborMask {
    bool north = false;
    bool south = false;
    bool west = false;
    bool east = false;

    [[nodiscard]] uint32_t free_count() const {
        return (north ? 1u : 0u) + (south ? 1u : 0u) + (west ? 1u : 0u) + (east ? 1u : 0u);
    }

    [[nodiscard]] bool collinear_pair() const {
        return (north && south && !west && !east) || (west && east && !north && !south);
    }
};

} // namespace

void ParkingField::build(uint32_t min_score) {
    const Map &map = get_map();
    const uint32_t map_size = map.get_size();
    const uint32_t rows = map.get_rows();
    const uint32_t cols = map.get_cols();
    parking_score_.assign(map_size, 0);
    nearest_parking_.assign(map_size, 0);
    parking_cells_total_ = 0;
    if (rows == 0 || cols == 0) {
        return;
    }

    auto free_at = [&](int64_t row, int64_t col) -> bool {
        if (row < 0 || col < 0 || row >= static_cast<int64_t>(rows) ||
            col >= static_cast<int64_t>(cols)) {
            return false;
        }
        return map.is_free(static_cast<uint32_t>(row) * cols + static_cast<uint32_t>(col) + 1);
    };

    std::queue<uint32_t> bfs;
    for (uint32_t pos = 1; pos < map_size; pos++) {
        if (!map.is_free(pos)) {
            continue;
        }
        const int64_t row = static_cast<int64_t>((pos - 1) / cols);
        const int64_t col = static_cast<int64_t>((pos - 1) % cols);
        NeighborMask nb;
        nb.north = free_at(row - 1, col);
        nb.south = free_at(row + 1, col);
        nb.west = free_at(row, col - 1);
        nb.east = free_at(row, col + 1);
        const uint32_t degree = nb.free_count();
        uint8_t score = 0;
        if (degree == 1) {
            score = 3;
        } else if (degree == 2 && !nb.collinear_pair()) {
            score = 2;
        } else if (degree >= 3 && degree < 4) {
            score = 1;
        }
        parking_score_[pos] = score;
        if (score >= min_score) {
            nearest_parking_[pos] = pos;
            parking_cells_total_++;
            bfs.push(pos);
        }
    }

    while (!bfs.empty()) {
        const uint32_t pos = bfs.front();
        bfs.pop();
        const int64_t row = static_cast<int64_t>((pos - 1) / cols);
        const int64_t col = static_cast<int64_t>((pos - 1) % cols);
        const int64_t neighbor_rc[4][2] = {
                {row - 1, col}, {row + 1, col}, {row, col - 1}, {row, col + 1}};
        for (const auto &rc : neighbor_rc) {
            if (!free_at(rc[0], rc[1])) {
                continue;
            }
            const uint32_t nb_pos =
                    static_cast<uint32_t>(rc[0]) * cols + static_cast<uint32_t>(rc[1]) + 1;
            if (nearest_parking_[nb_pos] != 0) {
                continue;
            }
            nearest_parking_[nb_pos] = nearest_parking_[pos];
            bfs.push(nb_pos);
        }
    }

    LOG(BRIDGE, DEBUG, "[parking_field] built: min_score=", min_score,
        " parking_cells=", parking_cells_total_, " of ", map_size, " cells");
}

uint32_t ParkingField::nearest_parking(uint32_t cell_1based) const {
    if (cell_1based >= nearest_parking_.size()) {
        return 0;
    }
    return nearest_parking_[cell_1based];
}

bool ParkingField::is_parking(uint32_t cell_1based) const {
    if (cell_1based >= nearest_parking_.size()) {
        return false;
    }
    return nearest_parking_[cell_1based] == cell_1based && cell_1based != 0;
}

const ParkingField &get_parking_field() {
    static ParkingField field;
    static std::atomic<bool> ready{false};
    static std::mutex build_mutex;
    if (ready.load(std::memory_order_acquire)) {
        return field;
    }
    std::lock_guard<std::mutex> lock(build_mutex);
    if (!ready.load(std::memory_order_relaxed)) {
        field.build(get_config().throttle.parking_min_score);
        ready.store(true, std::memory_order_release);
    }
    return field;
}

} // namespace straple
