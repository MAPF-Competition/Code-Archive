#pragma once

#include <cstdint>
#include <vector>

namespace straple {

// Парковочное поле для disabling-agents (fleet-throttle, задача 26/35):
// предрасчитанные клетки, где выключенный агент может стоять, не мешая потоку,
// и таблица «ближайшая парковка от каждой клетки» (multi-source BFS по
// свободным клеткам, 4-связность).
//
// Классификация клетки (score, чем выше — тем безопаснее парковка):
//   3 — тупик (ровно 1 свободный ортогональный сосед);
//   2 — угол (ровно 2 свободных соседа, ПЕРПЕНДИКУЛЯРНЫЕ; коллинеарные 2 соседа
//       = коридор, парковать нельзя);
//   1 — у стены в открытом месте (>=3 свободных соседей, есть стена-сосед);
//   0 — проход/открытая клетка.
// Парковочными считаются клетки со score >= config.throttle.parking_min_score.
//
// Строится лениво ОДИН раз (double-checked mutex) по get_map(); потребители —
// bridge (retreat-цель беззадачным), EPIBTX planner-throttle, шедулер/executor
// (диагностика). Память: 2×O(map) uint32/uint8.
class ParkingField {
public:
    // Ближайшая парковочная клетка (1-based) от cell_1based; 0 — парковок нет
    // или клетка вне карты/стена.
    [[nodiscard]] uint32_t nearest_parking(uint32_t cell_1based) const;

    [[nodiscard]] bool is_parking(uint32_t cell_1based) const;

    [[nodiscard]] uint32_t parking_cells_total() const {
        return parking_cells_total_;
    }

    [[nodiscard]] bool ready() const {
        return !nearest_parking_.empty();
    }

    void build(uint32_t min_score);

private:
    std::vector<uint8_t> parking_score_;
    std::vector<uint32_t> nearest_parking_;
    uint32_t parking_cells_total_ = 0;
};

// Ленивый процесс-глобальный инстанс (build на первом обращении по
// config.throttle.parking_min_score). Потокобезопасно.
const ParkingField &get_parking_field();

} // namespace straple
