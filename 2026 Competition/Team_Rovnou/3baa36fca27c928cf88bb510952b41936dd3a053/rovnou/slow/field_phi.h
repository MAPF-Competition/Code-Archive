#pragma once
#include <vector>

#include "../static/region_graph.h"

namespace rovnou {

class FieldPhi {
  public:
    static FieldPhi from_region_pressure(const RegionGraph& regions,
                                         std::uint64_t generation = 0,
                                         std::uint32_t built_from_epoch = 0) {
        FieldPhi field;
        field.generation_ = generation;
        field.built_from_epoch_ = built_from_epoch;
        field.cell_bias_.assign(regions.cell2region.size(), 0.0F);
        const std::vector<float> quota = regions.capacity_quota();
        for (size_t cell = 0; cell < regions.cell2region.size(); ++cell) {
            const int region = regions.cell2region[cell];
            if (region >= 0 && region < static_cast<int>(quota.size())) {
                field.cell_bias_[cell] = quota[static_cast<size_t>(region)];
            }
        }
        return field;
    }

    float bias_for_cell(Cell cell) const {
        if (cell < 0 || cell >= static_cast<Cell>(cell_bias_.size())) return 0.0F;
        return cell_bias_[static_cast<size_t>(cell)];
    }

    std::uint64_t generation() const { return generation_; }
    std::uint32_t built_from_epoch() const { return built_from_epoch_; }

  private:
    std::uint64_t generation_ = 0;
    std::uint32_t built_from_epoch_ = 0;
    std::vector<float> cell_bias_;
};

}  // namespace rovnou
