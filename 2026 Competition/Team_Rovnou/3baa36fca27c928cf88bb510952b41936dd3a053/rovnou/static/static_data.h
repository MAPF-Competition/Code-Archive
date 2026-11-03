#pragma once

#include "../core/grid.h"
#include "map_signature.h"
#include "open_map_partition.h"
#include "region_graph.h"
#include "tiered_oracle.h"

namespace rovnou {

struct PreprocessOptions {
    bool exact_all_pairs = false;
    int oracle_threads = 1;
    int open_tile_side = 16;
};

class StaticData {
  public:
    static StaticData build(const Grid& grid, const PreprocessOptions& options) {
        StaticData data;
        data.signature_ = MapSignatureBuilder::from_grid(grid);
        data.regions_ = OpenMapPartition::build_tiles(
            grid, options.open_tile_side);
        data.oracle_ = options.exact_all_pairs
                           ? TieredOracle::exact_all_pairs(
                                 grid, options.oracle_threads)
                           : TieredOracle::on_demand(grid);
        return data;
    }

    MapSignature signature() const { return signature_; }
    const TieredOracle& oracle() const { return oracle_; }
    const RegionGraph& regions() const { return regions_; }

  private:
    MapSignature signature_;
    TieredOracle oracle_;
    RegionGraph regions_;
};

}  // namespace rovnou
