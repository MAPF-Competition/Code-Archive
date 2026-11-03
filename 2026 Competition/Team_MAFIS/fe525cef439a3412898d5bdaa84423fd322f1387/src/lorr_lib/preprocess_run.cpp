#include "lorr_lib/Preprocess.h"

namespace lorr::preprocess {

PrecomputedData run(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& task_endpoints,
    const PreprocessConfig& cfg) {

    PrecomputedData pd;
    pd.rows = rows;
    pd.cols = cols;

    pd.key_cells = sample_key_cells(grid, rows, cols, task_endpoints, cfg.max_keys);
    pd.h_table   = bfs_from_sources(grid, rows, cols, pd.key_cells);
    pd.traffic_map = random_walk_traffic(grid, rows, cols, cfg.traffic_walks, cfg.walk_length, cfg.seed);
    pd.traffic_prefix_sum = build_prefix_sum(pd.traffic_map, rows, cols);
    pd.bottleneck_cells = detect_bottlenecks(grid, rows, cols);
    pd.bottleneck_set.insert(pd.bottleneck_cells.begin(), pd.bottleneck_cells.end());
    pd.region_class = classify_regions(grid, rows, cols);
    return pd;
}

}  // namespace lorr::preprocess
