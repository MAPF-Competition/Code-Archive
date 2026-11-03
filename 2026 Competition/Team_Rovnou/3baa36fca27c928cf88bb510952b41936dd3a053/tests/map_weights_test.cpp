#include <cassert>
#include <cstdio>
#include <exception>

#include "lane_field.h"
#include "map_weights.h"

int main() {
    namespace L = DPFork::Lacam;

    const L::Grid grid = L::Grid::open(3, 4);
    L::MapWeights weights = L::make_uniform_weights(grid);
    weights.wait_w = 3;
    weights.move_w[5 * 4 + 0] = 17;
    weights.move_w[5 * 4 + 1] = 19;
    weights.move_w[7 * 4 + 2] = 23;

    const std::string path = "/tmp/lorr_map_weights_test.w";
    weights.save(path, grid);

    const L::MapWeights loaded = L::MapWeights::load(path, grid);
    assert(loaded.wait_w == 3);
    assert(loaded.move_w == weights.move_w);
    assert(loaded.move(5, 0) == 17);
    assert(loaded.move(5, 1) == 19);
    assert(loaded.move(7, 2) == 23);

    const L::Grid wrong_grid = L::Grid::open(2, 4);
    bool rejected_wrong_shape = false;
    try {
        (void)L::MapWeights::load(path, wrong_grid);
    } catch (const std::exception&) {
        rejected_wrong_shape = true;
    }
    assert(rejected_wrong_shape);

    {
        const int rows = 5;
        const int cols = 7;
        std::vector<int> map(static_cast<std::size_t>(rows * cols), 1);
        for (int c = 0; c < cols; ++c) {
            map[1 * cols + c] = 0;
            map[3 * cols + c] = 0;
        }
        L::Grid corridor(rows, cols);
        for (int i = 0; i < rows * cols; ++i) {
            if (map[static_cast<std::size_t>(i)] != 0) corridor.set_wall(i);
        }
        DPFork::LaneField lanes;
        lanes.build(rows, cols, map, "ordinal-corridor", /*log=*/false);
        const L::MapWeights lane_weights =
            L::make_lane_field_weights(corridor, lanes);
        const L::MapWeights generic = L::make_highway_weights(corridor, 7);

        const int first_corridor = 1 * cols + 3;
        const int second_corridor = 3 * cols + 3;
        assert(lane_weights.move(first_corridor, DPFork::LaneField::kE) == 1);
        assert(lane_weights.move(first_corridor, DPFork::LaneField::kW) ==
               DPFork::LaneField::against_penalty());
        assert(lane_weights.move(second_corridor, DPFork::LaneField::kW) == 1);
        assert(lane_weights.move(second_corridor, DPFork::LaneField::kE) ==
               DPFork::LaneField::against_penalty());
        assert(generic.move(first_corridor, DPFork::LaneField::kE) == 7);
        assert(lane_weights.move(first_corridor, DPFork::LaneField::kE) !=
               generic.move(first_corridor, DPFork::LaneField::kE));
    }

    std::remove(path.c_str());
    std::printf("map_weights save/load: OK\n");
    return 0;
}
