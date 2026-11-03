#include <environment/map.hpp>

#include <utils/assert.hpp>


namespace straple {

uint32_t Map::get_rows() const {
    return rows;
}

uint32_t Map::get_cols() const {
    return cols;
}

uint32_t Map::get_size() const {
    return rows * cols + 1;
}

bool Map::is_free(uint32_t pos) const {
    ASSERT(pos < map.size(), 200, "invalid pos");
    return map[pos];
}

const std::vector<int> &Map::lorr01() const {
    return lorr_grid;
}

void Map::load_from_lorr_grid(int rows_, int cols_, const std::vector<int> &lorr_map01) {
    ASSERT(rows_ > 0 && cols_ > 0, 201, "invalid dimensions");
    ASSERT(static_cast<int>(lorr_map01.size()) == rows_ * cols_, 202, "lorr map size mismatch");
    rows = static_cast<uint32_t>(rows_);
    cols = static_cast<uint32_t>(cols_);
    lorr_grid = lorr_map01;
    map.assign(rows * cols + 1, false);
    for (int r = 0; r < rows_; r++) {
        for (int c = 0; c < cols_; c++) {
            const int idx = r * cols_ + c;
            const bool free_cell = (lorr_map01[static_cast<size_t>(idx)] == 0);
            map[static_cast<uint32_t>(r * cols_ + c + 1)] = free_cell;
        }
    }
}

std::istream &operator>>(std::istream &input, Map &map) {
    ASSERT(input, 203, "unable to read");
    std::string line;
    std::getline(input, line);
    ASSERT(line == "type octile", 204, "unexpected map file format");
    input >> line;
    ASSERT(line == "height", 205, "unexpected map file format");
    input >> map.rows;
    input >> line;
    ASSERT(line == "width", 206, "unexpected map file format");
    input >> map.cols;
    input >> line;
    ASSERT(line == "map", 207, "unexpected map file format");
    map.map.assign(map.rows * map.cols + 1, false);
    map.lorr_grid.assign(map.rows * map.cols, 1);
    for (uint32_t row = 0; row < map.rows; row++) {
        input >> line;
        ASSERT(line.size() == map.cols, 208, "unexpected map file format");
        for (uint32_t col = 0; col < map.cols; col++) {
            ASSERT(line[col] == '.' || line[col] == '@' || line[col] == 'T', 209, "unexpected cell type");
            const bool free_cell = (line[col] == '.');
            map.map[row * map.cols + col + 1] = free_cell;
            map.lorr_grid[row * map.cols + col] = free_cell ? 0 : 1;
        }
    }
    return input;
}

Map &get_map() {
    static Map map;
    return map;
}

} // namespace straple
