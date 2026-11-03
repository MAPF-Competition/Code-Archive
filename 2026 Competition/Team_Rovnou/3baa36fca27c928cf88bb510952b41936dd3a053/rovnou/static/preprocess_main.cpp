#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "static_data.h"

namespace {

std::string read_file(const char* path) {
    std::ifstream in(path);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

int run_self_test() {
    const std::string map =
        "type o\nheight 2\nwidth 3\nmap\n"
        "...\n"
        "...\n";
    rovnou::Grid grid;
    if (!rovnou::Grid::parse(map, grid)) return 2;
    rovnou::PreprocessOptions options;
    options.open_tile_side = 2;
    const rovnou::StaticData data = rovnou::StaticData::build(grid, options);
    if (data.signature().value == 0 || data.regions().R != 2) return 3;
    std::cout << "preprocess self-test: ok\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--self-test") {
        return run_self_test();
    }
    if (argc != 2) {
        std::cerr << "usage: rovnou_preprocess <movingai.map>|--self-test\n";
        return 1;
    }

    rovnou::Grid grid;
    if (!rovnou::Grid::parse(read_file(argv[1]), grid)) {
        std::cerr << "failed to parse map\n";
        return 2;
    }
    rovnou::PreprocessOptions options;
    const rovnou::StaticData data = rovnou::StaticData::build(grid, options);
    std::cout << "signature=" << data.signature().value
              << " cells=" << grid.cells()
              << " walkable=" << grid.walkable_count()
              << " regions=" << data.regions().R
              << " oracle=ondemand\n";
    return 0;
}
