// Standalone harness: loads a map file + extracts task endpoints from a task
// file, runs lorr::preprocess::run, prints timing + PrecomputedData summary.
// NOT compiled by default — build only for profiling work.
//
// Build with:
//   g++ -std=c++17 -O2 -fopenmp -I inc utils/preprocess_dry_run.cpp \
//       src/lorr_lib/*.cpp -o /tmp/preprocess_dry_run
//
// Run:
//   /tmp/preprocess_dry_run example_problems/maze.domain/maps/maze-32-32-2.map

#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "lorr_lib/Preprocess.h"

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: " << argv[0] << " <map-file>\n";
        return 1;
    }
    std::ifstream f(argv[1]);
    if (!f) { std::cerr << "cannot open " << argv[1] << "\n"; return 1; }
    std::string line;
    std::getline(f, line);  // "type octile" etc.
    std::getline(f, line);
    int rows = std::stoi(line.substr(line.find(" ") + 1));
    std::getline(f, line);
    int cols = std::stoi(line.substr(line.find(" ") + 1));
    std::getline(f, line);  // "map"

    std::vector<int> grid(rows * cols, 0);
    for (int r = 0; r < rows; ++r) {
        std::getline(f, line);
        for (int c = 0; c < cols && c < (int)line.size(); ++c) {
            grid[r * cols + c] = (line[c] == '.' || line[c] == 'G') ? 0 : 1;
        }
    }

    // Fake task endpoints: corners + center
    std::vector<int> tasks = {0, cols - 1, (rows - 1) * cols, rows * cols - 1, (rows / 2) * cols + cols / 2};

    lorr::PreprocessConfig cfg;
    cfg.max_keys = 1000;
    cfg.traffic_walks = 2000;
    cfg.walk_length = 100;

    auto t0 = std::chrono::steady_clock::now();
    auto pd = lorr::preprocess::run(grid, rows, cols, tasks, cfg);
    auto t1 = std::chrono::steady_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();

    std::cout << "map: " << argv[1] << " (" << rows << "x" << cols << ")\n";
    std::cout << "preprocess_ms: " << ms << "\n";
    std::cout << "key_cells: " << pd.key_cells.size() << "\n";
    std::cout << "h_table rows: " << pd.h_table.size() << "\n";
    std::cout << "traffic_map sum: ";
    float s = 0; for (float v : pd.traffic_map) s += v;
    std::cout << s << "\n";
    std::cout << "bottleneck_cells: " << pd.bottleneck_cells.size() << "\n";
    return 0;
}
