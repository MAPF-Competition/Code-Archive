#pragma once

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace DPFork {
namespace EdgeUsage {

inline std::vector<long long>& counts() {
    static std::vector<long long> v;
    return v;
}

inline std::mutex& mutex() {
    static std::mutex m;
    return m;
}

inline const char* usage_file_path() {
    const char* p = std::getenv("LORR_GG_USAGE_FILE");
    if (p != nullptr && p[0] != '\0') return p;
    p = std::getenv("LORR_WLNS_USAGE_FILE");
    return (p != nullptr && p[0] != '\0') ? p : nullptr;
}

inline void reset(int cells) {
    std::lock_guard<std::mutex> lock(mutex());
    counts().assign(static_cast<std::size_t>(std::max(0, cells)) * 4, 0);
}

inline void add_move(int from_cell, int dir) {
    std::lock_guard<std::mutex> lock(mutex());
    const std::size_t idx = static_cast<std::size_t>(from_cell) * 4 + (dir & 3);
    if (idx < counts().size()) ++counts()[idx];
}

inline long long sum_squares() {
    std::lock_guard<std::mutex> lock(mutex());
    long long total = 0;
    for (long long c : counts()) total += c * c;
    return total;
}

inline bool dump(const std::string& path, int rows, int cols) {
    std::lock_guard<std::mutex> lock(mutex());
    const int cells = rows * cols;
    if (cells < 0 || counts().size() != static_cast<std::size_t>(cells) * 4) {
        return false;
    }

    long long sum = 0;
    for (long long c : counts()) sum += c * c;

    std::ofstream out(path);
    if (!out) return false;
    out << "LORR_EDGE_USAGE_V1 " << rows << " " << cols << " " << cells << "\n";
    out << "sumSquares " << sum << "\n";
    for (int cell = 0; cell < cells; ++cell) {
        for (int dir = 0; dir < 4; ++dir) {
            const long long c = counts()[static_cast<std::size_t>(cell) * 4 + dir];
            if (c > 0) out << cell << " " << dir << " " << c << "\n";
        }
    }
    return static_cast<bool>(out);
}

inline bool dump_from_env(int rows, int cols) {
    const char* path = usage_file_path();
    return path != nullptr ? dump(path, rows, cols) : true;
}

inline long long read_sum_squares(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("EdgeUsage::read_sum_squares: cannot open " + path);
    std::string magic;
    int rows = 0, cols = 0, cells = 0;
    in >> magic >> rows >> cols >> cells;
    if (!in || magic != "LORR_EDGE_USAGE_V1" || rows < 0 || cols < 0 ||
        cells != rows * cols) {
        throw std::runtime_error("EdgeUsage::read_sum_squares: bad header in " + path);
    }
    std::string key;
    long long sum = 0;
    in >> key >> sum;
    if (!in || key != "sumSquares" || sum < 0) {
        throw std::runtime_error("EdgeUsage::read_sum_squares: missing sumSquares in " + path);
    }
    return sum;
}

}  // namespace EdgeUsage
}  // namespace DPFork
