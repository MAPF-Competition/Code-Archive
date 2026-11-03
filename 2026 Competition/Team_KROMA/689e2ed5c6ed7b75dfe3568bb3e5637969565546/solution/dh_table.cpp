#include "dh_table.h"
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cmath>
#include <climits>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace DefaultPlanner {
namespace {

fs::path executable_dir() {
    std::error_code ec;
    fs::path exe = fs::read_symlink("/proc/self/exe", ec);
    if (ec || exe.empty()) return {};
    return exe.parent_path();
}

void add_storage_candidates(std::vector<fs::path>& candidates,
                            const fs::path& root,
                            const std::string& key) {
    if (root.empty()) return;
    candidates.push_back(root / "precompute" / "dh" / key);
    candidates.push_back(root / "dh" / key);
    candidates.push_back(root / key);
}

} // namespace

DHTable& DHTable::instance() {
    static DHTable inst;
    return inst;
}

void DHTable::try_load(const std::string& map_name) {
    if (ready_) return;

    // Strip .map suffix if present
    std::string key = map_name;
    const std::string suffix = ".map";
    if (key.size() >= suffix.size() &&
        key.compare(key.size() - suffix.size(), suffix.size(), suffix) == 0) {
        key.erase(key.size() - suffix.size());
    }

    // Candidate directories tried in order
    std::vector<fs::path> candidates;
    const char* dh_dir = std::getenv("LORR_DH_DIR");
    if (dh_dir && dh_dir[0] != '\0') {
        candidates.push_back(fs::path(dh_dir) / key);
    }
    const char* storage_dir = std::getenv("LORR_LARGE_FILE_STORAGE_PATH");
    if (storage_dir && storage_dir[0] != '\0') {
        add_storage_candidates(candidates, fs::path(storage_dir), key);
    }
    candidates.push_back(fs::path("precompute") / "dh" / key);
    candidates.push_back(fs::path(".") / "precompute" / "dh" / key);
    candidates.push_back(fs::path("..") / "precompute" / "dh" / key);

    const fs::path exe_dir = executable_dir();
    if (!exe_dir.empty()) {
        add_storage_candidates(candidates, exe_dir, key);
        add_storage_candidates(candidates, exe_dir.parent_path(), key);
    }

    // Find first existing directory
    fs::path chosen_dir;
    for (const auto& dir : candidates) {
        std::error_code ec;
        if (fs::is_directory(dir, ec) && !ec) {
            chosen_dir = dir;
            break;
        }
    }

    if (chosen_dir.empty()) {
        std::cerr << "[DH] no precomputed table for map_name=" << map_name
                  << " — falling back to manhattan\n";
        return;
    }

    // Collect shard files matching shard_*.dh, sorted lexicographically
    std::vector<fs::path> shards;
    {
        std::error_code ec;
        for (const auto& entry : fs::directory_iterator(chosen_dir, ec)) {
            if (ec) break;
            const auto& p = entry.path();
            if (!fs::is_regular_file(p)) continue;
            const std::string fname = p.filename().string();
            if (fname.size() > 9 &&
                fname.substr(0, 6) == "shard_" &&
                fname.substr(fname.size() - 3) == ".dh") {
                shards.push_back(p);
            }
        }
    }
    if (shards.empty()) {
        std::cerr << "[DH] no shards in " << chosen_dir
                  << " — falling back to manhattan\n";
        return;
    }
    std::sort(shards.begin(), shards.end());

    // Read all shards sequentially into a single buffer
    std::vector<char> buf;
    for (const auto& shard : shards) {
        std::ifstream f(shard, std::ios::binary | std::ios::ate);
        if (!f.is_open()) {
            std::cerr << "[DH] cannot open shard " << shard << " — skipping table\n";
            return;
        }
        const auto shard_size = static_cast<std::size_t>(f.tellg());
        f.seekg(0);
        const std::size_t offset = buf.size();
        buf.resize(offset + shard_size);
        if (!f.read(buf.data() + offset, static_cast<std::streamsize>(shard_size))) {
            std::cerr << "[DH] short read in shard " << shard << " — skipping table\n";
            return;
        }
    }

    // Parse buffer with an offset cursor
    std::size_t off = 0;
    auto need = [&](std::size_t n) -> bool { return off + n <= buf.size(); };

    // magic(4)
    if (!need(4)) {
        std::cerr << "[DH] buffer too small (magic) in " << chosen_dir << " — skipping\n";
        return;
    }
    const char* magic = buf.data() + off; off += 4;
    if (magic[0] != 'D' || magic[1] != 'H' || magic[2] != '0' || magic[3] != '1') {
        std::cerr << "[DH] bad magic in " << chosen_dir << " — skipping\n";
        return;
    }

    // k(4), rows(4), cols(4)
    if (!need(12)) {
        std::cerr << "[DH] buffer too small (header) in " << chosen_dir << " — skipping\n";
        return;
    }
    uint32_t k, rows, cols;
    std::memcpy(&k,    buf.data() + off,     4); off += 4;
    std::memcpy(&rows, buf.data() + off,     4); off += 4;
    std::memcpy(&cols, buf.data() + off,     4); off += 4;

    // sha16 (skip 16 bytes)
    if (!need(16)) {
        std::cerr << "[DH] buffer too small (sha16) in " << chosen_dir << " — skipping\n";
        return;
    }
    off += 16;

    // pivots: k * uint32_t
    if (!need(4ULL * k)) {
        std::cerr << "[DH] buffer too small (pivots) in " << chosen_dir << " — skipping\n";
        return;
    }
    std::vector<uint32_t> pivots(k);
    std::memcpy(pivots.data(), buf.data() + off, 4ULL * k);
    off += 4ULL * k;

    // distances: N * k * int32_t, CELL-MAJOR
    uint64_t N = static_cast<uint64_t>(rows) * cols;
    if (!need(4ULL * N * k)) {
        std::cerr << "[DH] buffer too small (distances) in " << chosen_dir << " — skipping\n";
        return;
    }
    std::vector<int32_t> distances(N * k);
    std::memcpy(distances.data(), buf.data() + off, 4ULL * N * k);
    off += 4ULL * N * k;

    // Commit
    k_         = static_cast<int>(k);
    rows_      = static_cast<int>(rows);
    cols_      = static_cast<int>(cols);
    N_         = static_cast<int>(N);
    pivots_    = std::move(pivots);
    distances_ = std::move(distances);
    ready_     = true;

    double size_mb = (4.0 * k + 4.0 * N * k) / (1024.0 * 1024.0);
    std::cerr << "[DH] loaded " << chosen_dir
              << " shards=" << shards.size()
              << " k=" << k_
              << " rows=" << rows_
              << " cols=" << cols_
              << " size_mb=" << static_cast<int>(size_mb + 0.5) << "\n";
}

int DHTable::h(int s, int t) const {
    if (!ready_) return 0;
    int best = 0;
    const int32_t* ds = distances_.data() + static_cast<ptrdiff_t>(s) * k_;
    const int32_t* dt = distances_.data() + static_cast<ptrdiff_t>(t) * k_;
    for (int p = 0; p < k_; ++p) {
        if (ds[p] == INT32_MAX || dt[p] == INT32_MAX) continue;
        int diff = ds[p] - dt[p];
        if (diff < 0) diff = -diff;
        if (diff > best) best = diff;
    }
    return best;
}

}  // namespace DefaultPlanner
