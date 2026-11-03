#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace DefaultPlanner {

class DHTable {
public:
    static DHTable& instance();

    // Try to locate and load the DH binary for the given map_name.
    // Silently no-ops if any step fails (missing file, bad magic, short read).
    // Idempotent: subsequent calls return immediately once loaded.
    void try_load(const std::string& map_name);

    bool ready() const { return ready_; }

    // max_p | D[s][p] - D[t][p] | over k pivots. Returns 0 when not loaded, so
    // callers should always combine with manhattan via std::max to get a
    // strictly-dominant fallback.
    int h(int s, int t) const;

    int num_pivots() const { return k_; }
    int num_cells()  const { return N_; }

private:
    DHTable() = default;

    bool ready_ = false;
    int k_ = 0;
    int rows_ = 0, cols_ = 0;
    int N_ = 0;
    std::vector<uint32_t> pivots_;      // length k
    std::vector<int32_t>  distances_;   // length N*k, CELL-MAJOR: D[cell * k + pivot]
};

}  // namespace DefaultPlanner
