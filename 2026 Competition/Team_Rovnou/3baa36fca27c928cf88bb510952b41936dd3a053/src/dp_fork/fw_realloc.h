#pragma once

#include <cstdlib>
#include <cstring>

namespace DPFork::FWRealloc {

// FW budget reallocation experiment (docs/FW_ABOLISH_OR_KEEP_PLAN.md Step 2).
// ON means: do not run Frank-Wolfe this episode and spend the recovered budget
// in the existing restart-racing layer, with base-solution diversity implied.
inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_FW_REALLOC");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

}  // namespace DPFork::FWRealloc
