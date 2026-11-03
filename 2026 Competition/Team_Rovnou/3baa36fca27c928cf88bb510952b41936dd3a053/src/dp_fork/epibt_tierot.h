#pragma once
#include "epibt_probe.h"
// ============================================================================
// OP2: TIE-LEVEL ROTATION-AWARE OBJECTIVE (LORR_EPIBT_TIEROT, default OFF).
//
// The OP1 discriminator (op_gen_var.h) proved EPIBT's distance-only op
// acceptance leaves a modest, openness-monotone rotation headroom: among ops
// that TIE on the distance key it can pick a rotation-heavier one (rand 6.7% /
// warehouse 0.6% of adoptions), which tracks OP0's openness-monotone regression
// (rand -30% / warehouse -5%). OP2 breaks distance ties by rotation.
//
// Why this is SAFE (distinct from the refuted straight_op / flow_op arms):
// rotation enters ONLY as a SUB-UNIT tie-break under the dominant distance key,
// so it can NEVER select a worse-distance endpoint -- the "iron failure mode"
// the shipped straight_op guard sidesteps by pricing rotation only under flow
// pressure. This is the H-C / SM2(b)-phi lesson made concrete: guidance and
// rotation belong at the tie level, never the primary driver.
//
// tierot_key(score_key, rot) = score_key * 4 + clamp(rot, 0, 3): distance
// dominates (x4 keeps every distinct score_key an order apart from the 0..3
// rotation sub-unit), rotation breaks exact ties, lower is better.
//
// Header-only, framework-free; tierot_key is pinned by
// tests/epibt_tierot_test.cpp. Determinism (R5): pure integer arithmetic.
// ============================================================================

#include <cstdlib>
#include <cstring>

namespace DPFork {
namespace EpibtTierot {

inline bool enabled() {
    static const int v = [] {
        const char* p = std::getenv("LORR_EPIBT_TIEROT");
        if (p == nullptr) return 0;
        return (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) ? 1 : 0;
    }();
    return v != 0 || DPFork::EpibtProbe::map_ref();  // probe = full stack
}

inline long long tierot_key(long long score_key, int rot) {
    if (rot < 0) rot = 0;
    if (rot > 3) rot = 3;
    return score_key * 4 + rot;
}

}  // namespace EpibtTierot
}  // namespace DPFork
