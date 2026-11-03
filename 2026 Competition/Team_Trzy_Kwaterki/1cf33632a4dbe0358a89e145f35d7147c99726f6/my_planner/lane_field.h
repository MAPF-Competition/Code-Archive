#pragma once

// LaneField (DESIGN_v7 C1/C2): precomputed soft one-way lanes for narrow
// passages. mask bit d set on cell x = "moving in direction d INTO x is
// wrong-way" (direction indexing matches GeoPIBT: E=0 S=1 W=2 N=3). Data is
// embedded per-map (utils/gen_lane_field.py emits lanes_<map>.h) and matched
// by grid dimensions — no file paths at eval. LORR_LANE_FILE=path overrides
// with a text field for experiment maps (gauntlets). Embedded binding is
// OPT-IN via LORR_GEO_LANES=1 (E53: step-penalty lanes refuted; default
// behavior must stay byte-identical to v6 until a directed-oracle variant
// beats the gauntlet bar of 153).

#include "SharedEnv.h"
#include <cstdint>
#include <vector>

namespace LaneField {

// idempotent; binds lane data on first call if the map matches
void ensure(const SharedEnvironment* env);
bool active();

extern std::vector<uint8_t> g_mask;    // penalized-direction bits per cell
extern std::vector<uint8_t> g_width;   // passage width (0 = no lane data)

inline bool wrong_way(int cell, int dir, int wmax)
{
    return !g_mask.empty() && g_width[cell] <= wmax &&
           (g_mask[cell] >> dir & 1);
}

// narrow lane cell (width<=2): hard head-on gate candidates
inline bool narrow(int cell)
{
    return !g_mask.empty() && g_width[cell] != 0 && g_width[cell] <= 2;
}

}  // namespace LaneField
