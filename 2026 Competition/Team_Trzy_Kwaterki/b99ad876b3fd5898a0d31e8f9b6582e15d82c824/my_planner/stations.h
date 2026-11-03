#pragma once

// Staging stations: preprocess-computed parking/loiter sites for taskless
// agents (tau-starved on huge maps, throttle-parked on dense medium maps).
//
// Idle agents standing wherever they finished are corridor obstacles and are
// far from future work. Stations are openness-preferring, farthest-point-
// spread free cells; each carries a small list of nearby parking cells so a
// crowd disperses instead of stacking on one target.
//
// build() runs once at preprocess (after BlockOracle::build_apsp when
// available — distances then come from the oracle). All queries afterwards
// are read-only and thread-safe.

#include <vector>

namespace Stations {

void build(const std::vector<int>& map, int rows, int cols);

bool built();

// Stable parking target for this agent from its current location: nearest
// station by oracle distance, then a hash-dispersed cell from that station's
// parking list. Returns -1 if unavailable.
int parking_cell(int agent_id, int loc);

// Free 8-neighbor count of a cell (0..8); 0 for obstacles/out of range.
// Cheap corridor detector for routing penalties (<=2 means 1-wide corridor
// or dead end).
int openness(int cell);

}  // namespace Stations
