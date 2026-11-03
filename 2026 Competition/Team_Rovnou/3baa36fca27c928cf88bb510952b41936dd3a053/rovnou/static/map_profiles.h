#pragma once
// Per-map profile lookup over the generated table (rovnou/maps.yaml ->
// map_profiles.gen.h). Match key = the map's dimensions (rows x cols), the
// eval-legal signature (dp_fork map_config.h uses the same idea). Pure lookup,
// stdlib-only, eval-safe.
#include <cstddef>

#include "map_profiles.gen.h"

namespace rovnou {

struct ResolvedMapProfile {
    bool matched = false;
    bool run = false;
    bool flow = false;
    bool lanes = false;
    int flow_lambda = 4;
    int lanes_penalty = 10;
    const char* name = "";
};

inline ResolvedMapProfile lookup_map_profile(int rows, int cols) {
    ResolvedMapProfile r;
    for (std::size_t i = 0; i < kMapProfileCount; ++i) {
        const MapProfileEntry& e = kMapProfiles[i];
        if (e.rows == rows && e.cols == cols) {
            r.matched = true;
            r.run = e.run;
            r.flow = e.flow;
            r.lanes = e.lanes;
            r.flow_lambda = e.flow_lambda;
            r.lanes_penalty = e.lanes_penalty;
            r.name = e.name;
            return r;
        }
    }
    return r;
}

inline bool default_dispatch() { return kDefaultDispatch; }

}  // namespace rovnou
