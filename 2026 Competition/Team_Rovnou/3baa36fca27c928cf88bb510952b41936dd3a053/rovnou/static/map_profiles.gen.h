// GENERATED from rovnou/maps.yaml by scripts/gen_map_profiles.py.
// DO NOT EDIT -- edit maps.yaml and rerun the generator.
#pragma once
#include <cstddef>

namespace rovnou {

struct MapProfileEntry {
    int rows;
    int cols;
    bool run;
    bool flow;
    bool lanes;
    int flow_lambda;
    int lanes_penalty;
    const char* name;
};

inline constexpr MapProfileEntry kMapProfiles[] = {
    {64, 64, false, true, false, 4, 10, "random-64-64-10"},
    {140, 500, false, false, true, 4, 10, "warehouse"},
};
inline constexpr std::size_t kMapProfileCount =
    sizeof(kMapProfiles) / sizeof(kMapProfiles[0]);
inline constexpr bool kDefaultDispatch = true;

}  // namespace rovnou
