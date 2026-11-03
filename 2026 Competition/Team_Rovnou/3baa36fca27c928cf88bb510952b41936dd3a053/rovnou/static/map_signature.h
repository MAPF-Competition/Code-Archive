#pragma once
#include <cstdint>
#include <string>

#include "../core/grid.h"
#include "../core/types.h"

namespace rovnou {

struct MapPinDefaults {
    int kstar_init = 0;
    int push_bound = 4000;
    int staged_depth_max = 3;
    bool use_open_map_partition = false;
};

class MapSignatureBuilder {
  public:
    static MapSignature from_grid(const Grid& grid) {
        std::uint64_t hash = kOffset;
        hash = mix(hash, static_cast<std::uint64_t>(grid.rows));
        hash = mix(hash, static_cast<std::uint64_t>(grid.cols));
        for (char walkable : grid.walk) {
            hash = mix(hash, walkable != 0 ? 1U : 0U);
        }
        return MapSignature{hash};
    }

    static MapSignature from_movingai_text(const std::string& text) {
        Grid grid;
        if (!Grid::parse(text, grid)) return MapSignature{};
        return from_grid(grid);
    }

    static MapPinDefaults safe_defaults(MapSignature, int num_agents) {
        MapPinDefaults pins;
        pins.kstar_init = num_agents < 0 ? 0 : num_agents;
        return pins;
    }

  private:
    static constexpr std::uint64_t kOffset = 1469598103934665603ULL;
    static constexpr std::uint64_t kPrime = 1099511628211ULL;

    static std::uint64_t mix(std::uint64_t hash, std::uint64_t value) {
        for (int byte = 0; byte < 8; ++byte) {
            const std::uint64_t part = (value >> (byte * 8)) & 0xFFULL;
            hash ^= part;
            hash *= kPrime;
        }
        return hash;
    }
};

}  // namespace rovnou
