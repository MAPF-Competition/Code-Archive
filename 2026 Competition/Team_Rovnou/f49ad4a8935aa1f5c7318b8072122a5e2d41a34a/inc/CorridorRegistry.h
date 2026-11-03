#pragma once
// CorridorRegistry: corridor extraction + edge-based entry detection.
// Read-only after build. No runtime state. No execution-side intervention.

#include <vector>
#include <unordered_map>
#include <cstdint>

struct CorridorInfo {
    int id;
    int hub_a, hub_b;       // intersection cells (-1 if dead end)
    std::vector<int> body;  // deg-2 cells
    int length;
};

struct EntryEdgeInfo {
    int corridor_id;
    int direction;  // 0=from hub_a, 1=from hub_b
};

class CorridorRegistry {
public:
    std::vector<int> cell_to_corridor;
    std::unordered_map<uint64_t, EntryEdgeInfo> entry_edges;
    std::vector<CorridorInfo> corridors;
    int map_rows = 0, map_cols = 0;
    bool protocol_active = false;

    void build(const std::vector<int>& map, int rows, int cols);
    void activate() { protocol_active = true; }
    bool is_active() const { return protocol_active && !corridors.empty(); }

    int check_entering(int curr_loc, int next_loc) const;
    int entry_direction(int curr_loc, int next_loc) const;

private:
    static uint64_t edge_key(int from, int to) {
        return (static_cast<uint64_t>(static_cast<unsigned>(from)) << 32) |
               static_cast<unsigned>(to);
    }
};

extern CorridorRegistry g_corridor_registry;
