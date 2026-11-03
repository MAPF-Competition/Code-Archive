#pragma once
// Compressed corridor network model for capacity estimation.
// Built from CorridorRegistry data. Static after initialization.

#include <vector>
#include <cassert>

struct CorridorResource {
    int segment_id;       // corridor ID from CorridorRegistry
    int capacity;         // = body.size() (agents that fit simultaneously)
    int traverse_time;    // = capacity * 10 ticks (FW action = 10 ticks)
    int mouth_a;          // hub cell at one end
    int mouth_b;          // hub cell at other end
};

struct JunctionResource {
    int cell;
    int degree;
    std::vector<int> adj_corridors;  // connected corridor IDs
};

struct CorridorNetwork {
    std::vector<CorridorResource> corridors;
    std::vector<JunctionResource> junctions;

    // Build from raw corridor data (hub, body, capacity).
    // For standalone testing, corridors can be added directly.
    void add_corridor(int id, int capacity, int mouth_a, int mouth_b) {
        CorridorResource cr;
        cr.segment_id = id;
        cr.capacity = capacity;
        cr.traverse_time = capacity * 10;  // 10 ticks per FW action
        cr.mouth_a = mouth_a;
        cr.mouth_b = mouth_b;
        corridors.push_back(cr);
    }

    int num_corridors() const { return static_cast<int>(corridors.size()); }
};
