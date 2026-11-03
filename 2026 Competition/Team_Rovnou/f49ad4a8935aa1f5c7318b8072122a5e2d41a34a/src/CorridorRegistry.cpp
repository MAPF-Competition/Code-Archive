#include "CorridorRegistry.h"
#include <queue>
#include <iostream>

CorridorRegistry g_corridor_registry;

void CorridorRegistry::build(const std::vector<int>& map, int rows, int cols) {
    map_rows = rows;
    map_cols = cols;
    int n = rows * cols;

    std::vector<int> degree(n, 0);
    std::vector<std::vector<int>> neighbors(n);
    for (int loc = 0; loc < n; loc++) {
        if (map[loc] == 1) continue;
        int r = loc / cols, c = loc % cols;
        auto add = [&](int nl) { if (nl >= 0 && nl < n && map[nl] == 0) neighbors[loc].push_back(nl); };
        if (c + 1 < cols) add(loc + 1);
        if (r + 1 < rows) add(loc + cols);
        if (c > 0) add(loc - 1);
        if (r > 0) add(loc - cols);
        degree[loc] = static_cast<int>(neighbors[loc].size());
    }

    cell_to_corridor.assign(n, -1);
    std::vector<bool> visited(n, false);
    int cid = 0;
    for (int loc = 0; loc < n; loc++) {
        if (map[loc] == 1 || degree[loc] != 2 || visited[loc]) continue;
        CorridorInfo cor; cor.id = cid; cor.hub_a = cor.hub_b = -1;
        std::queue<int> q; q.push(loc); visited[loc] = true;
        while (!q.empty()) {
            int cur = q.front(); q.pop();
            cor.body.push_back(cur); cell_to_corridor[cur] = cid;
            for (int nb : neighbors[cur]) {
                if (degree[nb] == 2 && !visited[nb]) { visited[nb] = true; q.push(nb); }
                else if (degree[nb] >= 3) { if (cor.hub_a < 0) cor.hub_a = nb; else if (nb != cor.hub_a) cor.hub_b = nb; }
            }
        }
        cor.length = static_cast<int>(cor.body.size());
        corridors.push_back(cor); cid++;
    }

    entry_edges.clear();
    for (const auto& cor : corridors) {
        for (int body_cell : cor.body) {
            for (int nb : neighbors[body_cell]) {
                if (nb == cor.hub_a) entry_edges[edge_key(nb, body_cell)] = {cor.id, 0};
                else if (nb == cor.hub_b) entry_edges[edge_key(nb, body_cell)] = {cor.id, 1};
            }
        }
    }
    std::cerr << "[CorridorRegistry] " << corridors.size() << " corridors, "
              << entry_edges.size() << " entry edges" << std::endl;
}

int CorridorRegistry::check_entering(int curr_loc, int next_loc) const {
    auto it = entry_edges.find(edge_key(curr_loc, next_loc));
    return (it != entry_edges.end()) ? it->second.corridor_id : -1;
}

int CorridorRegistry::entry_direction(int curr_loc, int next_loc) const {
    auto it = entry_edges.find(edge_key(curr_loc, next_loc));
    return (it != entry_edges.end()) ? it->second.direction : -1;
}
