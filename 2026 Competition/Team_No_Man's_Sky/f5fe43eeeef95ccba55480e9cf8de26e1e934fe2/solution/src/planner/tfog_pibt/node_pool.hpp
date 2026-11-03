#pragma once

#include <planner/tfog_pibt/search_node.hpp>

#include <vector>


namespace straple {

namespace tfog_pibt {

class NodePool {
public:
    NodePool() = default;

    void reserve_for_map(int map_size);

    void start_new_search();

    [[nodiscard]] bool is_seen(int location) const;

    [[nodiscard]] SearchNode *get(int location);

    SearchNode *open_node(int location, int g_value, int h_value, int contraflow,
                          int vertex_load, int depth);

private:
    std::vector<SearchNode> slots_;
    int current_label_ = 0;
};

}// namespace tfog_pibt

}// namespace straple
