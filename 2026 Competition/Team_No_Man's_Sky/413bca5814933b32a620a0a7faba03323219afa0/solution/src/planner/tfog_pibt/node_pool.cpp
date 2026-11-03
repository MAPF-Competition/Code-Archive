#include <planner/tfog_pibt/node_pool.hpp>


namespace straple {

namespace tfog_pibt {

void NodePool::reserve_for_map(int map_size) {
    slots_.assign(static_cast<size_t>(map_size), SearchNode{});
    current_label_ = 0;
}

void NodePool::start_new_search() {
    current_label_ += 1;
}

bool NodePool::is_seen(int location) const {
    if (location < 0 || location >= static_cast<int>(slots_.size())) {
        return false;
    }
    const SearchNode &slot = slots_[static_cast<size_t>(location)];
    return slot.label == current_label_ && slot.location == location;
}

SearchNode *NodePool::get(int location) {
    return &slots_[static_cast<size_t>(location)];
}

SearchNode *NodePool::open_node(int location, int g_value, int h_value, int contraflow,
                                int vertex_load, int depth) {
    SearchNode *slot = &slots_[static_cast<size_t>(location)];
    slot->reset();
    slot->label = current_label_;
    slot->location = location;
    slot->g_value = g_value;
    slot->h_value = h_value;
    slot->contraflow = contraflow;
    slot->vertex_load = vertex_load;
    slot->depth = depth;
    return slot;
}

}// namespace tfog_pibt

}// namespace straple
