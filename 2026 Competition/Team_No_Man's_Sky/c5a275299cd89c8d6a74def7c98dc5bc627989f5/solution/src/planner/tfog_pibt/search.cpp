#include <planner/tfog_pibt/search.hpp>

#include <planner/tfog_pibt/grid.hpp>
#include <planner/tfog_pibt/open_heap.hpp>
#include <planner/tfog_pibt/target_distance.hpp>


namespace straple {

namespace tfog_pibt {

bool find_traffic_aware_path(const Environment *env, const AdjacencyList &adjacency,
                             const std::vector<EdgeFlow> &flow, NodePool &pool,
                             int start, int goal, Path &out_path) {
    pool.start_new_search();

    if (start == goal) {
        out_path.clear();
        out_path.push_back(start);
        return true;
    }

    const int cols = env->cols;

    SearchNode *root = pool.open_node(start, 0, hm_distance(start, goal), 0, 0, 0);

    OpenHeap<SearchNodeOrdering> open;
    open.push(root);

    SearchNode *goal_node = nullptr;

    while (!open.empty()) {
        SearchNode *current = open.pop();
        current->closed = true;
        if (current->location == goal) {
            goal_node = current;
            break;
        }

        const int parent_direction = (current->parent != nullptr)
                                             ? direction_of(current->parent->location, current->location, cols)
                                             : -1;

        for (int neighbor: adjacency[static_cast<size_t>(current->location)]) {
            const int g_next = current->g_value + 1;
            const int h_next = hm_distance(neighbor, goal);
            const int direction = direction_of(current->location, neighbor, cols);
            if (direction < 0) {
                continue;
            }
            const int tie_score = (parent_direction != -1 && parent_direction != direction) ? 1 : 0;

            const int contra_direction = (direction + 2) % 4;
            const int outgoing = flow[static_cast<size_t>(current->location)].counts[direction] + 1;
            const int contra_step = outgoing * flow[static_cast<size_t>(neighbor)].counts[contra_direction];

            int vertex_step = 1;
            const EdgeFlow &neighbor_flow = flow[static_cast<size_t>(neighbor)];
            for (int j = 0; j < 4; j++) {
                vertex_step += neighbor_flow.counts[j];
            }
            vertex_step = (vertex_step - 1) / 2;

            const int contraflow_total = current->contraflow + contra_step;
            const int vertex_load_total = current->vertex_load + vertex_step;
            const int depth_next = current->depth + 1;

            if (!pool.is_seen(neighbor)) {
                SearchNode *opened = pool.open_node(neighbor, g_next, h_next,
                                                    contraflow_total, vertex_load_total, depth_next);
                opened->parent = current;
                opened->tie_score = tie_score;
                open.push(opened);
                continue;
            }

            SearchNode *existing = pool.get(neighbor);
            if (existing->closed) {
                continue;
            }
            const int candidate_total = g_next + h_next + contraflow_total + vertex_load_total;
            if (candidate_total >= existing->total_cost()) {
                continue;
            }
            existing->g_value = g_next;
            existing->h_value = h_next;
            existing->contraflow = contraflow_total;
            existing->vertex_load = vertex_load_total;
            existing->depth = depth_next;
            existing->parent = current;
            existing->tie_score = tie_score;
            open.decrease_key(existing);
        }
    }

    if (goal_node == nullptr) {
        return false;
    }

    out_path.assign(static_cast<size_t>(goal_node->depth) + 1, -1);
    SearchNode *cursor = goal_node;
    for (int idx = goal_node->depth; idx >= 0; idx--) {
        out_path[static_cast<size_t>(idx)] = cursor->location;
        cursor = cursor->parent;
    }
    return true;
}

}// namespace tfog_pibt

}// namespace straple
