#include <planner/epibt/operations_map.hpp>

#include <utils/assert.hpp>

#include <array>
#include <tuple>


namespace straple {

namespace {

// Кольцо thread_local-буферов: возврат oneshot_*_path по ссылке безопасен, пока
// вызывающий держит ≤kRecomputeRing живых результатов ОДНОГО геттера разом
// (напр. poses_path + poses_path2 в MSEPIBTX).
constexpr uint32_t kRecomputeRing = 8;

} // namespace

std::tuple<Path, Path, Path> compute_op_paths(uint32_t node, const Operation &operation) {
    const uint32_t depth_count = static_cast<uint32_t>(operation.size());
    if (!node) {
        return {Path(depth_count, 0), Path(depth_count, 0), Path(depth_count, 0)};
    }
    Path nodes_path(depth_count, 0);
    Path edges_path(depth_count, 0);
    Path poses_path(depth_count, 0);

    for (uint32_t depth = 0; depth < depth_count; depth++) {
        auto action = operation[depth];
        uint32_t to_node = get_graph().get_to_node(node, static_cast<uint32_t>(action));
        uint32_t to_edge = get_graph().get_to_edge(node, static_cast<uint32_t>(action));

        if (!to_node) {
            return {Path(depth_count, 0), Path(depth_count, 0), Path(depth_count, 0)};
        }

        uint32_t to_pos = get_graph().get_pos(to_node).get_pos();

        nodes_path[depth] = to_node;
        edges_path[depth] = to_edge;
        poses_path[depth] = to_pos;

        node = to_node;
    }
    return {nodes_path, edges_path, poses_path};
}

const Path &oneshot_nodes_path(uint32_t node, uint32_t operation) {
    ASSERT(operation < get_operations().size(), 11, "invalid operation");
    static thread_local std::array<Path, kRecomputeRing> ring;
    static thread_local uint32_t ring_idx = 0;
    ring_idx = (ring_idx + 1u) % kRecomputeRing;
    ring[ring_idx] = std::get<0>(compute_op_paths(node, get_operations()[operation]));
    return ring[ring_idx];
}

const Path &oneshot_edges_path(uint32_t node, uint32_t operation) {
    ASSERT(operation < get_operations().size(), 13, "invalid operation");
    static thread_local std::array<Path, kRecomputeRing> ring;
    static thread_local uint32_t ring_idx = 0;
    ring_idx = (ring_idx + 1u) % kRecomputeRing;
    ring[ring_idx] = std::get<1>(compute_op_paths(node, get_operations()[operation]));
    return ring[ring_idx];
}

const Path &oneshot_poses_path(uint32_t node, uint32_t operation) {
    ASSERT(operation < get_operations().size(), 15, "invalid operation");
    static thread_local std::array<Path, kRecomputeRing> ring;
    static thread_local uint32_t ring_idx = 0;
    ring_idx = (ring_idx + 1u) % kRecomputeRing;
    ring[ring_idx] = std::get<2>(compute_op_paths(node, get_operations()[operation]));
    return ring[ring_idx];
}

} // namespace straple
