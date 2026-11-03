#include <planner/causal_pibt/memory.hpp>

#include <utils/assert.hpp>


namespace straple {

using namespace CausalPlanner;

MemoryPool::MemoryPool() {
    size = 0;
    index = 0;
    nodes = nullptr;
    label = 0;
}

void MemoryPool::init(int size) {
    this->size = size;
    index = 0;
    label = 0;
    nodes = new s_node[size];
    ready = true;
}

bool MemoryPool::is_ready() {
    return ready;
}

bool MemoryPool::has_node(int id) {
    ASSERT(id < size, 1, "range out of memory pool size " + std::to_string(id) + "," + std::to_string(index) + "," + std::to_string(size));
    return nodes[id].label == label && nodes[id].id == id;
}

bool MemoryPool::is_closed(int id) {
    ASSERT(id < size, 1, "range out of memory pool size " + std::to_string(id) + "," + std::to_string(index) + "," + std::to_string(size));
    if (nodes[id].label != label) {
        return false;
    }
    return nodes[id].is_closed();
}

s_node *MemoryPool::get_node(int id) {
    ASSERT(id < size, 1, "range out of memory pool size " + std::to_string(id) + "," + std::to_string(index) + "," + std::to_string(size));
    ASSERT(nodes[id].label == label && nodes[id].id != -1, 1, "error node not generated yet");
    return &(nodes[id]);
}

void MemoryPool::close_node(int id) {
    ASSERT(id < size, 1, "range out of memory pool size " + std::to_string(id) + "," + std::to_string(index) + "," + std::to_string(size));
    ASSERT(nodes[id].label == label && nodes[id].id != -1, 1, "node not generated yet");
    nodes[id].close();
}

s_node *MemoryPool::generate_node(int id, int g, int h, int op_flow, int depth, int all_vertex_flow) {
    ASSERT(id < size, 1, "range out of memory pool size " + std::to_string(id) + "," + std::to_string(index) + "," + std::to_string(size));

    ASSERT(nodes[id].label != label || nodes[id].id == -1, 1, "node already generated " + std::to_string(id) + " (ready=" + std::to_string(static_cast<int>(is_ready())) + ", existing_id=" + std::to_string(nodes[id].id) + ")");
    nodes[id].reset();
    nodes[id].label = label;
    nodes[id].id = id;
    nodes[id].g = g;
    nodes[id].h = h;
    nodes[id].op_flow = op_flow;
    nodes[id].depth = depth;
    nodes[id].all_vertex_flow = all_vertex_flow;
    index++;
    return &(nodes[id]);
}

void MemoryPool::free_node(int id) {
    ASSERT(id < size, 43, "range out of memory pool size");
    ASSERT(nodes[id].id != -1, 44, "node not generated yet");
    nodes[id].reset();
    index--;
}

void MemoryPool::reset() {
    index = 0;
    label++;
}

MemoryPool::~MemoryPool() {
    if (nodes != nullptr) {
        delete[] nodes;
        nodes = nullptr;
    }
}

} // namespace straple

