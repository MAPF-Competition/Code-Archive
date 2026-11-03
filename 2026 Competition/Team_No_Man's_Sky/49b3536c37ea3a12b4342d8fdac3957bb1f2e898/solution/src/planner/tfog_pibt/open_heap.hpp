#pragma once

#include <planner/tfog_pibt/search_node.hpp>

#include <cstdint>
#include <vector>


namespace straple {

namespace tfog_pibt {

template<class Comparator>
class OpenHeap {
public:
    OpenHeap() = default;

    void clear() {
        slots_.clear();
    }

    [[nodiscard]] bool empty() const {
        return slots_.empty();
    }

    [[nodiscard]] uint32_t size() const {
        return static_cast<uint32_t>(slots_.size());
    }

    void push(SearchNode *node) {
        node->heap_index = static_cast<uint32_t>(slots_.size());
        slots_.push_back(node);
        sift_up(node->heap_index);
    }

    SearchNode *pop() {
        SearchNode *top = slots_.front();
        const size_t last_index = slots_.size() - 1;
        if (last_index > 0) {
            slots_[0] = slots_[last_index];
            slots_[0]->heap_index = 0;
        }
        slots_.pop_back();
        if (!slots_.empty()) {
            sift_down(0);
        }
        return top;
    }

    void decrease_key(SearchNode *node) {
        sift_up(node->heap_index);
    }

private:
    Comparator comparator_;
    std::vector<SearchNode *> slots_;

    void sift_up(uint32_t index) {
        while (index > 0) {
            const uint32_t parent = (index - 1) >> 1u;
            if (!comparator_(*slots_[index], *slots_[parent])) {
                break;
            }
            swap(index, parent);
            index = parent;
        }
    }

    void sift_down(uint32_t index) {
        const uint32_t total = static_cast<uint32_t>(slots_.size());
        while (true) {
            const uint32_t left_child = (index << 1u) + 1u;
            const uint32_t right_child = left_child + 1u;
            uint32_t best = index;
            if (left_child < total && comparator_(*slots_[left_child], *slots_[best])) {
                best = left_child;
            }
            if (right_child < total && comparator_(*slots_[right_child], *slots_[best])) {
                best = right_child;
            }
            if (best == index) {
                break;
            }
            swap(index, best);
            index = best;
        }
    }

    void swap(uint32_t a, uint32_t b) {
        SearchNode *node_a = slots_[a];
        SearchNode *node_b = slots_[b];
        slots_[a] = node_b;
        slots_[b] = node_a;
        node_b->heap_index = a;
        node_a->heap_index = b;
    }
};

}// namespace tfog_pibt

}// namespace straple
