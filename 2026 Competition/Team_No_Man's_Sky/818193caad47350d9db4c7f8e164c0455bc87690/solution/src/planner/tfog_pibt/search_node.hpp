#pragma once

#include <cstdint>


namespace straple {

namespace tfog_pibt {

struct SearchNode {
    int label = 0;
    int location = -1;
    int g_value = 0;
    int h_value = 0;
    int contraflow = 0;
    int vertex_load = 0;
    int depth = 0;
    int tie_score = 0;// 0 — preferred, 1 — break of direction
    bool closed = false;
    SearchNode *parent = nullptr;
    uint32_t heap_index = 0;

    [[nodiscard]] int f_value() const {
        return g_value + h_value;
    }

    [[nodiscard]] int total_cost() const {
        return contraflow + vertex_load + g_value + h_value;
    }

    void reset() {
        location = -1;
        g_value = 0;
        h_value = 0;
        contraflow = 0;
        vertex_load = 0;
        depth = 0;
        tie_score = 0;
        closed = false;
        parent = nullptr;
        heap_index = 0;
    }
};

struct SearchNodeOrdering {
    bool operator()(const SearchNode &lhs, const SearchNode &rhs) const {
        const int lhs_total = lhs.total_cost();
        const int rhs_total = rhs.total_cost();
        if (lhs_total != rhs_total) {
            return lhs_total < rhs_total;
        }
        if (lhs.f_value() != rhs.f_value()) {
            return lhs.f_value() < rhs.f_value();
        }
        if (lhs.g_value != rhs.g_value) {
            return lhs.g_value > rhs.g_value;
        }
        if (lhs.tie_score != rhs.tie_score) {
            return lhs.tie_score < rhs.tie_score;
        }
        return false;
    }
};

}// namespace tfog_pibt

}// namespace straple
