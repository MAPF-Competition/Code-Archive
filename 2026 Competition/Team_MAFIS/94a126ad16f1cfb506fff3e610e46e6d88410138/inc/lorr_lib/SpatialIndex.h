#pragma once

#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace lorr {

// 2-D bucket hash over integer grid cells. Buckets are 16x16 by default.
// insert/remove are O(1). k_nearest expands shells outward from the query bucket
// until k items are collected (approximate, grid-Chebyshev order).
class SpatialIndex {
public:
    SpatialIndex(int rows, int cols, int bucket_size = 16);

    void insert(int id, int cell);           // cell = row * cols + col
    void remove(int id);
    void clear();
    int  size() const { return id_to_cell_.size(); }

    // Returns up to k nearest ids by grid Chebyshev distance from query cell.
    // Order is ascending distance; ties broken by id.
    std::vector<int> k_nearest(int query_cell, int k) const;

private:
    int rows_, cols_, bs_;
    std::unordered_map<int, int> id_to_cell_;
    std::unordered_map<std::int64_t, std::unordered_set<int>> buckets_;

    std::int64_t bucket_key(int r, int c) const;
};

}  // namespace lorr
