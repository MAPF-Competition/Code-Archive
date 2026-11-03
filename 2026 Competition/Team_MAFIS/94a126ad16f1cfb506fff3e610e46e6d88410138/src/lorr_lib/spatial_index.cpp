#include "lorr_lib/SpatialIndex.h"

#include <algorithm>
#include <cmath>

namespace lorr {

SpatialIndex::SpatialIndex(int rows, int cols, int bucket_size)
    : rows_(rows), cols_(cols), bs_(bucket_size) {}

std::int64_t SpatialIndex::bucket_key(int r, int c) const {
    return (std::int64_t)(r / bs_) * (cols_ / bs_ + 2) + (c / bs_);
}

void SpatialIndex::insert(int id, int cell) {
    id_to_cell_[id] = cell;
    int r = cell / cols_, c = cell % cols_;
    buckets_[bucket_key(r, c)].insert(id);
}

void SpatialIndex::remove(int id) {
    auto it = id_to_cell_.find(id);
    if (it == id_to_cell_.end()) return;
    int cell = it->second;
    int r = cell / cols_, c = cell % cols_;
    auto bk = bucket_key(r, c);
    auto bit = buckets_.find(bk);
    if (bit != buckets_.end()) {
        bit->second.erase(id);
        if (bit->second.empty()) buckets_.erase(bit);
    }
    id_to_cell_.erase(it);
}

void SpatialIndex::clear() {
    id_to_cell_.clear();
    buckets_.clear();
}

std::vector<int> SpatialIndex::k_nearest(int query_cell, int k) const {
    struct Item { int id; int dist; };
    std::vector<Item> candidates;
    int qr = query_cell / cols_, qc = query_cell % cols_;
    int max_radius = std::max(rows_, cols_) / bs_ + 1;

    for (int radius = 0; radius <= max_radius && (int)candidates.size() < k * 4; ++radius) {
        for (int dr = -radius; dr <= radius; ++dr) {
            for (int dc = -radius; dc <= radius; ++dc) {
                if (std::max(std::abs(dr), std::abs(dc)) != radius) continue;
                int br = qr + dr * bs_;
                int bc = qc + dc * bs_;
                if (br < 0 || br >= rows_ || bc < 0 || bc >= cols_) continue;
                auto it = buckets_.find(bucket_key(br, bc));
                if (it == buckets_.end()) continue;
                for (int id : it->second) {
                    int cell = id_to_cell_.at(id);
                    int r = cell / cols_, c = cell % cols_;
                    int d = std::max(std::abs(r - qr), std::abs(c - qc));
                    candidates.push_back({id, d});
                }
            }
        }
        if ((int)candidates.size() >= k * 2) break;  // enough for tie-break
    }

    std::sort(candidates.begin(), candidates.end(), [](const Item& a, const Item& b) {
        if (a.dist != b.dist) return a.dist < b.dist;
        return a.id < b.id;
    });
    if ((int)candidates.size() > k) candidates.resize(k);

    std::vector<int> out;
    out.reserve(candidates.size());
    for (auto& i : candidates) out.push_back(i.id);
    return out;
}

}  // namespace lorr
