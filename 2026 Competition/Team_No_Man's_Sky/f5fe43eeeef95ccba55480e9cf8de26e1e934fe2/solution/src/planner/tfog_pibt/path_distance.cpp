#include <planner/tfog_pibt/path_distance.hpp>


namespace straple {

namespace tfog_pibt {

void PathDistanceTable::prepare(const Environment *env) {
    if (entries_.size() != env->map.size()) {
        entries_.assign(env->map.size(), PathDistEntry{});
    }
}

void PathDistanceTable::rebuild_from_path(const Environment *env, const Path &path) {
    prepare(env);
    label_ += 1;
    open_.clear();

    int dist_along_path = 0;
    for (int idx = static_cast<int>(path.size()) - 1; idx >= 0; idx--) {
        const int loc = path[static_cast<size_t>(idx)];
        PathDistEntry entry;
        entry.label = label_;
        entry.location = loc;
        entry.dist_to_path = 0;
        entry.dist_along_path = dist_along_path;
        entries_[static_cast<size_t>(loc)] = entry;
        open_.push_back(entry);
        dist_along_path += 1;
    }
}

std::pair<int, int> PathDistanceTable::probe(const AdjacencyList &adjacency, int source) {
    if (source < 0 || source >= static_cast<int>(entries_.size())) {
        return {kInfDistance, 0};
    }

    PathDistEntry &cached = entries_[static_cast<size_t>(source)];
    if (cached.label == label_ && cached.dist_to_path < kInfDistance) {
        return {cached.dist_to_path, cached.dist_along_path};
    }

    while (!open_.empty()) {
        const PathDistEntry curr = open_.front();
        open_.pop_front();
        const int next_dist_to_path = curr.dist_to_path + 1;
        for (int neighbor: adjacency[static_cast<size_t>(curr.location)]) {
            PathDistEntry &slot = entries_[static_cast<size_t>(neighbor)];
            if (slot.label == label_ && next_dist_to_path >= slot.dist_to_path) {
                continue;
            }
            slot.label = label_;
            slot.location = neighbor;
            slot.dist_to_path = next_dist_to_path;
            slot.dist_along_path = curr.dist_along_path;
            open_.push_back(slot);
        }
        if (curr.location == source) {
            return {curr.dist_to_path, curr.dist_along_path};
        }
    }
    return {kInfDistance, 0};
}

int PathDistanceTable::total_to_goal(const AdjacencyList &adjacency, int source) {
    const std::pair<int, int> parts = probe(adjacency, source);
    if (parts.first >= kInfDistance) {
        return kInfDistance;
    }
    return parts.first + parts.second;
}

}// namespace tfog_pibt

}// namespace straple
