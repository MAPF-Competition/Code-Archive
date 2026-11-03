#pragma once

#include <environment/environment.hpp>
#include <planner/tfog_pibt/types.hpp>

#include <deque>
#include <utility>
#include <vector>


namespace straple {

namespace tfog_pibt {

// Distance-from-source-to-(point-on-path) + (path-leftover-to-goal).
// Заменяет d2p из оригинального TFO: используется PIBT, чтобы тянуть агентов
// обратно к назначенной guide-trajectory, а не к голому таргету по HM.
class PathDistanceTable {
public:
    void prepare(const Environment *env);

    void rebuild_from_path(const Environment *env, const Path &path);

    // BFS-расширяет таблицу до тех пор, пока source не получит значение
    // (или очередь не опустеет). Возвращает {dist_to_path, dist_along_path}.
    std::pair<int, int> probe(const AdjacencyList &adjacency, int source);

    [[nodiscard]] int total_to_goal(const AdjacencyList &adjacency, int source);

    [[nodiscard]] bool empty() const {
        return entries_.empty();
    }

private:
    int label_ = 0;
    std::vector<PathDistEntry> entries_;
    std::deque<PathDistEntry> open_;
};

}// namespace tfog_pibt

}// namespace straple
