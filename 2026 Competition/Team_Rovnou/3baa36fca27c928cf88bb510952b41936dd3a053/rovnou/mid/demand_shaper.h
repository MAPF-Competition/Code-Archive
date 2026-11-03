#pragma once
#include <algorithm>
#include <vector>

#include "../core/types.h"
#include "../static/region_graph.h"

namespace rovnou {

struct DemandShape {
    std::vector<TaskChain> selected;
    std::vector<float> region_quota;
};

struct DemandShaper {
    static DemandShape shape(const RegionGraph& regions,
                             const std::vector<TaskChain>& tasks,
                             size_t max_tasks) {
        DemandShape result;
        result.region_quota = regions.capacity_quota();

        struct RankedTask {
            TaskChain task;
            float quota = 0.0F;
            size_t input_index = 0;
        };

        std::vector<RankedTask> ranked;
        ranked.reserve(tasks.size());
        for (size_t i = 0; i < tasks.size(); ++i) {
            if (tasks[i].frontier.empty()) continue;
            const Cell destination = tasks[i].frontier.back();
            const int region = regions.region_of(destination);
            const float quota =
                region >= 0 && region < static_cast<int>(result.region_quota.size())
                    ? result.region_quota[static_cast<size_t>(region)]
                    : 0.0F;
            ranked.push_back(RankedTask{tasks[i], quota, i});
        }

        std::stable_sort(ranked.begin(), ranked.end(),
                         [](const RankedTask& a, const RankedTask& b) {
                             if (a.quota != b.quota) return a.quota > b.quota;
                             return a.input_index < b.input_index;
                         });
        const size_t take = std::min(max_tasks, ranked.size());
        result.selected.reserve(take);
        for (size_t i = 0; i < take; ++i) {
            result.selected.push_back(ranked[i].task);
        }
        return result;
    }
};

}  // namespace rovnou
