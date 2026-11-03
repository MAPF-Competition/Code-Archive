#pragma once
#include <algorithm>
#include <cstdint>
#include <vector>

#include "../core/fleet_state.h"
#include "../mid/commit_pipeline.h"
#include "../mid/guide_path_pool.h"

namespace rovnou {

struct StagedQueue {
    std::vector<Cell> cells;
};

struct StagedQueues {
    std::vector<StagedQueue> per_agent;
};

struct CommitAssembly {
    GuidePathPool pool;
    StagedQueues queues;
    CommitPipeline pipeline;
    std::uint32_t admitted_actions = 0;
    std::uint32_t empty_agents = 0;
};

class CommitAssembler {
  public:
    static CommitAssembly assemble(const FleetState& fleet,
                                   const GuidePathPool& pool,
                                   const CommitPipeline& pipeline) {
        CommitAssembly result;
        result.pool = pool;
        result.queues.per_agent.resize(fleet.loc.size());

        std::vector<GuideCursorAdvance> advances;
        advances.reserve(fleet.loc.size());
        for (AgentId agent = 0;
             agent < static_cast<AgentId>(fleet.loc.size()); ++agent) {
            const size_t index = static_cast<size_t>(agent);
            if (fleet.admit_state[index] != AdmitState::kActive ||
                index >= pool.slab.size()) {
                ++result.empty_agents;
                continue;
            }
            const GuidePath& path = pool.slab[index];
            const std::uint16_t emitted =
                emit_agent_queue(path, pipeline.staged_depth_max,
                                 result.queues.per_agent[index]);
            if (emitted == 0) {
                ++result.empty_agents;
                continue;
            }
            result.admitted_actions += emitted;
            advances.push_back(GuideCursorAdvance{agent, emitted});
        }

        result.pool = pool.with_cursor_advances(advances);
        const float depth = fleet.K <= 0
                                ? 0.0F
                                : static_cast<float>(result.admitted_actions) /
                                      static_cast<float>(fleet.K);
        const float admission_per_tick =
            static_cast<float>(result.admitted_actions) /
            static_cast<float>(std::max(1, pipeline.cadence_ticks));
        result.pipeline = pipeline.with_observation(
            depth, admission_per_tick, result.empty_agents > 0);
        return result;
    }

  private:
    static std::uint16_t emit_agent_queue(const GuidePath& path,
                                          int staged_depth_max,
                                          StagedQueue& queue) {
        if (path.cells.empty() || staged_depth_max <= 0) return 0;
        const size_t first = static_cast<size_t>(path.cursor) + 1;
        if (first >= path.cells.size()) return 0;
        const size_t count = std::min<size_t>(
            static_cast<size_t>(staged_depth_max), path.cells.size() - first);
        queue.cells.assign(path.cells.begin() + static_cast<long>(first),
                           path.cells.begin() +
                               static_cast<long>(first + count));
        return static_cast<std::uint16_t>(count);
    }
};

}  // namespace rovnou
