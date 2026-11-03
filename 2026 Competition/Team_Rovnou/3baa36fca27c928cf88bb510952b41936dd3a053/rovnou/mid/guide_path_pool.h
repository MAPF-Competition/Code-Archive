#pragma once
#include <algorithm>
#include <cstdint>
#include <vector>

#include "../core/types.h"

namespace rovnou {

constexpr int kMaxGuideLen = 512;

struct GuidePath {
    std::uint32_t gen = 0;
    std::uint16_t len = 0;
    std::uint16_t cursor = 0;
    std::vector<Cell> cells;

    Cell current_target() const {
        if (cells.empty()) return kNoCell;
        const size_t index = std::min<size_t>(cursor, cells.size() - 1);
        return cells[index];
    }
};

struct GuidePathUpdate {
    AgentId agent = kNoAgent;
    std::vector<Cell> cells;
};

struct GuideCursorAdvance {
    AgentId agent = kNoAgent;
    std::uint16_t steps = 0;
};

struct GuidePathPool {
    std::vector<GuidePath> slab;
    std::uint32_t epoch = 0;

    static GuidePathPool make(size_t agents) {
        GuidePathPool pool;
        pool.slab.resize(agents);
        return pool;
    }

    GuidePathPool with_path(AgentId agent,
                            const std::vector<Cell>& cells) const {
        return with_paths({GuidePathUpdate{agent, cells}});
    }

    GuidePathPool with_paths(const std::vector<GuidePathUpdate>& updates) const {
        GuidePathPool next = *this;
        AgentId max_agent = kNoAgent;
        int valid_updates = 0;
        for (const GuidePathUpdate& update : updates) {
            if (update.agent < 0 || update.cells.empty()) continue;
            max_agent = std::max(max_agent, update.agent);
            ++valid_updates;
        }
        if (valid_updates == 0) return next;
        if (static_cast<size_t>(max_agent) >= next.slab.size()) {
            next.slab.resize(static_cast<size_t>(max_agent) + 1);
        }
        for (const GuidePathUpdate& update : updates) {
            if (update.agent < 0 || update.cells.empty()) continue;
            GuidePath path;
            const size_t agent_index = static_cast<size_t>(update.agent);
            path.gen = next.slab[agent_index].gen + 1;
            path.cursor = 0;
            path.cells.assign(update.cells.begin(),
                              update.cells.begin() +
                                  std::min<size_t>(update.cells.size(),
                                                   kMaxGuideLen));
            path.len = static_cast<std::uint16_t>(path.cells.size());
            next.slab[agent_index] = path;
        }
        ++next.epoch;
        return next;
    }

    GuidePathPool with_cursor_advances(
        const std::vector<GuideCursorAdvance>& advances) const {
        GuidePathPool next = *this;
        for (const GuideCursorAdvance& advance : advances) {
            if (advance.agent < 0 ||
                static_cast<size_t>(advance.agent) >= next.slab.size()) {
                continue;
            }
            GuidePath& path = next.slab[static_cast<size_t>(advance.agent)];
            if (path.cells.empty()) continue;
            const std::uint16_t last =
                static_cast<std::uint16_t>(path.cells.size() - 1);
            path.cursor = std::min<std::uint16_t>(
                last, static_cast<std::uint16_t>(path.cursor + advance.steps));
        }
        return next;
    }
};

}  // namespace rovnou
