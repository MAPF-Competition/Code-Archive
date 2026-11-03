#pragma once
#include <cstdint>
#include <sstream>
#include <string>

namespace rovnou {

struct CommitPipelineMetrics {
    float commit_cadence_ticks = 0.0F;
    float staged_depth_p50 = 0.0F;
    float staged_depth_mean = 0.0F;
    float admission_per_tick = 0.0F;
    std::uint32_t empty_queue_ticks = 0;

    std::string to_json_line(const std::string& prefix) const {
        std::ostringstream out;
        out << prefix << " {";
        out << "\"commit_cadence_ticks\":" << commit_cadence_ticks;
        out << ",\"staged_depth_p50\":" << staged_depth_p50;
        out << ",\"staged_depth_mean\":" << staged_depth_mean;
        out << ",\"admission_per_tick\":" << admission_per_tick;
        out << ",\"empty_queue_ticks\":" << empty_queue_ticks;
        out << '}';
        return out.str();
    }
};

}  // namespace rovnou
