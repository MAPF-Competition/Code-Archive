#include <cassert>
#include <sstream>
#include <string>
#include <vector>

#include "common.h"
#include "../src/dp_fork/qdepth_metrics.h"

int main() {
    std::vector<std::vector<Action>> staged = {
        {Action::FW, Action::CR},
        {},
        {Action::W},
    };
    DPFork::QDepth::Stats stats =
        DPFork::QDepth::summarize_residual_depth(staged);
    assert(stats.agents == 3);
    assert(stats.residual_total == 3);
    assert(stats.residual_min == 0);
    assert(stats.residual_max == 2);
    assert(stats.empty_agents == 1);

    DPFork::QDepth::record_underrun(stats, 1);
    DPFork::QDepth::record_underrun(stats, 2);
    DPFork::QDepth::record_underrun(stats, 2);
    assert(stats.underrun_agents == 2);
    assert(stats.underrun_idle_ticks == 3);

    std::ostringstream out;
    DPFork::QDepth::emit(out, /*tick=*/9, stats);
    const std::string line = out.str();
    assert(line.find("[QDEPTH]") != std::string::npos);
    assert(line.find("tick=9") != std::string::npos);
    assert(line.find("agents=3") != std::string::npos);
    assert(line.find("residual_total=3") != std::string::npos);
    assert(line.find("residual_min=0") != std::string::npos);
    assert(line.find("residual_max=2") != std::string::npos);
    assert(line.find("empty_agents=1") != std::string::npos);
    assert(line.find("underrun_agents=2") != std::string::npos);
    assert(line.find("underrun_idle_ticks=3") != std::string::npos);
    return 0;
}
