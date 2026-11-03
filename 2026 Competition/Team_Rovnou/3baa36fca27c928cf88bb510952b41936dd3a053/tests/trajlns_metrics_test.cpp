#include <cassert>
#include <sstream>
#include <string>

#include "../src/dp_fork/trajlns_metrics.h"

int main() {
    DPFork::TrajMetrics::Stats metrics;
    metrics.record_add_traj_us(100);
    metrics.record_add_traj_us(50);
    metrics.record_remove_traj_us(25);
    metrics.record_update_dist_2_path_us(75);
    metrics.record_dist2path_truncation();
    metrics.observe_traj_dists_entries(12);
    metrics.observe_traj_dists_entries(7);
    metrics.observe_heuristic_entries(3);
    metrics.record_heuristic_lazy_fill_us(9);

    std::ostringstream out;
    DPFork::TrajMetrics::emit(out, /*tick=*/42, metrics);
    const std::string line = out.str();
    assert(line.find("[TRAJLNS]") != std::string::npos);
    assert(line.find("tick=42") != std::string::npos);
    assert(line.find("add_count=2") != std::string::npos);
    assert(line.find("add_ms=0.150") != std::string::npos);
    assert(line.find("add_max_us=100") != std::string::npos);
    assert(line.find("remove_count=1") != std::string::npos);
    assert(line.find("update_dist_count=1") != std::string::npos);
    assert(line.find("traj_dists_entries_highwater=12") != std::string::npos);
    assert(line.find("dist2path_truncations=1") != std::string::npos);
    assert(line.find("heuristic_entries_highwater=3") != std::string::npos);
    assert(line.find("heuristic_lazy_fill_ms=0.009") != std::string::npos);

    metrics.reset_episode();
    assert(metrics.add_count == 0);
    assert(metrics.remove_count == 0);
    assert(metrics.update_dist_count == 0);
    assert(metrics.dist2path_truncations == 0);
    assert(metrics.traj_dists_entries_highwater == 0);
    return 0;
}
