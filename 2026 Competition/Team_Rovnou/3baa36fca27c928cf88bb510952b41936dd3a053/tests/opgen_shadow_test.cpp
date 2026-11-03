#include <cassert>
#include <sstream>
#include <string>

#include "../src/dp_fork/opgen_shadow.h"

namespace Shadow = DPFork::OpGenShadow;

int main() {
    const Shadow::WindowContract a =
        Shadow::compute_window_contract(/*min_comm_ms=*/250,
                                        /*action_time_ms=*/100,
                                        /*max_counter=*/10,
                                        /*margin_slots=*/1);
    assert(a.ticks_per_slot_ms == 1000);
    assert(a.commit_slots == 2);
    assert(a.horizon_slots == 5);

    const Shadow::WindowContract b =
        Shadow::compute_window_contract(/*min_comm_ms=*/5000,
                                        /*action_time_ms=*/100,
                                        /*max_counter=*/3,
                                        /*margin_slots=*/2);
    assert(b.ticks_per_slot_ms == 300);
    assert(b.commit_slots == 19);
    assert(b.horizon_slots == 19);

    assert(Shadow::compute_window_contract(250, 100, 3, 1).commit_slots == 2);
    assert(Shadow::compute_window_contract(5000, 100, 10, 2).commit_slots == 7);

    Shadow::Stats stats;
    stats.tick = 77;
    stats.agents = 12;
    stats.contract = b;
    stats.wall_ms = 4;
    stats.would_commit = 12;
    stats.deadline_miss = false;
    stats.diverged_agents = 3;

    std::ostringstream out;
    Shadow::emit(out, stats);
    const std::string line = out.str();
    assert(line.find("[OPGEN_SHADOW]") != std::string::npos);
    assert(line.find("tick=77") != std::string::npos);
    assert(line.find("agents=12") != std::string::npos);
    assert(line.find("commit_slots=19") != std::string::npos);
    assert(line.find("horizon_slots=19") != std::string::npos);
    assert(line.find("wall_ms=4") != std::string::npos);
    assert(line.find("would_commit=12") != std::string::npos);
    assert(line.find("deadline_miss=0") != std::string::npos);
    assert(line.find("diverged_agents=3") != std::string::npos);
    return 0;
}
