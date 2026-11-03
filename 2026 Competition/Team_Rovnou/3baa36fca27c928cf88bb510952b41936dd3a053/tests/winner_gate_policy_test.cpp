#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "lane_field.h"
#include "winner_gate.h"

int main() {
    using DPFork::WGate::detail::warm_accept;
    using DPFork::WGate::detail::paths_from_actions;
    using DPFork::WGate::detail::lacam_seed_viable;
    namespace L = DPFork::Lacam;
    assert(!warm_accept(1249, 2500, 50));
    assert(warm_accept(1250, 2500, 50));
    assert(!warm_accept(1749, 2500, 70));
    assert(warm_accept(1750, 2500, 70));
    assert(!warm_accept(1999, 2500, 80));
    assert(warm_accept(2000, 2500, 80));

    // D bugfix: a LaCAM seed handed budget_us==0 DISABLES solve_windowed's wall
    // check and runs to the expansion cap (~2000 = ~2.2s @2500 agents), blowing
    // the per-step deadline (which forces framework wait-ticks). The viability
    // guard makes a starved (budget==0) or sub-floor seed budget skip the LaCAM
    // seed -> cheap PIBT-rollout fallback. budget==0 is NEVER viable, even when
    // the floor is 0, so the unbounded-search path can never be entered.
    assert(!lacam_seed_viable(0, 10000));       // starved -> skip (the bug)
    assert(!lacam_seed_viable(0, 0));           // budget==0 never viable, any floor
    assert(!lacam_seed_viable(9999, 10000));    // below floor -> skip
    assert(lacam_seed_viable(10000, 10000));    // at floor -> run
    assert(lacam_seed_viable(500000, 10000));   // ample budget -> run

    // MW edge-cost (LORR_WLNS_MW_EDGE): the static highway move weight charges the
    // COUNTER-lane `penalty` and leaves the preferred lane at 1, so the per-move
    // congestion penalty wired into the A* repair (move-1) is 0 on the preferred
    // one-way aisle and penalty-1 against it -- FW-independent agent spreading.
    const L::MapWeights hw = L::make_highway_weights(L::Grid::open(4, 4), 7);
    // cell 5 = (r=1,c=1): preferred W(2)/N(3); counter E(0)/S(1) -> penalty 7.
    assert(hw.move(5, 2) == 1 && hw.move(5, 3) == 1);  // preferred lanes free
    assert(hw.move(5, 0) == 7 && hw.move(5, 1) == 7);  // counter lanes penalised
    assert(hw.move(5, 2) - 1 == 0);  // edge penalty on the preferred move
    assert(hw.move(5, 0) - 1 == 6);  // edge penalty against the highway

    const std::string weights_path = "/tmp/lorr_winner_gate_policy.w";
    L::MapWeights artifact = L::make_uniform_weights(L::Grid::open(4, 4));
    artifact.move_w[5 * 4 + 0] = 31;
    artifact.move_w[5 * 4 + 1] = 37;
    artifact.save(weights_path, L::Grid::open(4, 4));
    setenv("LORR_WLNS_W_FILE", weights_path.c_str(), 1);
    const L::MapWeights loaded_artifact =
        DPFork::WGate::build_guidance_weights(L::Grid::open(4, 4));
    assert(DPFork::WGate::weights_file_enabled());
    assert(loaded_artifact.move(5, 0) == 31);
    assert(loaded_artifact.move(5, 1) == 37);
    unsetenv("LORR_WLNS_W_FILE");
    std::remove(weights_path.c_str());

    {
        const int rows = 5;
        const int cols = 7;
        std::vector<int> map(static_cast<std::size_t>(rows * cols), 1);
        for (int c = 0; c < cols; ++c) {
            map[1 * cols + c] = 0;
            map[3 * cols + c] = 0;
        }
        L::Grid corridor(rows, cols);
        for (int i = 0; i < rows * cols; ++i) {
            if (map[static_cast<std::size_t>(i)] != 0) corridor.set_wall(i);
        }
        setenv("LORR_LANES", "on", 1);
        setenv("LORR_WLNS_MW", "on", 1);
        DPFork::LaneField::instance().build(rows, cols, map, "ordinal-corridor",
                                            /*log=*/false);
        const L::MapWeights lane_w =
            DPFork::WGate::build_guidance_weights(corridor);
        const int first_corridor = 1 * cols + 3;
        assert(lane_w.move(first_corridor, DPFork::LaneField::kE) == 1);
        assert(lane_w.move(first_corridor, DPFork::LaneField::kW) ==
               DPFork::LaneField::against_penalty());
        unsetenv("LORR_LANES");
    }

    const L::Grid grid = L::Grid::open(1, 6);
    const int window = 3;
    const L::Config replay_starts = {L::State{0, 0}, L::State{4, 2}};
    const std::vector<std::vector<Action>> rows = {
        {Action::FW, Action::CR, Action::W},
        {Action::FW, Action::CCR},
    };
    const std::vector<DPFork::WLns::Path> replay =
        paths_from_actions(grid, replay_starts, rows, window);
    assert((replay[0][1] == L::State{1, 0}));
    assert((replay[0][2] == L::State{1, 1}));
    assert((replay[0][3] == L::State{1, 1}));
    assert((replay[1][1] == L::State{3, 2}));
    assert((replay[1][2] == L::State{3, 1}));
    assert((replay[1][3] == L::State{3, 1}));
    std::printf("winner_gate warm policy: OK\n");
    return 0;
}
