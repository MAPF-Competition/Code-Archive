// Differential parity: atlas STATE physics vs the official simulator.
//
// atlas/geom/action_tube.h claims to reproduce, byte for byte, the two
// simulator primitives every planner/executor decision ultimately rests on:
//   * ActionModelWithRotate::result_state    (how a State advances one tick)
//   * ActionModelWithRotate::get_real_locations (where the box physically is)
// A claim like that is only worth anything if it is checked against the real
// thing, so this test never describes the behaviour in prose -- it runs the
// mirror and the original over the full state cross product and demands exact
// agreement, including the simulator's CCR modulo bug and its committed-action
// rule. If the organizers change the model, this fails first and loudly.
//
// AGENT SIZE. The provided instances use agent_size 1.0, but the model accepts
// any positive value. result_state and get_real_locations are size-INDEPENDENT
// (the box origin does not scale with the side length); tick_motion is the one
// primitive that must carry the AgentSize straight into BoxMotion.size. So the
// cross product is run once per size in {0.25,0.5,0.75,1.0,1.25,2.0}: at every
// size the discrete transition and real positions must match the oracle built
// at that size (confirming the official real position really is size-free, which
// the mirror relies on), and the swept box's side must equal exactly that size.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "oracle.h"
#include "../../geom/action_tube.h"

using namespace atlas_test;

namespace {

// get_real_locations and result_state are PROTECTED; a differential test must
// reach the ground truth itself rather than a paraphrase of it.
struct Probe : ActionModelWithRotate {
    using ActionModelWithRotate::ActionModelWithRotate;
    using ActionModelWithRotate::get_real_locations;
    using ActionModelWithRotate::result_state;
    using ActionModelWithRotate::RealLocation;
};

constexpr int kCols = 20;
constexpr int kRows = 20;
// Central cell: no single-tick forward in any orientation leaves the grid, so
// every location the simulator produces stays in range and comparable.
constexpr int kCenter = 10 * kCols + 10;

// The floats are produced by the identical operation sequence on both sides, so
// "match exactly" means bit equality, not near-equality.
bool bits_equal(float a, float b) { return std::memcmp(&a, &b, sizeof(float)) == 0; }

// enum Action {FW,CR,CCR,W,NA} and atlas::Act share their integer codes.
atlas::Act to_act(Action a) { return static_cast<atlas::Act>(static_cast<int>(a)); }

// The full state cross product against a simulator built at `size`. The discrete
// transition and real positions are size-independent, so they must match the
// oracle regardless of size; the swept box side must equal `size` exactly.
// Returns the number of comparisons performed.
long run_cross_product(Probe& probe, float size) {
    const Action currents[4] = {Action::NA, Action::FW, Action::CR, Action::CCR};
    const Action requests[4] = {Action::FW, Action::CR, Action::CCR, Action::W};
    const int durations[4] = {1, 3, 5, 10};

    long comparisons = 0;
    for (int ori = 0; ori < 4; ++ori) {
        for (int d : durations) {
            for (int count = 0; count < d; ++count) {
                for (Action cur : currents) {
                    for (Action req : requests) {
                        // Ground truth: the official simulator.
                        State fs;
                        fs.location = kCenter;
                        fs.timestep = 0;
                        fs.orientation = ori;
                        fs.counter = Counter(d);
                        fs.counter.count = count;
                        fs.current_action = cur;

                        const State fnext = probe.result_state(fs, req);
                        const auto fprev_real =
                            probe.get_real_locations(std::vector<State>{fs})[0];
                        const auto fnext_real =
                            probe.get_real_locations(std::vector<State>{fnext})[0];

                        // Mirror: atlas.
                        atlas::TubeState as;
                        as.location = kCenter;
                        as.timestep = 0;
                        as.orientation = ori;
                        as.counter_count = count;
                        as.counter_max = d;
                        as.current_action = to_act(cur);

                        const atlas::TubeState anext =
                            atlas::next_state(as, to_act(req), kCols);
                        const atlas::RealPos aprev_real = atlas::real_position(
                            as.location, as.orientation, as.current_action,
                            as.counter_count, as.counter_max, kCols);
                        const atlas::RealPos anext_real = atlas::real_position(
                            anext.location, anext.orientation, anext.current_action,
                            anext.counter_count, anext.counter_max, kCols);

                        // The resulting discrete state, field by field.
                        assert(anext.location == fnext.location);
                        assert(anext.orientation == fnext.orientation);
                        assert(anext.counter_count == fnext.counter.count);
                        assert(static_cast<int>(anext.current_action) ==
                               static_cast<int>(fnext.current_action));
                        assert(anext.timestep == fnext.timestep);

                        // Real position of BOTH the input and the output state.
                        // These must be bit-equal to the oracle built at `size`,
                        // which pins that get_real_locations does not scale with
                        // the agent side length.
                        assert(bits_equal(aprev_real.x, fprev_real.x));
                        assert(bits_equal(aprev_real.y, fprev_real.y));
                        assert(bits_equal(anext_real.x, fnext_real.x));
                        assert(bits_equal(anext_real.y, fnext_real.y));

                        // tick_motion is exactly prev-real -> next-real at size.
                        const atlas::BoxMotion m =
                            atlas::tick_motion(as, to_act(req), kCols,
                                               atlas::AgentSize{size});
                        assert(bits_equal(m.x0, aprev_real.x));
                        assert(bits_equal(m.y0, aprev_real.y));
                        assert(bits_equal(m.x1, anext_real.x));
                        assert(bits_equal(m.y1, anext_real.y));
                        assert(m.size == size);

                        ++comparisons;
                    }
                }
            }
        }
    }
    return comparisons;
}

}  // namespace

int main() {
    std::string body;
    for (int r = 0; r < kRows; ++r) body += std::string(kCols, '.') + "\n";
    Grid g = make_grid(body, kRows, kCols, "/tmp/atlas_tube_parity.map");

    // Provided instances use 1.0; the sweep pins the geometry regardless. The
    // 20x20 grid keeps a size-2.0 forward from the centre in bounds.
    const float sizes[6] = {0.25f, 0.5f, 0.75f, 1.0f, 1.25f, 2.0f};
    for (float size : sizes) {
        Probe probe(g, size);
        const long comparisons = run_cross_product(probe, size);
        // 4 orientations x (1+3+5+10) duration/count pairs x 4 currents x 4
        // requests, per size.
        assert(comparisons == 1216);
        std::printf("tube_parity size=%.2f: %ld state comparisons, all match\n",
                    size, comparisons);
    }
    return 0;
}
