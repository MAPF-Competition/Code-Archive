// TDD for the gg_solver static-consumer bridge (room field bake, NMS form):
//   - MapWeights -> Int4 base-field conversion (weight 1 == neutral == 0)
//   - candidate artifacts round-trip through the REAL production loader
//     (StaticGuide::save_artifact / load_artifact), incl. shape rejection
//   - loader engagement is detected fail-closed from the run log text
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

#include "gg_static_consumer.h"

namespace {

DPFork::Lacam::MapWeights make_weights(int cells) {
    DPFork::Lacam::MapWeights w;
    w.move_w.assign(static_cast<std::size_t>(cells) * 4, 1);
    return w;
}

void test_weights_to_base_field_neutral_and_offsets() {
    DPFork::Lacam::MapWeights w = make_weights(2);
    w.move_w = {1, 2, 3, 50, 1, 1, 7, 1};
    const auto field = LorrGgSolver::weights_to_base_field(w, 2);
    assert(field.size() == 2);
    assert(field[0].d[0] == 0 && field[0].d[1] == 1);
    assert(field[0].d[2] == 2 && field[0].d[3] == 49);
    assert(field[1].d[0] == 0 && field[1].d[2] == 6);

    // Empty weights (inactive MapWeights) must yield an all-zero field, i.e.
    // a candidate that is OFF-identical under the composite read.
    const auto zero = LorrGgSolver::weights_to_base_field(
        DPFork::Lacam::MapWeights{}, 2);
    for (int d = 0; d < 4; ++d) {
        assert(zero[0].d[d] == 0 && zero[1].d[d] == 0);
    }
}

void test_candidate_roundtrips_through_production_loader() {
    const int rows = 2;
    const int cols = 3;
    const int cells = rows * cols;
    DPFork::Lacam::MapWeights w = make_weights(cells);
    w.move_w[0 * 4 + 1] = 5;
    w.move_w[4 * 4 + 3] = 13;
    const auto field = LorrGgSolver::weights_to_base_field(w, cells);
    const std::string path = "/tmp/lorr_gg_static_consumer_test.w";
    const auto saved =
        LorrGgSolver::save_static_candidate(path, rows, cols, field);
    assert(saved.ok);

    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    env.map.assign(static_cast<std::size_t>(cells), 0);
    const auto load = DPFork::StaticGuide::load_artifact(path, env);
    assert(load.ok);
    assert(load.field.size() == static_cast<std::size_t>(cells));
    assert(load.field[0].d[1] == 4);
    assert(load.field[4].d[3] == 12);
    for (int d = 0; d < 4; ++d) {
        assert(load.field[1].d[d] == 0);
    }

    // The production loader must reject a wrong-shaped environment.
    SharedEnvironment wrong = env;
    wrong.rows = 3;
    wrong.cols = 2;
    assert(!DPFork::StaticGuide::load_artifact(path, wrong).ok);
    std::remove(path.c_str());
}

void test_engagement_banner_detection_is_fail_closed() {
    assert(LorrGgSolver::log_reports_guide_load_ok(
        "noise\n[GUIDE_BAKE] load=ok bucket=150\nmore"));
    assert(!LorrGgSolver::log_reports_guide_load_ok(
        "[GUIDE_BAKE] load=fail reason=no_file"));
    assert(!LorrGgSolver::log_reports_guide_load_ok(""));
}

}  // namespace

int main() {
    test_weights_to_base_field_neutral_and_offsets();
    test_candidate_roundtrips_through_production_loader();
    test_engagement_banner_detection_is_fail_closed();
    std::printf("gg_static_consumer_test: OK\n");
    return 0;
}
