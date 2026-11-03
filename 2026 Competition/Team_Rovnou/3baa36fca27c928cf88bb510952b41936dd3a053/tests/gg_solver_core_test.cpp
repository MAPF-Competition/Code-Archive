#include <cassert>
#include <cstdio>
#include <fstream>

#include "gg_solver_core.h"

int main() {
    const std::string result_path = "/tmp/lorr_gg_solver_result.json";
    {
        std::ofstream out(result_path);
        out << "{\"numTaskFinished\":42,\"makespan\":500}";
    }
    assert(LorrGgSolver::read_num_task_finished(result_path) == 42);

    const std::string usage_path = "/tmp/lorr_gg_solver_usage.txt";
    {
        std::ofstream out(usage_path);
        out << "LORR_EDGE_USAGE_V1 2 3 6\n";
        out << "sumSquares 5\n";
        out << "5 0 2\n";
        out << "5 1 1\n";
    }
    assert(LorrGgSolver::read_usage_sum_squares(usage_path) == 5);
    // NMS-faithful normalisation: tasks - 5 * usage2 / (cells - 1) / steps.
    // With 6 cells and 1 step: 42 - 5 * 5/5/1 = 37. The raw (unnormalised)
    // form made the regulariser dominate tasks by ~6 orders of magnitude and
    // the SA minimised congestion instead of throughput.
    assert(LorrGgSolver::full_score(42, 5, 6, 1) == 37.0);
    // Long horizons shrink the penalty: 42 - 5 * 5/5/500 = 41.99.
    assert(LorrGgSolver::full_score(42, 5, 6, 500) > 41.98);

    const double p = LorrGgSolver::nms_accept_probability(100.0, 90.0);
    assert(p > 0.45 && p < 0.46);
    assert(LorrGgSolver::nms_accept_probability(100.0, 101.0) == 1.0);

    std::remove(result_path.c_str());
    std::remove(usage_path.c_str());
    std::printf("gg_solver core scoring/parsing: OK\n");
    return 0;
}
