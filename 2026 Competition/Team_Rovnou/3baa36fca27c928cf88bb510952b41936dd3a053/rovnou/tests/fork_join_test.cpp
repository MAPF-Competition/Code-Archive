#include <cassert>
#include <vector>

#include "../core/fork_join.h"
#include "../core/rng.h"

using namespace rovnou;

static int deterministic_work_unit(int index) {
    const std::uint32_t seed =
        SplitMix64::seed_for_cell(0xC0FFEEu, static_cast<Cell>(index));
    return static_cast<int>((seed % 997u) - (index % 31));
}

static void test_thread_count_does_not_change_output() {
    const std::vector<int> one =
        DeterministicForkJoin::map_int(2048, 1, deterministic_work_unit);
    const std::vector<int> twenty_four =
        DeterministicForkJoin::map_int(2048, 24, deterministic_work_unit);
    assert(one == twenty_four);
    assert(DeterministicForkJoin::stable_sum(one) ==
           DeterministicForkJoin::stable_sum(twenty_four));
}

static void test_clamps_threads_to_work_items() {
    const std::vector<int> out =
        DeterministicForkJoin::map_int(3, 99, deterministic_work_unit);
    assert(out.size() == 3);
    assert(out[0] == deterministic_work_unit(0));
    assert(out[1] == deterministic_work_unit(1));
    assert(out[2] == deterministic_work_unit(2));
}

int main() {
    test_thread_count_does_not_change_output();
    test_clamps_threads_to_work_items();
    return 0;
}
