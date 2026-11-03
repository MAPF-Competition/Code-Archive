#include <cassert>
#include <iostream>
#include "lorr_lib/TaskRef.h"

int main() {
    lorr::TaskRef t;
    t.task_id = 42;
    t.first_errand_cell = 100;
    t.num_errands = 3;
    t.errand_cells = {100, 200, 300};
    assert(t.task_id == 42);
    assert(t.first_errand_cell == 100);
    assert(t.num_errands == 3);
    assert((int)t.errand_cells.size() == 3);

    lorr::AgentRef a;
    a.agent_id = 7;
    a.current_cell = 50;
    a.is_free = true;
    a.idle_ticks = 12;
    assert(a.agent_id == 7);
    assert(a.is_free);

    std::cout << "task_ref_test ok\n";
    return 0;
}
