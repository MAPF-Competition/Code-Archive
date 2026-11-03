// T0 DRAFT RED test — TaskManager schedule timestamp contract
// (plan §4 T0, node T0-PACKAGE; owner materials only).
//
// STATUS: NOT registered in CMakeLists.txt on purpose. At HEAD this test is
// RED by design: TaskManager::curr_timestep is uninitialized and
// set_task_assignment() stamps planner_schedule/actual_schedule with that
// member instead of its explicit `timestep` argument, so the first schedule
// record per agent carries garbage (observed in results/latest:
// random 400/400 first=926157361, Boston 600/600 first=909129004,
// room 150/150 first=1020054736; maze got 0 only by accident). The integrator
// registers this test together with the owner-applied patch
// plans/patches/t0_taskmanager_timestamp.patch, after which it must be GREEN.
//
// Unlike the framework-free tests in tests/, this test necessarily includes
// protected framework headers (TaskManager.h -> SharedEnv.h/Logger.h/boost),
// so it cannot be compiled standalone without framework objects. Exact future
// compile command (from the repo root; boost lib names may differ per host,
// eval toolchain is GCC 11.4.0):
//
//   clang++ -std=c++17 -DBOOST_LOG_DYN_LINK \
//     -I inc -I src -I /opt/homebrew/include \
//     plans/patches/t0_taskmanager_timestamp_test.cpp \
//     src/TaskManager.cpp src/Logger.cpp \
//     -L /opt/homebrew/lib -lboost_log -lboost_log_setup -lboost_filesystem \
//     -lboost_thread -lpthread \
//     -o /tmp/t0_taskmanager_timestamp_test && /tmp/t0_taskmanager_timestamp_test
//
// Sanitizer runs (plan T0 RED asks for repeated/ASan/UBSan runs): append
//   -fsanitize=address,undefined -fno-omit-frame-pointer
// to the command above and rerun several times. Note ASan/UBSan do not flag a
// plain uninitialized-int read by themselves; the deterministic detector for
// the uninitialized member at HEAD is MemorySanitizer on Linux
// (-fsanitize=memory, clang, all linked code instrumented). Because modern
// macOS zeroes freed heap blocks (zero-on-free), heap recycling cannot be
// relied on to expose the garbage; this test instead constructs the
// TaskManager by placement-new into a 0x5A-poisoned buffer, which models how
// the real TaskManager (a BaseSystem member) inherits whatever bytes its
// enclosing object's storage held, and is deterministic on every platform.
//
// Syntax-only check used while drafting (no framework link available):
//   clang++ -std=c++17 -fsyntax-only -I inc -I src -I /opt/homebrew/include \
//     plans/patches/t0_taskmanager_timestamp_test.cpp

#include <cassert>
#include <cstdio>
#include <cstring>
#include <list>
#include <new>
#include <vector>

#include "TaskManager.h"

int main() {
  // One agent, one two-errand task, mirroring BaseSystem::initialize():
  // tasks are revealed before any update_tasks() call ever happens.
  std::vector<std::list<int>> pool;
  pool.push_back({5, 9});

  Logger logger("t0_taskmanager_timestamp_test.log");

  // Placement-new into poisoned storage: the real TaskManager is a BaseSystem
  // member, so its uninitialized fields inherit whatever bytes that storage
  // held (garbage in the shipped binaries, zero only by accident). Poisoning
  // with 0x5A makes the accidental-zero case (maze) deterministically RED at
  // HEAD: an unfixed constructor leaves curr_timestep == 0x5A5A5A5A.
  alignas(TaskManager) static unsigned char storage[sizeof(TaskManager)];
  std::memset(storage, 0x5A, sizeof(storage));
  TaskManager* tm = new (storage) TaskManager(pool, /*num_of_agents=*/1);
  tm->set_logger(&logger);
  tm->set_num_tasks_reveal(1.0f);
  tm->reveal_tasks(/*timestep=*/0);

  // First schedule publication happens BEFORE the first update_tasks()
  // (CompetitionSystem.cpp simulate loop publishes at the top of the
  // iteration and updates tasks at the bottom), so TaskManager::curr_timestep
  // has never been written when this runs.
  std::vector<int> assignment{0};
  std::vector<State> states;
  states.emplace_back(/*location=*/5, /*timestep=*/0, /*orientation=*/0);
  const bool accepted =
      tm->set_task_assignment(assignment, states, /*timestep=*/0);
  assert(accepted && "a fresh valid assignment must be accepted");

  assert(!tm->planner_schedule[0].empty());
  assert(!tm->actual_schedule[0].empty());
  const int planner_first = tm->planner_schedule[0].front().first;
  const int actual_first = tm->actual_schedule[0].front().first;
  std::printf("first planner_schedule stamp = %d\n", planner_first);
  std::printf("first actual_schedule stamp  = %d\n", actual_first);

  // T0 contract: the initial assignment is deterministically stamped with the
  // explicit timestep argument (tick 0), never with an uninitialized member.
  assert(planner_first == 0 &&
         "first planner_schedule stamp must equal the timestep argument (0)");
  assert(actual_first == 0 &&
         "first actual_schedule stamp must equal the timestep argument (0)");

  tm->~TaskManager();
  std::printf("t0_taskmanager_timestamp_test: OK\n");
  return 0;
}
