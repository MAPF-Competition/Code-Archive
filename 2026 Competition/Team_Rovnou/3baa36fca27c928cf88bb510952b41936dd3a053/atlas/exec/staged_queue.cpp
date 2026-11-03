// atlas::StagedQueue translation unit.
//
// The queue mechanics (StagedQueue::build, advance_on_completion,
// front_matches_commit) and the protected staged-prefix contract (normalize,
// is_normalized_prefix) are defined as `inline` in exec/staged_queue.h, NOT here.
// This is deliberate and is the fix for the E1 link finding: the atlas
// framework-free unit suite compiles each test as a single translation unit and
// links no library object (the atlas/Makefile `unit` rule is
// `$(CXX) $(UNIT_FLAGS) $< -o $@`; the `contract` rule adds only ../src/Grid.cpp).
// An out-of-line build()/next_command() defined only in a .cpp would leave
// staged_queue_test and executor_core_contract_test with undefined symbols and
// break `make -C atlas unit`/`contract`. This mirrors map/oriented_topology.cpp.
//
// This file is retained (rather than deleted) so that:
//   * the module still has a translation unit that the `standalone` target and
//     the eventual framework build can compile and archive;
//   * once the unit/contract rule is taught to link matching atlas/**/*.cpp -- the
//     durable systemic fix, an owner/T0 Makefile change -- the inline logic can
//     move back here out-of-line per IMPLEMENTATION_PLAN 3.2 ("nontrivial
//     algorithms move to .cpp"), with no change to any caller.
//
// Including the header here keeps this TU compiling the (inline, ODR-safe)
// definitions, so the module is exercised by the standalone library build too.
#include "staged_queue.h"
