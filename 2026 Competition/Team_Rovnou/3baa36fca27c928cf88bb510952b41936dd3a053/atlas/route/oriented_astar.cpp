// atlas::OrientedAStar translation unit.
//
// The search (OrientedAStar::find_route and its private helpers) is defined as an
// out-of-class `inline` in route/oriented_astar.h, NOT here. This is deliberate
// and mirrors map/oriented_topology.cpp and exec/staged_queue.cpp: the atlas
// framework-free unit suite compiles each test as a single translation unit and
// links no library object (the atlas/Makefile `unit` rule is
// `$(CXX) $(UNIT_FLAGS) $< -o $@`). An out-of-line find_route defined only in this
// .cpp would leave oriented_astar_test with an undefined symbol and break
// `make -C atlas unit`.
//
// This file is retained (rather than deleted) so that:
//   * the module has a translation unit the `standalone` target and the eventual
//     framework build can compile and archive;
//   * once the unit rule is taught to link matching atlas/**/*.cpp -- the durable
//     systemic fix, shared with M1/E1 -- the inline search can move back here
//     out-of-line per IMPLEMENTATION_PLAN 3.2 with no change to any caller.
//
// Including the header here keeps this TU compiling the (inline, ODR-safe)
// definition, so the module is exercised by the standalone library build too.
#include "route/oriented_astar.h"
