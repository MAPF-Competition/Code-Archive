// atlas::OrientedTopology translation unit.
//
// The graph construction (OrientedTopology::build) is defined as an out-of-class
// `inline` in map/oriented_topology.h, NOT here. This is deliberate and is the
// fix for the M1 link finding: the atlas framework-free unit suite compiles each
// test as a single translation unit and links no library object (see the
// atlas/Makefile `unit` rule, which is `$(CXX) $(UNIT_FLAGS) $< -o $@`). An
// out-of-line build() defined only in this .cpp would leave
// oriented_topology_test with an undefined symbol and break `make -C atlas unit`.
//
// This file is retained (rather than deleted) so that:
//   * the module still has a translation unit that the `standalone` target and
//     the eventual framework build can compile and archive;
//   * once the unit rule is taught to link matching atlas/**/*.cpp -- the durable
//     systemic fix, also required by staged_queue_test/node E1 -- the inline
//     construction can move back here out-of-line per IMPLEMENTATION_PLAN 3.2
//     ("nontrivial algorithms move to .cpp"), with no change to any caller.
//
// Including the header here keeps this TU compiling the (inline, ODR-safe)
// definition, so the module is exercised by the standalone library build too.
#include "map/oriented_topology.h"
