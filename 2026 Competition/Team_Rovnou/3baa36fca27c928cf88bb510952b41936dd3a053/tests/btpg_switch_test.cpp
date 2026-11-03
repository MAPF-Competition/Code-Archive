// Unit tests for the BTPG-style safe temporal switch policy (v1 contract).
//
// allow_safe_switch is a pure function = the per-tick safety gate. v1 BTPG only
// promotes a follower past a LONG-FROZEN head (no-worse-TIGHT: a frozen head
// cannot move this tick, so the pass costs it nothing), and EVERY grant must
// pass the action-boundary guard (mid-FW bubble protrudes => integer clearance
// void, adversarial fix #1) AND the acyclicity guard (no jumped agent reaches
// the promoted one => no wait-cycle, fix #3) — neither is bypassed, unlike the
// old frozen-head short-circuit. The general NON-frozen switch is deferred to v2
// (needs the occupancy-vs-remaining-delay precondition, fix #2). Legacy
// LORR_EXEC_BYPASS frozen-head behavior is preserved when btpg is off.

#include "../src/dp_fork/btpg_switch.h"

#include <cstdio>
#include <cstdlib>
#include <list>
#include <vector>

#define CHECK(cond, msg)                                                    \
    do {                                                                    \
        if (!(cond)) {                                                      \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,    \
                         msg);                                              \
            std::exit(1);                                                   \
        }                                                                   \
    } while (0)

using DPFork::BTPG::allow_safe_switch;
using DPFork::BTPG::promote_visit_to_front;
using DPFork::BTPG::SwitchContext;

namespace {
// A geometrically-safe switch candidate (agent 7 behind head 3); callers tweak.
SwitchContext base() {
    SwitchContext c;
    c.agent = 7;
    c.queue_empty = false;
    c.queue_head = 3;
    c.head_long_frozen = true;
    c.btpg_switch_enabled = false;
    c.move_geometrically_safe = true;
    c.at_action_boundary = true;
    c.reversal_keeps_acyclic = true;
    return c;
}
}  // namespace

int main() {
    // ---- legacy LORR_EXEC_BYPASS path (btpg off) — unchanged ---------------
    { auto c = base(); c.btpg_switch_enabled = false; c.head_long_frozen = true;
      CHECK(allow_safe_switch(c), "legacy frozen-head bypass stays enabled (btpg off)"); }
    { auto c = base(); c.btpg_switch_enabled = false; c.head_long_frozen = false;
      CHECK(!allow_safe_switch(c), "legacy non-frozen never switches"); }

    // ---- v1 BTPG path: frozen head + boundary + acyclic + geom -------------
    { auto c = base(); c.btpg_switch_enabled = true;
      CHECK(allow_safe_switch(c), "v1: frozen head, boundary, acyclic, geom-safe => switch"); }
    { auto c = base(); c.btpg_switch_enabled = true; c.at_action_boundary = false;
      CHECK(!allow_safe_switch(c), "v1: mid-action (counter!=0) refused (boundary guard, fix#1)"); }
    { auto c = base(); c.btpg_switch_enabled = true; c.reversal_keeps_acyclic = false;
      CHECK(!allow_safe_switch(c), "v1: cycle-closing reversal refused (acyclicity guard, fix#3)"); }
    { auto c = base(); c.btpg_switch_enabled = true; c.head_long_frozen = false;
      CHECK(!allow_safe_switch(c), "v1: non-frozen head deferred to v2 (fix#2)"); }

    // ---- v2 (LORR_BTPG_V2): the general NON-frozen "ghost" switch ----------
    // Target class per the cap1800 orz trace: 97.7% of QUEUE waste = order-wait
    // on an EMPTY cell whose planned earlier visitor has NOT YET ARRIVED.
    { auto c = base(); c.btpg_switch_enabled = true; c.head_long_frozen = false;
      c.btpg_v2_enabled = true; c.head_dist_cells = 2;
      CHECK(allow_safe_switch(c), "v2: non-frozen far head (>=2 cells) => switch"); }
    { auto c = base(); c.btpg_switch_enabled = true; c.head_long_frozen = false;
      c.btpg_v2_enabled = true; c.head_dist_cells = 1;
      CHECK(!allow_safe_switch(c), "v2: near head (<2 cells) refused (no-worse, fix#2)"); }
    { auto c = base(); c.btpg_switch_enabled = true; c.head_long_frozen = false;
      c.btpg_v2_enabled = true; c.head_dist_cells = 0;
      CHECK(!allow_safe_switch(c), "v2: head at the cell refused"); }
    { auto c = base(); c.btpg_switch_enabled = true; c.head_long_frozen = false;
      c.btpg_v2_enabled = true; c.head_dist_cells = 9; c.at_action_boundary = false;
      CHECK(!allow_safe_switch(c), "v2: boundary guard unweakened (fix#1)"); }
    { auto c = base(); c.btpg_switch_enabled = true; c.head_long_frozen = false;
      c.btpg_v2_enabled = true; c.head_dist_cells = 9; c.reversal_keeps_acyclic = false;
      CHECK(!allow_safe_switch(c), "v2: acyclicity guard unweakened (fix#3)"); }
    { auto c = base(); c.btpg_switch_enabled = true; c.head_long_frozen = false;
      c.btpg_v2_enabled = true; c.head_dist_cells = 9; c.move_geometrically_safe = false;
      CHECK(!allow_safe_switch(c), "v2: geometric gate unweakened"); }
    { auto c = base(); c.btpg_switch_enabled = true; c.head_long_frozen = true;
      c.btpg_v2_enabled = true; c.head_dist_cells = 0;
      CHECK(allow_safe_switch(c), "v2 does not regress v1: frozen head still switches"); }

    // ---- gates that hold on every path ------------------------------------
    { auto c = base(); c.btpg_switch_enabled = true; c.move_geometrically_safe = false;
      CHECK(!allow_safe_switch(c), "geometrically-unsafe move never switches"); }
    { auto c = base(); c.btpg_switch_enabled = true; c.queue_head = c.agent;
      CHECK(!allow_safe_switch(c), "agent already at queue front is not switched"); }
    { auto c = base(); c.btpg_switch_enabled = true; c.queue_empty = true; c.queue_head = -1;
      CHECK(!allow_safe_switch(c), "empty queue is a desync, not a switch"); }

    // ---- promote_visit_to_front (unchanged) -------------------------------
    std::list<int> order = {3, 5, 7, 9};
    promote_visit_to_front(order, 7);
    CHECK((std::vector<int>(order.begin(), order.end()) == std::vector<int>{7, 3, 5, 9}),
          "promotion moves existing visit to front without duplicate");
    promote_visit_to_front(order, 11);
    CHECK((std::vector<int>(order.begin(), order.end()) == std::vector<int>{11, 7, 3, 5, 9}),
          "promotion inserts missing physical occupant at front");

    std::printf("btpg_switch: OK\n");
    return 0;
}
