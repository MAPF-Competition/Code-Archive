#pragma once

// BTPG-style temporal switch policy for the fork executor.
//
// This module is deliberately pure and header-only so the executor and
// standalone tests share one definition. It decides only whether a TPG order
// switch is admissible after an external safety gate has already proven the
// move conflict-free for the current tick.

#include <cstdlib>
#include <cstring>
#include <list>

namespace DPFork {
namespace BTPG {

struct SwitchContext {
    int agent = -1;
    bool queue_empty = true;
    int queue_head = -1;
    bool head_long_frozen = false;
    bool btpg_switch_enabled = false;
    bool move_geometrically_safe = false;
    // Adversarial-verify safety gates (default false => refuse until the executor
    // populates them, so BTPG is inert until fully wired).
    bool at_action_boundary = false;      // agent + every jumped agent counter==0
    bool reversal_keeps_acyclic = false;  // no jumped agent reaches the promoted
    // v2 (LORR_BTPG_V2): the general NON-frozen "ghost" switch. The cap1800 orz
    // trace measured 97.7% of QUEUE waste as order-waits on an EMPTY cell whose
    // planned earlier visitor has NOT YET ARRIVED (delay-rooted share 0.05% =>
    // v1's frozen-head trigger has nothing to fire on). No-worse precondition
    // (adversarial fix #2): the head is >= kV2MinHeadDist cells away from the
    // contested cell — at speed 1/3 (3 ticks/cell) it arrives in >= 6 ticks
    // while the promoted follower transits in ~3-6, so the pass costs the head
    // nothing. Boundary + acyclicity gates still apply unweakened.
    bool btpg_v2_enabled = false;
    int head_dist_cells = 0;              // manhattan(head pos, contested cell)
};

constexpr int kV2MinHeadDist = 2;

inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_BTPG_SWITCH");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline bool v2_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_BTPG_V2");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline bool allow_safe_switch(const SwitchContext& ctx) {
    if (ctx.queue_empty) return false;
    if (ctx.queue_head < 0) return false;
    if (ctx.queue_head == ctx.agent) return false;
    if (!ctx.move_geometrically_safe) return false;

    if (ctx.btpg_switch_enabled) {
        // BTPG v1 (conservative, no-worse-TIGHT): only promote a follower past a
        // LONG-FROZEN head. A frozen head cannot move this tick regardless, so
        // letting the ready follower pass costs the head nothing => per-plan
        // no-worse holds tightly. EVERY grant additionally requires (and these
        // are NEVER bypassed, unlike the old frozen-head short-circuit):
        //  * at_action_boundary: agent + every jumped agent at counter==0. A
        //    mid-FW agent's square bubble protrudes, voiding the integer-cell
        //    bi-clearance certificate (adversarial fix #1).
        //  * reversal_keeps_acyclic: no jumped agent reaches the promoted one,
        //    else the reversal closes a wait-cycle / deadlock (fix #3).
        // v2 (LORR_BTPG_V2) implements the general NON-frozen switch with the
        // fix-#2 no-worse precondition: head physically >= kV2MinHeadDist cells
        // from the contested cell (see SwitchContext). Without v2 the v1
        // frozen-only contract is unchanged.
        if (!ctx.head_long_frozen) {
            if (!(ctx.btpg_v2_enabled &&
                  ctx.head_dist_cells >= kV2MinHeadDist))
                return false;
        }
        return ctx.at_action_boundary && ctx.reversal_keeps_acyclic;
    }

    // Legacy LORR_EXEC_BYPASS frozen-head bypass (default-OFF, refuted -74.8%):
    // unchanged so its existing gated behavior/tests are preserved.
    return ctx.head_long_frozen;
}

inline void promote_visit_to_front(std::list<int>& order, int agent) {
    for (auto it = order.begin(); it != order.end(); ++it) {
        if (*it == agent) {
            order.erase(it);
            break;
        }
    }
    order.push_front(agent);
}

}  // namespace BTPG
}  // namespace DPFork
