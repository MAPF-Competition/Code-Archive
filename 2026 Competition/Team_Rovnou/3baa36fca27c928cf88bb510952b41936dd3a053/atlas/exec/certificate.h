#pragma once
// atlas::certify -- the doc's ResolutionCertificate (A0 blocker B1, EXECUTOR.md
// section 6.2).
//
// The kernel tells the planner which of a requested command batch the simulator
// WOULD accept. Certification turns that into a batch the simulator accepts in
// full: run the kernel; drop every vetoed agent to a commanded W; re-run. A
// dropped agent is a frozen leader, so dropping it can newly block a follower --
// hence the re-run rather than a single vetoed-set subtraction. The GO set only
// shrinks, so this reaches a fixed point where requested == accepted for every
// agent still in the set, in at most n rounds.
//
// The UNCAPPED loop provably converges: the resolver is not idempotent (dropping
// a vetoed mover to W can change a survivor's evaluation order and newly veto
// it), so more than one drop round can be needed, but each round drops at least
// one agent, so n rounds always suffice. The CAPPED exit is the subtle case B1
// warns about: after `max_rounds` the surviving vector has NOT been proven a
// fixed point, and a single extra targeted drop is not enough -- that drop can
// itself cascade. So the capped exit never returns a vector merely because one
// more resolve pass was computed; it either confirms the reduced vector is a
// fixed point or demotes everything to W (which is a fixed point by
// construction) and records the verification in `fixed_point_verified`.
#include <cassert>
#include <vector>

#include "../core/agent_size.h"
#include "resolution_kernel.h"

namespace atlas {

struct Certificate {
    std::vector<Act> certified;  // command per agent; dropped agents are W
    int rounds = 0;              // kernel passes until the fixed point
    int dropped = 0;            // agents removed from the initial GO set
    bool capped = false;         // hit max_rounds before the natural fixed point
    bool fixed_point_verified = false;  // resolve(certified).decided == certified
    KernelResult final_result;   // counters from the fixed-point pass
    KernelResult first_result;   // counters from the FIRST pass, before drops
};

// Certify `requested` on `prev`: the returned command set is accepted verbatim
// by the kernel (and therefore by the simulator) with zero forced waits.
//
// `max_rounds` (0 == unbounded) bounds the fixed-point loop. The loop is O(n)
// rounds in the worst case and each round is a full resolve, so at 10,000 robots
// an unbounded certificate would blow an executor tick and destroy the very
// measurement it is taking. A capped certificate stops early with `capped=true`,
// and because the GO set only ever shrinks, everything it still grants is
// genuinely acceptable: the result is a CONSERVATIVE certificate. It can only
// under-report, never over-report. `first_result` keeps the un-dropped first
// pass so a caller can see how much the fixed point gave away.
//
// Every exit path leaves `certified` a verified fixed point of the resolver
// (`fixed_point_verified == true`, asserted below); the production executor
// depends on that guarantee to emit only certified GO commands.
// `agent_size` is a required validated AgentSize placed BEFORE `max_rounds`, so a
// bare numeric literal in that slot (the reproduced certify(gv,prev,req,5) footgun
// where 5 was meant for max_rounds) no longer compiles. `max_rounds` keeps its 0
// default and is now unambiguous because a required AgentSize precedes it.
inline Certificate certify(const GridView& grid,
                           const std::vector<AgentState>& prev,
                           const std::vector<Act>& requested,
                           AgentSize agent_size,
                           int max_rounds = 0) {
    const int n = static_cast<int>(prev.size());
    Certificate c;
    c.certified = requested;
    bool first = true;

    // Fixed point: run the kernel, drop every agent whose command was vetoed to
    // a commanded W, re-run. Dropping a mover to W turns it into a frozen leader
    // that can newly block a follower, so we must re-run rather than subtract a
    // single vetoed set. The GO set only shrinks, so this converges: each round
    // that changes anything removes at least one agent, bounding rounds by n.
    while (true) {
        c.final_result = resolve(grid, prev, c.certified, agent_size);
        if (first) {
            c.first_result = c.final_result;
            first = false;
        }
        bool dropped_any = false;
        for (int i = 0; i < n; ++i) {
            // A veto shows as: a non-W command that the kernel turned into W.
            if (c.certified[i] != Act::W &&
                c.final_result.decided[i] != c.certified[i]) {
                c.certified[i] = Act::W;
                ++c.dropped;
                dropped_any = true;
            }
        }
        if (!dropped_any) break;  // requested == accepted for every survivor
        ++c.rounds;
        if (max_rounds > 0 && c.rounds >= max_rounds) {
            // Capped exit (B1 / EXECUTOR.md 6.2). Re-resolve the reduced vector.
            // If EVERY survivor is already accepted verbatim the reduced vector
            // is a proven fixed point and we return it. Otherwise a single
            // targeted drop is NOT proven safe -- dropping a survivor can newly
            // block another survivor, and that new veto can cascade past this
            // round -- so we do not gamble on a bounded number of extra passes.
            // We demote EVERY remaining non-W command to W and resolve the
            // all-wait vector as a postcondition. All-W is accepted verbatim by
            // construction, so the returned vector is a verified fixed point on
            // this exit too, and the GO set only shrank.
            c.capped = true;
            const KernelResult check = resolve(grid, prev, c.certified, agent_size);
            bool survivor_vetoed = false;
            for (int i = 0; i < n; ++i) {
                if (c.certified[i] != Act::W &&
                    check.decided[i] != c.certified[i]) {
                    survivor_vetoed = true;
                    break;
                }
            }
            if (!survivor_vetoed) {
                c.final_result = check;  // reduced vector is already a fixed point
            } else {
                for (int i = 0; i < n; ++i) {
                    if (c.certified[i] != Act::W) {
                        c.certified[i] = Act::W;
                        ++c.dropped;
                    }
                }
                c.final_result = resolve(grid, prev, c.certified, agent_size);
            }
            break;
        }
    }

    // Postcondition, on EVERY exit path: the returned command vector is a fixed
    // point of the resolver. On the uncapped break this holds because the loop
    // only exits when a full resolve changed nothing; on the capped exit it
    // holds by the branch above. `c.final_result` is resolve(c.certified) on
    // both paths, so verifying it here does not add a resolve pass.
    c.fixed_point_verified = true;
    for (int i = 0; i < n; ++i) {
        if (c.final_result.decided[i] != c.certified[i]) {
            c.fixed_point_verified = false;
            break;
        }
    }
    assert(c.fixed_point_verified && "certify must return a resolver fixed point");
    return c;
}

}  // namespace atlas
