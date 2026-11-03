#pragma once
// The LOCAL GUIDANCE A* (plan section 5.4): a bounded, oriented, space-time search over
// (cell, orientation, action_slot) for ONE robot, priced by the soft reservation table.
// Framework-FREE: stdlib + atlas headers only.
//
// WHY ORIENTED, AND NOT A CELL PATH. The reference searches over cells because its agents
// are unoriented -- a step is a step. Atlas robots are not: leaving a cell costs a ROTATION
// first, three ticks that move the robot nowhere, and a cell-only guidance path cannot tell
// a WAIT from a TURN because both keep the cell. The measured Atlas fleet rotates once per
// three forward moves against the reference's once per twelve, so the thing this guidance
// exists to price is exactly the thing a cell path cannot see. The search state therefore
// carries the facing, and the successors are the four ATLAS actions -- FW, CR, CCR, W --
// each consuming ONE action slot.
//
// WHY THE COST KEY IS INTEGRAL, LEXICOGRAPHIC, AND HAS NO TIE LEFT OVER. The reference adds
// a 1e-7 float to order equal collision counts and SHUFFLES its successors with a mt19937.
// Neither may exist here: a float in an ordering key is a host-dependent verdict, and a
// shuffle is a different plan every run. So the key is four integers, and its last term is
// a stable (action, cell, orientation) code -- and beneath even that, the arena index, so
// the order is TOTAL and ten identical calls return one identical path.
//
// WHY A CUT NEVER RETURNS PARTIAL DATA. A half-expanded A* frontier is a path that leads
// somewhere the robot was never going. This planner has already shipped a distance oracle
// that returned a tentative bound as though it were settled, and PIBT ranked five candidate
// cells against it. So a bound (deadline, expansion cap, or an oracle that cannot answer)
// returns the PRIOR valid path or a TERMINAL HOLD -- a whole path, both of them, always.
#include <cstdint>
#include <vector>

#include "../../core/action.h"
#include "../../core/robot_state.h"
#include "../../geom/box_motion.h"
#include "../../runtime/deadline.h"
#include "../goal_distance.h"
#include "soft_reservations.h"
#include "types.h"

namespace atlas {

// What the search is asked to produce for ONE robot.
struct GuidanceRequest {
    int robot = -1;
    BoundaryState root{-1, 0};
    int goal_cell = -1;  // -1 = no errand. A value, not a hole: the robot holds.
    std::uint64_t task_generation = 0;
};

// WHY the search returned what it returned. Three cases, and there is no fourth: a path is
// PLANNED, or it is the prior one KEPT because a bound fired, or it is a HOLD because a
// bound fired and there was nothing to keep. A mechanism whose paths cannot be attributed
// to one of these has stopped being measurable.
enum class GuidanceOutcome {
    kPlanned,
    kSeedKept,
    kTerminalHold,
};

struct GuidanceSearchStats {
    long long expansions = 0;
    bool deadline_cut = false;
    bool node_cap_cut = false;
    bool distance_unavailable = false;  // the oracle could not answer: NOT a search failure
    GuidanceOutcome outcome = GuidanceOutcome::kPlanned;
};

// The all-W path: the robot holds its ROOT cell for the whole guidance horizon. Never
// empty, never short -- a consumer cannot tell a truncated path from a deliberate hold, so
// this mechanism does not produce truncated paths at all.
GuidancePath terminal_hold_path(const GuidanceRequest& request, int horizon);

// The cell a rotation CLAIMS. Atlas PIBT derives the action from the claimed CELL, so the
// only way to express "turn clockwise" to it is to claim the neighbour that lies clockwise.
// When that neighbour is a wall or off the grid there IS no cell that expresses the turn:
// the answer is -1 (no claim), never cell 0 and never the robot's own cell.
int rotation_claim_cell(int cell, int resulting_orientation, const GridView& grid);

// The cell ahead, or -1 when it is a wall or off the grid.
int forward_cell_of(int cell, int orientation, const GridView& grid);

// The step `action` produces from (cell, orientation). Returns false when the action is not
// executable there (an FW into a wall) -- the ONE place the action-to-step mapping lives, so
// the seed replayer and the A* successor generator cannot drift apart.
bool guidance_step_for(int action_slot, Act action, int cell, int orientation,
                       const GridView& grid, GuidanceStep& out);

// The boundary a robot will next be free to decide from. A COMMITTED robot is not at a
// boundary NOW: its action will complete whatever anyone plans, so guidance rooted at the
// cell it is in the middle of leaving would plan from a state that will never exist again.
BoundaryState guidance_root(const RobotState& state, int cols);

// The search engine. It OWNS its scratch memory and reuses it across robots and windows --
// a CLOSED set sized (horizon+1) * cells * 4 reallocated per robot per window is precisely
// the map-sized-structure-per-window defect this planner has shipped three times. Nothing
// published ever points into the scratch: `plan` returns a value.
class GuidanceSearch {
public:
    GuidanceSearch(GridView grid, SmallLllgProfile profile);

    // `prior` may be null. When a bound cuts the search, a NON-NULL prior that still
    // matches this request (robot, generation, root) is returned terminal-padded; otherwise
    // a terminal hold. The GoalDistance budget belongs to the CALLER: this never calls
    // begin_window, because spending the planner's expansion budget from inside an optional
    // improvement is how a mechanism starves the fleet it was meant to help.
    GuidancePath plan(const GuidanceRequest& request, GoalDistance& dist,
                      const SoftReservationTable& table, const Deadline& deadline,
                      const GuidancePath* prior, GuidanceSearchStats& stats);

private:
    struct Node {
        int id = 0;
        int parent = -1;
        int cell = 0;
        int orientation = 0;
        int slot = 0;
        int collide_slots = 0;  // action slots on which this path met at least one reservation
        int multiplicity = 0;   // total vertex/edge/terminal count along this path
        int rotations = 0;
        int waits = 0;
        long long f = 0;
        int key = 0;  // the stable (action, cell, orientation) code
        Act action = Act::W;
    };

    bool closed(int slot, int cell, int orientation) const;
    void close(int slot, int cell, int orientation);
    GuidancePath reconstruct(int node_id, const GuidanceRequest& request) const;
    GuidancePath keep(const GuidanceRequest& request, const GuidancePath* prior,
                      GuidanceSearchStats& stats) const;

    GridView grid_;
    SmallLllgProfile profile_;
    int cells_ = 0;

    std::vector<Node> arena_;
    std::vector<int> closed_stamp_;  // (horizon+1) * cells * 4, stamped not cleared
    int stamp_ = 0;
};

// True when `prior` is a path this request may keep: same robot, same goal generation, same
// root. Geometry alone is the most dangerous reuse available -- a robot standing on the
// right cell for an errand that no longer exists looks perfectly reusable.
bool prior_is_valid(const GuidancePath& prior, const GuidanceRequest& request);

// A path terminal-padded to `horizon` with waits on its final cell. Short is not partial:
// a suffix that ran out is a robot that parks, and it must SAY so.
GuidancePath pad_to_horizon(const GuidancePath& path, int horizon);

}  // namespace atlas
