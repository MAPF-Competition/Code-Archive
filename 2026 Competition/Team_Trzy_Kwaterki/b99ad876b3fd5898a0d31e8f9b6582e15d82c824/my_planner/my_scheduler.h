#ifndef MY_SCHEDULER_H
#define MY_SCHEDULER_H

#include "SharedEnv.h"
#include "heuristics.h"
#include <vector>
#include <unordered_set>

namespace MyScheduler {

void initialize(int preprocess_time_limit, SharedEnvironment* env);
void plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env);

// First-errand cells of currently unassigned (pooled) tasks, refreshed each
// scheduling round. Read-only between rounds — safe for the planner's
// parallel supplement pass (staging drift targets).
const std::vector<int>& free_task_first_errands();

// Bridge semaphore (LORR_XSEM_N, Q9b): throttle concurrent A<->B crossings.
// Call AFTER goals are set (Entry::update_goal_locations). An X-role agent whose
// NEXT leg crosses the bridge needs a ticket; if none are free it waits in place
// (its goal is cleared for this step, task untouched) until a ticket releases.
// No-op unless LORR_ZONE_G and LORR_XSEM_N are both on.
void apply_bridge_semaphore(SharedEnvironment* env);

// Target-room occupancy semaphore (LORR_ROOMSEM_ROOM / _N, Q9c): cap the number of
// agents whose goal is inside one congested room (e.g. room 5). Call after goals
// are set. No-op unless both knobs are set.
void apply_room_semaphore(SharedEnvironment* env);

// CORRECT region-occupancy semaphores (LORR_SEM="0+1:16,5:10", Q9d): cap how many
// agents may OCCUPY each bottleneck region at once, counting current occupants and
// blocking entry (path-through detection on the room tree) when full. Agents inside
// are never blocked, so the region drains. No leak from pass-through / local work.
void apply_region_semaphores(SharedEnvironment* env);

// True iff an open SMALL map whose room-doorway graph is a sparse tree (room-64-64-16,
// not random-64-64-10 / maze). Gates the room-semaphore auto-engage on map structure.
bool is_room_tree(SharedEnvironment* env);
// Bake the validated room-64-64-16 semaphore config (zone + bridge/room gates +
// time-gated corner cap + park 0.55). Env knobs still override. Call at init.
void enable_room_defaults(SharedEnvironment* env);

// Baked fleet-activation cap from the planner's preprocess analysis
// (dense MEDIUM maps). LORR_ACTIVE_CAP env still overrides for sweeps.
void set_active_cap(int cap);
// enable soft-assignment rematch (sweep + task-centric steal) with the given
// evaluation budget; called by the wrapper for orz-class maps (E41: +10.7%)
void set_rematch(int budget);
// orz-only: enable the validated stuck-region closure (close6). MUST be called only
// under the orz-exclusive gate (HUGE && area<2M) — it wrecks dense warehouse (-68%).
void set_orz_closure_defaults();

}

#endif
