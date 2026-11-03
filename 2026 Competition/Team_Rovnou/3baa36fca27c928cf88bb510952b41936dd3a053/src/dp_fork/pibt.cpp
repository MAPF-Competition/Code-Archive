


#include "pibt.h"
#include "congestion.h"
#include "delay_state.h"
#include "SolverStats.h"
#include "dist_oracle.h"
#include "guide_admission.h"
#include "h0_probe.h"
#include "orient_h.h"
#include "local_phi.h"
#include "room_zones.h"
#include "pibt_regret.h"
#include "pibt_depth.h"
#include "pibt_work.h"
#include "readonly_h.h"
#include "trace.h"
#include "door_detour.h"
#include "hier_decomp.h"
#include "errand_lookthrough.h"

#include <climits>
#include <cstdint>





namespace DPFork{
namespace {

// B2 (review): this history is process-global, so racing's speculative rollouts
// would pollute the committed plan's anti-osc state. The data race is now killed
// by the B1 par guard (anti_osc ON -> par=false -> sequential). Sequential
// cross-rollout contamination remains for the opt-in anti_osc+racing combo; the
// permanent fix is to move this into RolloutCtx (per-rollout). anti_osc ships OFF.
std::vector<int>& anti_osc_last_locs() {
	static std::vector<int> locs;
	return locs;
}

int anti_osc_last_loc(int agent) {
	auto& locs = anti_osc_last_locs();
	if (agent < 0) return -1;
	if (agent >= static_cast<int>(locs.size())) {
		locs.resize(static_cast<std::size_t>(agent + 1), -1);
	}
	return locs[static_cast<std::size_t>(agent)];
}

void remember_anti_osc_prev_loc(int agent, int prev_loc) {
	auto& locs = anti_osc_last_locs();
	if (agent < 0) return;
	if (agent >= static_cast<int>(locs.size())) {
		locs.resize(static_cast<std::size_t>(agent + 1), -1);
	}
	locs[static_cast<std::size_t>(agent)] = prev_loc;
}

// DOOR-DETOUR (§5-P1) runtime signals. The articulation (door) set is a pure
// function of the static map, so it is computed once and cached.
inline bool door_is_articulation(SharedEnvironment* env, int cell) {
	static std::vector<std::uint8_t> art;
	static bool built = false;
	if (!built) {
		built = true;
		std::vector<std::uint8_t> walk(env->map.size());
		for (std::size_t i = 0; i < env->map.size(); ++i)
			walk[i] = env->map[i] == 0 ? 1 : 0;  // LoRR map: 1 = obstacle
		art = Hier::articulation_points(env->rows, env->cols, walk);
	}
	return cell >= 0 && cell < static_cast<int>(art.size()) && art[cell] != 0;
}

// Local blocker-chain proxy: the door's free grid-neighbours currently occupied
// (agents queued at the door) plus the frozen root -> >= 2 means the chain is
// growing (selectivity #2). Uses the causalPIBT occupancy snapshot.
inline int door_chain_len(SharedEnvironment* env,
                          const std::vector<bool>& occupied, int cell) {
	const int cols = env->cols, rows = env->rows;
	const int col = cell % cols, row = cell / cols;
	int n = 1;
	const int nb[4] = {col < cols - 1 ? cell + 1 : -1,
	                   row < rows - 1 ? cell + cols : -1,
	                   col > 0 ? cell - 1 : -1, row > 0 ? cell - cols : -1};
	for (int c : nb)
		if (c >= 0 && c < static_cast<int>(occupied.size()) && occupied[c]) ++n;
	return n;
}

}  // namespace

int get_gp_h(TrajLNS& lns, int ai, int target){
    int min_heuristic;

	// HReadonly (parallel restart-racing workers): answer from the caches
	// WITHOUT inserting. A labeled hit returns exactly the lazy value; a miss
	// falls back to the same ALT/Manhattan bound the empty-cache branch uses.
	// This replaces dist_seal's eager full drain, whose full-map BFS per goal
	// blew RSS 2.0 -> 16.3 GB on orz and starved every deadline-polled phase.
	// OFF (every non-racing thread): byte-identical lazy behavior below.
	if (DPFork::HReadonly::enabled()){
		if (!lns.traj_dists.empty() && !lns.traj_dists[ai].empty()){
			const DPFork::HReadonly::Probe probe =
				DPFork::HReadonly::probe_dist_2_path(lns.traj_dists[ai], target);
			if (probe.hit) return probe.value;
		} else if (!is_large_map(lns.env)){
			// Small-map fallback table: find(), NEVER operator[] (insert).
			const auto it = lns.heuristics.find(lns.tasks.at(ai));
			if (it != lns.heuristics.end()){
				const DPFork::HReadonly::Probe probe =
					DPFork::HReadonly::probe_heuristic(it->second, target);
				if (probe.hit) return probe.value;
			}
		}
		return (DistOracle::enabled() && DistOracle::alt_queries_enabled())
			? DistOracle::alt_h_agent(lns.env, ai, target, lns.tasks.at(ai))
			: manhattanDistance(target, lns.tasks.at(ai), lns.env);
	}

	if (is_large_map(lns.env)){
		if (!lns.traj_dists.empty() && !lns.traj_dists[ai].empty())
		{
			min_heuristic = get_dist_2_path(lns.traj_dists[ai], lns.env, target, &(lns.neighbors));
		}
		else
		{
			//P0a: ALT landmark lower bound instead of wall-blind Manhattan
			//(O(K) per query, no per-goal table churn at 10k distinct goals).
			min_heuristic = (DistOracle::enabled() &&
			                 DistOracle::alt_queries_enabled())
				? DistOracle::alt_h_agent(lns.env, ai, target, lns.tasks.at(ai))
				: manhattanDistance(target,lns.tasks.at(ai),lns.env);
		}
		return min_heuristic;
	}
	else{
		if (!lns.traj_dists.empty() && !lns.traj_dists[ai].empty())
		{
			min_heuristic = get_dist_2_path(lns.traj_dists[ai], lns.env, target, &(lns.neighbors));
		}
		else if (!lns.heuristics[lns.tasks.at(ai)].empty())
		{
			min_heuristic = get_heuristic(lns.heuristics[lns.tasks.at(ai)], lns.env, target, &(lns.neighbors));
		}
		else
		{
			min_heuristic = manhattanDistance(target,lns.tasks.at(ai),lns.env);
		}
		return min_heuristic;
	}
}

// ERRAND LOOK-THROUGH steer heuristic: the ranking cost from `cell` to an
// OVERRIDE target (the agent's next errand, latched mid-rollout). The guide
// path + orient-h both point at the OLD front goal, so they are bypassed on
// purpose; instead use the ALT landmark lower bound when available (O(K) per
// query, no per-goal table churn -- dist_seal-safe) else wall-blind Manhattan.
// This NEVER touches lns.heuristics[] / init_heuristic, so no lazy per-goal BFS
// can fire (the delayed-BFS guard, plan §5 t6).
static int errand_override_h(TrajLNS& lns, int ai, int cell, int target){
	if (DistOracle::enabled() && DistOracle::alt_queries_enabled())
		return DistOracle::alt_h_agent(lns.env, ai, cell, target);
	return manhattanDistance(target, cell, lns.env);
}

bool causalPIBT(int curr_id, int higher_id,std::vector<State>& prev_states,
	  std::vector<State>& next_states,
      std::vector<int>& prev_decision, std::vector<int>& decision,
		  std::vector<bool>& occupied, TrajLNS& lns, TiebreakSource& tb,
		  const std::vector<int>* task_override,
		  const PortalRoutes::Catalog* portal_catalog,
		  const std::vector<int>* portal_selection,
		  const std::vector<int>* portal_cursor, int depth
		  ){
	// The PIBT works like a causal PIBT when using MAPF-T model. But a normal PIBT when using MAPF model.

	assert(next_states[curr_id].location == -1);
	int prev_loc = prev_states[curr_id].location;
	int prev_orientation = prev_states[curr_id].orientation;
	int next[4] = { prev_loc + 1,prev_loc + lns.env->cols, prev_loc - 1, prev_loc - lns.env->cols};
	int orien_next_v = next[prev_orientation];
	const bool fallback_agent =
		lns.traj_dists.empty() ||
		curr_id >= static_cast<int>(lns.traj_dists.size()) ||
		lns.traj_dists[curr_id].empty();
	const bool anti_osc = H0Probe::anti_osc_enabled() && fallback_agent;
	const int anti_osc_last = anti_osc ? anti_osc_last_loc(curr_id) : -1;

	assert(prev_loc >= 0 && prev_loc < lns.env->map.size());

	// Bound the priority-inheritance recursion (pibt_depth.h): the push chain
	// recurses once per pushed agent, so its depth ~= active agent count and an
	// unbounded chain overflows the worker-thread stack on a large fleet
	// (orz 3600 -> stack-overflow, ASan-confirmed). Over the limit, fail this
	// push (the agent waits, decision[prev_loc] reclaimed) exactly like the
	// bottom-of-function push-fail, instead of crashing the whole run. The limit
	// is above every shipped team (<=1800) so shipped configs never reach it =
	// byte-identical; it only fires for the large-fleet (fraction-cap) experiments.
	if (depth > pibt_chain_depth_limit()) {
		SolverStats::inc(SolverStats::kPibtPushFails);
		next_states.at(curr_id) = State(prev_loc, -1, -1);
		decision.at(prev_loc) = curr_id;
		return false;
	}

	// P2 WORK-COUNTER bound (pibt_work.h, LORR_PIBT_MAX_WORK, default 0 =
	// unbounded = byte-identical): bound the TOTAL push effort of one root
	// call — what actually explodes on a saturated large fleet is retries
	// across successors (~branch^chain), not depth alone. Tiered: over
	// limit/3 only shallow pushes survive; over limit all pushes fail
	// gracefully (same push-fail semantics as the depth guard above).
	{
		const long long work_lim = PibtWork::limit();
		if (work_lim > 0) {
			if (depth == 0) PibtWork::reset_root();
			++PibtWork::counter();
			if (depth > 0 &&
			    !PibtWork::push_allowed(PibtWork::counter(), depth, work_lim)) {
				SolverStats::inc(SolverStats::kPibtPushFails);
				next_states.at(curr_id) = State(prev_loc, -1, -1);
				decision.at(prev_loc) = curr_id;
				return false;
			}
		}
	}

	// I3: long-frozen agents are non-pushable static bodies — they cannot
	// vacate (the simulator forces W for the whole freeze), so planning a
	// move or inheriting priority through them is fiction. They stay; a
	// pusher gets `false` back and tries its next successor, mirroring the
	// baseline failure semantics (decision[prev_loc] reclaim included).
	if (DelayState::is_frozen_agent(curr_id)) {
		SolverStats::inc(SolverStats::kPibtFrozenHolds);
		next_states.at(curr_id) = State(prev_loc, -1, -1);
		decision.at(prev_loc) = curr_id;
		return higher_id == -1;
	}

	// ERRAND LOOK-THROUGH: swap the steering target to the latched next errand
	// when this agent reached its front goal earlier in the rollout. OFF
	// (task_override == nullptr) or unlatched (< 0) keeps the front goal =
	// byte-identical. Latched -> the fallback heuristic (errand_override_h) is
	// forced below, so the stale guide path to the OLD goal is not consulted.
	int ovr_target = -1;
	if (task_override != nullptr && curr_id >= 0 &&
	    curr_id < static_cast<int>(task_override->size()))
		ovr_target = (*task_override)[curr_id];
	const bool override_active = ovr_target >= 0;
	int target = override_active ? ovr_target : lns.tasks.at(curr_id);
	const PortalRoutes::Route* portal_route =
		portal_catalog != nullptr && portal_selection != nullptr
			? PortalRoutes::selected_route(
				  *portal_catalog, *portal_selection, curr_id)
			: nullptr;
	const int route_cursor =
		portal_route != nullptr && portal_cursor != nullptr && curr_id >= 0 &&
		curr_id < static_cast<int>(portal_cursor->size())
			? (*portal_cursor)[curr_id]
			: -1;
	const bool route_active = portal_route != nullptr && route_cursor >= 0;
	if (route_active) target = portal_route->selected_portal;

	if (higher_id == -1){
		//fist agent in the chain, disallow cyclic movments by preventing other agents moving to first agent's previous location
		occupied[prev_loc] = true;
	}

	// for each neighbor of (prev_loc,prev_direction), and a wait copy of current location, generate a successor
	std::vector<int> neighbors;
	std::vector<PIBT_C> successors;
	getNeighborLocs(&(lns.neighbors),neighbors,prev_loc);
	const bool rot_rank = DelayState::rot_rank_enabled();
	// LORR_ROT_W (default 1 = identity): multiplier on the rot_rank turn cost.
	const int rot_w = DelayState::rot_weight();
	// LORR_ORIENT now owns whole-route guide construction. Keep the legacy
	// ranker branch compiled, but central policy disables it so an orientation
	// experiment cannot silently change both the guide and local PIBT ordering.
	const bool orient_on = OrientH::local_ranking_enabled();
	/*CONG-HOOK*/ // Live congestion counter (LORR_CONG, R3 default OFF;
	// hoisted: one cached-int gate check per causalPIBT call, zero work
	// when off). W is in the SAME gp_h step-cost unit the ranking uses
	// (R1): each planned occupancy of a neighbor cell — seeds (agents'
	// current cells) + chosen destinations of already-decided rollout
	// steps — costs cong_w ranking steps. Move successors only: the wait
	// successor's cell carries the agent's OWN seed/path contribution
	// (always >= 1), so a raw level(prev_loc) term would double-count
	// self-occupancy and uniformly tax waiting.
	const int cong_w = Congestion::cong_w();
	// DOOR-WAIT (room_zones.h, LORR_DOOR_WAIT, R3 default OFF; room-signature
	// pin): heavily penalize the WAIT successor when the agent sits on/next to a
	// 1-wide door, so it commits through instead of stalling the same-direction
	// queue at the chokepoint. Hoisted gate: one cached check per call, zero
	// work when off. Soft-additive on the wait successor ONLY (never a move,
	// never a mask), so an agent with no legal move still waits -> no deadlock.
	RoomZones& door_rz = RoomZones::instance();
	const bool door_wait_on =
		RoomZones::door_wait_enabled() && door_rz.built();
	const int door_wait_w = door_wait_on ? RoomZones::door_wait_w() : 0;
	// DOOR-ROT (room_zones.h, LORR_DOOR_ROT, R3 default OFF; room-signature
	// pin): penalize a MOVE successor that requires a turn while the agent sits
	// on a door/mouth cell. In the multi-step rollout this steers the trajectory
	// to turn toward the door in open room space BEFORE the chokepoint, so the
	// agent enters the free door immediately instead of rotating in the mouth
	// (measured: 2,517 tick of mouth-rotation while the door sits free). Soft-
	// additive on rotating move successors only (never the straight-through move,
	// never the wait successor) so a required turn is discouraged, not blocked.
	const bool door_rot_on =
		RoomZones::door_rot_enabled() && door_rz.built();
	const int door_rot_w = door_rot_on ? RoomZones::door_rot_w() : 0;
	const bool door_rot_here = door_rot_on && door_rz.in_rot_scope(prev_loc);
	const bool altq_on = DistOracle::altq_enabled();
	const int current_gradient_h = altq_on
			? (route_active
				? PortalRoutes::route_heuristic(
					  *portal_route, route_cursor, prev_loc, lns.env->cols)
				: override_active
				? errand_override_h(lns, curr_id, prev_loc, target)
				: (orient_on
					? OrientH::h(lns.env, prev_loc, prev_orientation, target)
					: get_gp_h(lns, curr_id, prev_loc)))
			: 0;
	// SM2(b) local guidance (LORR_PHI, default OFF — docs/SMALLMAP_PLAN.md §5).
	// Hoisted: one cached gate check per call. OFF -> phi_slot stays -1 and no
	// heuristic is touched, so the ranking is byte-identical to the incumbent.
	const bool phi_on = LocalPhi::enabled();
	const LocalPhi::KeyMode phi_key = LocalPhi::key_mode();
	const bool trace_selected =
		DPFork::Trace::selected(curr_id, lns.env->system_timestep);
	std::vector<DPFork::Trace::GuideRankCandidate> guide_counterfactual;
	if (trace_selected) guide_counterfactual.reserve(neighbors.size() + 1);
	int best_successor_gradient_h = INT_MAX;
	for (auto& neighbor: neighbors){

		assert(validateMove(prev_loc, neighbor, lns.env));
			const int ranking_base_h = route_active
				? PortalRoutes::route_heuristic(
					  *portal_route, route_cursor, neighbor, lns.env->cols)
				: override_active
					? errand_override_h(lns, curr_id, neighbor, target)
					: (orient_on
						? OrientH::h(lns.env, neighbor,
							get_d(neighbor - prev_loc, lns.env), target)
						: get_gp_h(lns, curr_id, neighbor));
		int min_heuristic = ranking_base_h;
		if (altq_on && min_heuristic < best_successor_gradient_h) {
			best_successor_gradient_h = min_heuristic;
		}

		// I3: soft cost for stepping onto a long-frozen body (LLLG insight:
		// freeze >> window, so it is a static obstacle; capped, not inf).
		min_heuristic += DelayState::penalty_at(neighbor);

		// Compatibility seam for the rejected additive door penalty. The gate now
		// owns executor-causal phased recovery; this constexpr-false branch keeps
		// the old API buildable without doing per-successor articulation work.
		if (DoorDetour::legacy_penalty_enabled() && DoorDetour::enabled()) {
			const int fscope = DelayState::penalty_at(neighbor);
			if (fscope > 0) {
				min_heuristic += DoorDetour::penalty(
					door_is_articulation(lns.env, neighbor),
					door_chain_len(lns.env, occupied, neighbor), fscope,
					DoorDetour::weight());
			}
		}

		/*CONG-HOOK*/ // see the hoisted gate above
		if (cong_w > 0) {
			min_heuristic += cong_w * Congestion::counter().level(neighbor);
		}

		// MAWPF-style rotation-aware ranking: entering a non-facing cell
		// costs real rotation steps in the LoRR action model (0 forward,
		// 1 side, 2 behind).
		if (rot_rank) {
			int rot = get_d(neighbor - prev_loc, lns.env) - prev_orientation;
			if (rot < 0) rot += 4;
			if (rot == 3) rot = 1;
			min_heuristic += rot_w * rot;
		}

		// DOOR-ROT: at a door/mouth cell, discourage moves that need a turn
		// (rot>0). rot = 90-degree turns to enter `neighbor` (0 straight, 1
		// side, 2 behind), same form as rot_rank. Straight-through (rot=0)
		// stays free, so the chokepoint move itself is never penalized.
		if (door_rot_here) {
			int rot = get_d(neighbor - prev_loc, lns.env) - prev_orientation;
			if (rot < 0) rot += 4;
			if (rot == 3) rot = 1;
			if (rot > 0) {
				min_heuristic += door_rot_w * rot;
				door_rz.note_door_rot();
			}
		}

		// LORR_PHI: step-indexed congestion penalty chi (0 when the episode
		// state is empty). First mode folds it into the primary key; Tie mode
		// parks it in the here-unused orientation slot for the comparator below.
		int phi_slot = -1;
		if (phi_on) {
			const int phi_pen = LocalPhi::chi(curr_id, neighbor);
			if (phi_key == LocalPhi::KeyMode::First) min_heuristic += phi_pen;
			else phi_slot = phi_pen;
		}
		const int tie_breaker = next_tiebreak(tb);
		successors.emplace_back(neighbor,min_heuristic,phi_slot,tie_breaker);
		if (trace_selected) {
			const int fallback_h = min_heuristic - ranking_base_h +
				manhattanDistance(target, neighbor, lns.env);
			guide_counterfactual.push_back({
				neighbor, min_heuristic, fallback_h,
				neighbor == orien_next_v, tie_breaker});
		}
	}

	if (altq_on && best_successor_gradient_h != INT_MAX) {
		DistOracle::record_alt_plateau(
			best_successor_gradient_h >= current_gradient_h);
	}

	// Gated wait successor: keeping the CURRENT heading, so orient-h
	// already prices any rotations still needed from here (no +1 fudge).
	const int wait_ranking_base_h = route_active
			? PortalRoutes::route_heuristic(
				  *portal_route, route_cursor, prev_loc, lns.env->cols)
			: override_active
			? errand_override_h(lns, curr_id, prev_loc, target)
			: (orient_on
				? OrientH::h(lns.env, prev_loc, prev_orientation, target)
				: get_gp_h(lns, curr_id, prev_loc));
	int wait_heuristic = wait_ranking_base_h;
	// Waiting must not dominate rotate-then-move once rotations carry cost.
	// Scale by rot_w too (identity at 1) so a >1 multiplier keeps the same
	// wait-vs-turn balance instead of making waiting trivially cheapest -> freeze.
	if (rot_rank) wait_heuristic += rot_w;

	// DOOR-WAIT: standing still on/next to a door is last-resort. The penalty is
	// large (default 1000 >> any h swing), so any legal move outranks waiting
	// here; the wait successor still stays in the list, so an agent with no
	// legal move is unaffected (it is the only candidate). Count engagement.
	if (door_wait_on && door_rz.near_door(prev_loc)) {
		wait_heuristic += door_wait_w;
		door_rz.note_door_wait();
	}

	int wait_phi_slot = -1;
	if (phi_on) {
		const int phi_pen = LocalPhi::chi(curr_id, prev_loc);
		if (phi_key == LocalPhi::KeyMode::First) wait_heuristic += phi_pen;
		else wait_phi_slot = phi_pen;
	}
	const int wait_tie_breaker = next_tiebreak(tb);
	successors.emplace_back(
		prev_loc, wait_heuristic, wait_phi_slot, wait_tie_breaker);
	if (trace_selected) {
		const int fallback_h = wait_heuristic - wait_ranking_base_h +
			manhattanDistance(target, prev_loc, lns.env);
		guide_counterfactual.push_back({
			prev_loc, wait_heuristic, fallback_h,
			prev_loc == orien_next_v, wait_tie_breaker});
	}


	// LORR_PIBT_REGRET (Phase R, default OFF): lifelong per-agent regret over the
	// 5 action slots, learned from repeated blocks, broken into the heuristic tie
	// AFTER forward-pref (keep the shipped forward bias) and before the random
	// tie-break. OFF => regret_on false => comparator byte-identical to HEAD.
	const bool regret_on = DPFork::PibtRegret::enabled();
	std::sort(successors.begin(), successors.end(),
		[&](PIBT_C& a, PIBT_C& b)
		{
			int diff[4] = {1,lns.env->cols,-1,-lns.env->cols};
			if (a.heuristic == b.heuristic){
					//tie break on prefer moving forward
					if (a.location==orien_next_v && b.location!=orien_next_v)
						return true;
					if (a.location!=orien_next_v && b.location==orien_next_v)
						return false;
					// LORR_PHI Tie mode: prefer the less-congested successor
					// (phi_pen parked in the orientation slot; -1 when OFF, so
					// this is skipped unless Tie mode actually populated it).
					if (phi_on && phi_key == LocalPhi::KeyMode::Tie &&
						a.orientation != b.orientation)
						return a.orientation < b.orientation;
					if (anti_osc) {
						const bool ab = GuideAdmission::anti_osc_prefers(
							a.location, b.location, anti_osc_last);
						const bool ba = GuideAdmission::anti_osc_prefers(
							b.location, a.location, anti_osc_last);
						if (ab != ba) return ab;
					}
					// Learned dodge: prefer the lower-regret direction for THIS
					// agent (state is read-only during the sort).
					if (regret_on) {
						const int sa = DPFork::PibtRegret::dir_slot(
							prev_loc, a.location, lns.env->cols);
						const int sb = DPFork::PibtRegret::dir_slot(
							prev_loc, b.location, lns.env->cols);
						const float ra =
							DPFork::PibtRegret::state().key(curr_id, sa);
						const float rb =
							DPFork::PibtRegret::state().key(curr_id, sb);
						if (ra != rb) return ra < rb;
					}
					// random tie break
					return a.tie_breaker < b.tie_breaker;
			}
			return a.heuristic < b.heuristic;
		});

    SolverStats::inc(SolverStats::kPibtCandidatesGenerated,
                     static_cast<long long>(successors.size()));
    const int best_heuristic =
        successors.empty() ? 0 : successors.front().heuristic;

    // [TRACE] pibt candidate layer (MICROSCOPE_PLAN §2.2, T0.3): the ranked
    // successor list for a traced agent -- each candidate cell + its guide-path
    // heuristic + rank. Guarded by selected() so a trace-disabled run builds no
    // payload (byte-identical). On the plain racing-off path this is the committed
    // decision; with LORR_RESTARTS racing on, speculative rollouts also emit
    // (filter to the committed rollout downstream -- deferred, per review Q1).
    if (trace_selected) {
        const bool guide_counterfactual_valid =
			!fallback_agent && !override_active && !route_active && !orient_on &&
			!anti_osc &&
            !(phi_on && phi_key == LocalPhi::KeyMode::Tie) && !regret_on;
        const DPFork::Trace::GuideCounterfactual counterfactual =
            DPFork::Trace::compare_guide_fallback(guide_counterfactual);
        std::string data = DPFork::Trace::guide_counterfactual_data(
                               guide_counterfactual_valid, counterfactual) +
                           ",\"current_loc\":" + std::to_string(prev_loc) +
                           ",\"target\":" + std::to_string(target) +
                           ",\"best_h\":" + std::to_string(best_heuristic) +
                           ",\"cands\":[";
        int rank = 0;
        for (const auto& s : successors) {
            if (rank) data += ",";
            const auto cf = std::find_if(
                guide_counterfactual.begin(), guide_counterfactual.end(),
                [&](const DPFork::Trace::GuideRankCandidate& candidate) {
                    return candidate.location == s.location;
                });
            data += "{\"loc\":" + std::to_string(s.location) +
                    ",\"h\":" + std::to_string(s.heuristic) +
                    ",\"fallback_h\":" +
                    std::to_string(cf == guide_counterfactual.end()
                                       ? s.heuristic
                                       : cf->fallback_h) +
                    ",\"rank\":" + std::to_string(rank) + "}";
            ++rank;
        }
        data += "]";
        DPFork::Trace::emit(lns.env->system_timestep, curr_id, "pibt", "cands",
                            data);
    }

    int ranked_index = 0;
    for (auto& next: successors){
        ++ranked_index;
        SolverStats::inc(SolverStats::kPibtCandidatesTried);
		if(occupied[next.location] && !(higher_id == -1 && prev_loc == next.location))
			continue;
		assert(validateMove(prev_loc, next.location, lns.env));
		
		if (next.location == -1)
			continue;
		if (decision[next.location] != -1){
			continue;
		}
		if (higher_id != -1 && prev_decision[next.location] == higher_id){
			continue;
		}
		next_states.at(curr_id) = State(next.location, -1, -1);
		decision.at(next.location) = curr_id;

        if (prev_decision.at(next.location) != -1 && 
			next_states.at(prev_decision.at(next.location)).location == -1){
            int lower_id = prev_decision.at(next.location);
			if (!causalPIBT(lower_id,curr_id,prev_states,next_states,
					prev_decision,decision,occupied,lns,tb,nullptr,
					portal_catalog,portal_selection,portal_cursor,depth + 1)){
				continue;
            }
        }

        SolverStats::inc(SolverStats::kPibtCandidatesSelected);
        SolverStats::inc(SolverStats::kPibtSelectedRankSum, ranked_index);
        if (next.heuristic > best_heuristic) {
            SolverStats::inc(SolverStats::kPibtSelectedHGap,
                             next.heuristic - best_heuristic);
        }
        if (anti_osc) remember_anti_osc_prev_loc(curr_id, prev_loc);
        if (phi_on) LocalPhi::note_selection(curr_id, next.location);
        // Phase R: reward the direction that placed successfully (regret -> 0).
        if (regret_on) {
            DPFork::PibtRegret::state().note_success(
                curr_id,
                DPFork::PibtRegret::dir_slot(prev_loc, next.location,
                                             lns.env->cols),
                DPFork::PibtRegret::weight());
            ++DPFork::PibtRegret::state().fires;
        }
        return true;
    }

    SolverStats::inc(SolverStats::kPibtPushFails);
    // Phase R: the agent could place NOTHING this call -- penalize the direction
    // it most wanted (the best-ranked successor) so next time a different tie is
    // preferred (learned dodge). front() is the post-sort best candidate.
    if (regret_on && !successors.empty()) {
        DPFork::PibtRegret::state().note_blocked(
            curr_id,
            DPFork::PibtRegret::dir_slot(prev_loc, successors.front().location,
                                         lns.env->cols),
            DPFork::PibtRegret::weight());
        ++DPFork::PibtRegret::state().fires;
    }
    next_states.at(curr_id) = State(prev_loc,-1 ,-1);;
    decision.at(prev_loc) = curr_id;
    if (anti_osc) remember_anti_osc_prev_loc(curr_id, prev_loc);
    return false;
}

Action getAction(State& prev, State& next){
	if (prev.location == next.location && prev.orientation == next.orientation){
		return Action::W;
	}
	if (prev.location != next.location && prev.orientation == next.orientation){
		return Action::FW;
	}
	if (next.orientation  == (prev.orientation+1)%4){
		return Action::CR;
	}
	if (next.orientation  == (prev.orientation+3)%4){
		return Action::CCR;
	}
	assert(false);
	return Action::W;
}

Action getAction(State& prev, int next_loc, SharedEnvironment* env){
	if (prev.location == next_loc){
		return Action::W;
	}
	int diff = next_loc -prev.location;
	// B3 (review): initialise so a diff outside {+-1, +-cols} cannot compare an
	// uninitialised value. Only validated successors reach here, so this path is
	// unreachable in practice -- the init + trailing return are defensive.
	int orientation = -1;
	if (diff == 1){
		orientation = 0;
	}
	if (diff == -1){
		orientation = 2;
	}
	if (diff == env->cols){
		orientation = 1;
	}
	if (diff == -env->cols){
		orientation = 3;
	}
	if (orientation == prev.orientation){
		return Action::FW;
	}
	if (orientation  == (prev.orientation+1)%4){
		return Action::CR;
	}
	if (orientation  == (prev.orientation+3)%4){
		return Action::CCR;
	}
	if (orientation  == (prev.orientation+2)%4){
		return Action::CR;
	}
	// B3 (review): a non-void function must return on every path; without this a
	// release build (NDEBUG) falls off the end here = UB.
	assert(false);
	return Action::W;
}

bool moveCheck(int id, std::vector<bool>& checked,
		std::vector<DCR>& decided, std::vector<Action>& actions, std::vector<int>& prev_decision){
	if (checked.at(id) && actions.at(id) == Action::FW)
		return true;
	checked.at(id) = true;

	if (actions.at(id) != Action::FW)
		return false;

	//move forward
	int target = decided.at(id).loc;
	assert(target != -1);

	int na = prev_decision[target];
	if (na == -1)
		return true;

	if (moveCheck(na,checked,decided,actions,prev_decision))
		return true;
	actions.at(id) = Action::W;
	return false;
	

	

	
	
}

}
