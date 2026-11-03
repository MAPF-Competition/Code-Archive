"""
pyMAPFPlanner.py — Default naive Python Planner.

Each agent greedily rotates toward and moves to the neighbor cell
that minimizes Manhattan distance to its current goal.
"""
import MAPF

DELTA = {0: 1, 1: None, 2: -1, 3: None}  # filled in initialize
# 0 -> East
# 1 -> South
# 2 -> West
# 3 -> North


class pyMAPFPlanner:
    def __init__(self):
        self.env = None
        self.H = 3

    def initialize(self, preprocess_time_limit: int):
        DELTA[1] = self.env.cols
        DELTA[3] = -self.env.cols
        self.blocked_steps = [0] * self.env.num_of_agents

    def plan(self, time_limit: int) -> list:
        actions = [[MAPF.Action.W] for _ in range(self.env.num_of_agents)]

        occupied = set(s.location for s in self.env.curr_states)

        ranked_candidates = {}

        # 1. Generate, score, and sort candidates.
        for agent_id in range(self.env.num_of_agents):
            goal = self.get_goal(agent_id)

            candidates = self.generate_candidates(agent_id)

            valid_candidates = [
                c for c in candidates
                if isinstance(c, dict) and c.get("is_valid", False)
            ]

            for c in valid_candidates:
                c["score"] = self.score_candidate(c, goal, occupied)

            valid_candidates.sort(key=lambda c: c["score"])

            # Always ensure there is at least a wait option.
            if not valid_candidates:
                valid_candidates = [self.make_wait_candidate(agent_id)]

            ranked_candidates[agent_id] = valid_candidates

        # 2. Reservation horizon.
        max_h = max(
            (
                len(c["macro"])
                for cand_list in ranked_candidates.values()
                for c in cand_list
            ),
            default=1
        )

        used_pos = [dict() for _ in range(max_h + 1)]
        used_edge = [dict() for _ in range(max_h + 1)]

        # 3. Physical current positions at t=0.
        for i, s in enumerate(self.env.curr_states):
            used_pos[0][s.location] = i

        assigned = {}

        # 4. Start by assigning everyone to wait.
        # This makes current cells reserved at t=1, so other agents must "move blockers."
        for i in range(self.env.num_of_agents):
            wait_cand = self.make_wait_candidate(i)
            assigned[i] = wait_cand
            self.reserve_candidate(i, wait_cand, used_pos, used_edge)

        # 5. Process agents by priority.
        priority_order = self.compute_priority_order(ranked_candidates)

        for agent_id in priority_order:
            self.try_assign(
                agent_id,
                ranked_candidates,
                assigned,
                used_pos,
                used_edge,
                max_depth=1,   # start safe
            )

        # 6. Convert assigned candidates to one-step actions.
        for i in range(self.env.num_of_agents):
            cand = assigned.get(i)

            if cand is None or not cand["macro"]:
                actions[i] = [MAPF.Action.W]
            else:
                actions[i] = [cand["macro"][0]]

        return actions
    
    def make_wait_candidate(self, agent_id):
        s = self.env.curr_states[agent_id]

        return {
            "locs": [s.location, s.location],
            "oris": [s.orientation, s.orientation],
            "edges": [None],
            "macro": [MAPF.Action.W],
            "is_valid": True,
            "score": 10**9,
        }
    def try_assign(
        self,
        agent_id,
        ranked_candidates,
        assigned,
        used_pos,
        used_edge,
        depth=0,
        max_depth=1,
        visiting=None,
    ):
        if visiting is None:
            visiting = set()

        if depth > max_depth:
            return False

        if agent_id in visiting:
            return False

        visiting.add(agent_id)

        base_snapshot = self.snapshot_state(assigned, used_pos, used_edge)

        # Remove this agent's old reservation so it can choose again.
        old_cand = assigned.get(agent_id)

        if old_cand is not None:
            self.unreserve_candidate(agent_id, old_cand, used_pos, used_edge)
            del assigned[agent_id]

        for cand in ranked_candidates.get(agent_id, []):
            attempt_snapshot = self.snapshot_state(assigned, used_pos, used_edge)

            blockers = self.find_blockers(agent_id, cand, used_pos, used_edge)

            # Avoid recursive cycles.
            if any(b in visiting for b in blockers):
                self.restore_state(attempt_snapshot, assigned, used_pos, used_edge)
                continue

            # Temporarily remove blocker reservations.
            ok = True

            for b in blockers:
                b_cand = assigned.get(b)

                if b_cand is None:
                    ok = False
                    break

                self.unreserve_candidate(b, b_cand, used_pos, used_edge)
                del assigned[b]

            if not ok:
                self.restore_state(attempt_snapshot, assigned, used_pos, used_edge)
                continue

            # Assign current agent to this candidate.
            self.reserve_candidate(agent_id, cand, used_pos, used_edge)
            assigned[agent_id] = cand

            # Now recursively reassign blockers.
            success = True

            for b in blockers:
                if not self.try_assign(
                    b,
                    ranked_candidates,
                    assigned,
                    used_pos,
                    used_edge,
                    depth=depth + 1,
                    max_depth=max_depth,
                    visiting=visiting,
                ):
                    success = False
                    break

            if success:
                visiting.remove(agent_id)
                return True

            # Undo failed attempt.
            self.restore_state(attempt_snapshot, assigned, used_pos, used_edge)

        # Restore original state if this agent cannot be reassigned.
        self.restore_state(base_snapshot, assigned, used_pos, used_edge)

        visiting.remove(agent_id)
        return False

    def compute_priority_order(self, ranked_candidates):
        agents = list(range(self.env.num_of_agents))

        agents.sort(key=lambda i: (
            -self.blocked_steps[i],
            self.best_candidate_score(ranked_candidates, i),
            i
        ))

        return agents
    
    def find_blockers(self, agent_id, cand, used_pos, used_edge):
        blockers = set()

        locs = cand["locs"]
        edges = cand["edges"]

        # Vertex blockers.
        for t, loc in enumerate(locs):
            if t == 0:
                continue

            if t >= len(used_pos):
                break

            blocker = used_pos[t].get(loc)

            if blocker is not None and blocker != agent_id:
                blockers.add(blocker)

        # Edge blockers.
        for k, edge in enumerate(edges):
            if edge is None:
                continue

            t = k + 1

            if t >= len(used_edge):
                break

            src, dst = edge

            # Same directed edge.
            blocker = used_edge[t].get((src, dst))
            if blocker is not None and blocker != agent_id:
                blockers.add(blocker)

            # Head-on swap edge.
            blocker = used_edge[t].get((dst, src))
            if blocker is not None and blocker != agent_id:
                blockers.add(blocker)

        return blockers

    def snapshot_state(self, assigned, used_pos, used_edge):
        return (
            assigned.copy(),
            [d.copy() for d in used_pos],
            [d.copy() for d in used_edge],
        )

    def restore_state(self, snapshot, assigned, used_pos, used_edge):
        saved_assigned, saved_pos, saved_edge = snapshot

        assigned.clear()
        assigned.update(saved_assigned)

        for i in range(len(used_pos)):
            used_pos[i].clear()
            used_pos[i].update(saved_pos[i])

        for i in range(len(used_edge)):
            used_edge[i].clear()
            used_edge[i].update(saved_edge[i])

    def unreserve_candidate(self, agent_id, cand, used_pos, used_edge):
        for t, loc in enumerate(cand["locs"]):
            if t == 0:
                continue

            if t < len(used_pos):
                if used_pos[t].get(loc) == agent_id:
                    del used_pos[t][loc]

        for k, edge in enumerate(cand["edges"]):
            if edge is None:
                continue

            t = k + 1

            if t < len(used_edge):
                if used_edge[t].get(edge) == agent_id:
                    del used_edge[t][edge]

    def local_congestion_penalty(self, loc, occupied):
        if occupied is None:
            return 0

        r, c = divmod(loc, self.env.cols)
        penalty = 0

        for dr, dc in [(0,1), (1,0), (0,-1), (-1,0)]:
            nr, nc = r + dr, c + dc

            if nr < 0 or nr >= self.env.rows:
                continue
            if nc < 0 or nc >= self.env.cols:
                continue

            nl = nr * self.env.cols + nc

            if nl in occupied:
                penalty += 1

        return penalty

    def conflicts(self, cand, used_pos, used_edge):
        locs = cand["locs"]
        edges = cand["edges"]

        # Vertex conflicts.
        for t, loc in enumerate(locs):
            if t == 0:
                continue

            if t >= len(used_pos):
                break

            if loc in used_pos[t]:
                return True

        # Edge conflicts.
        for k, edge in enumerate(edges):
            if edge is None:
                continue

            t = k + 1

            if t >= len(used_edge):
                break

            src, dst = edge

            # Same edge or head-on swap.
            if edge in used_edge[t]:
                return True

            if (dst, src) in used_edge[t]:
                return True

        return False

    def reserve_candidate(self, agent_id, cand, used_pos, used_edge):
        for t, loc in enumerate(cand["locs"]):
            if t == 0:
                continue

            if t < len(used_pos):
                used_pos[t][loc] = agent_id

        for k, edge in enumerate(cand["edges"]):
            if edge is None:
                continue

            t = k + 1

            if t < len(used_edge):
                used_edge[t][edge] = agent_id

    def best_candidate_score(self, ranked_candidates, agent_id):
        candidates = ranked_candidates.get(agent_id, [])

        if not candidates:
            return 10**9

        return candidates[0]["score"]
    
    def get_goal(self, agent_id):
        goals = self.env.goal_locations[agent_id]

        if not goals:
            return None
        
        return MAPF.pair_first(goals[0])

    def manhattan(self, loc1, loc2):
        r1, c1 = divmod(loc1, self.env.cols)
        r2, c2 = divmod(loc2, self.env.cols)
        return abs(r2 - r1) + abs(c2 - c1)

    # Provides macro to achieve 1 tile movement in any direction
    def macro_to_face_and_move(self, ori, direction):
        cw = (direction - ori) % 4
        ccw = (ori - direction) % 4

        macro = []

        if cw <= ccw:
            macro.extend([MAPF.Action.CR] * cw)
        else:
            macro.extend([MAPF.Action.CCR] * ccw)

        macro.append(MAPF.Action.FW)
        return macro
    
    def orientation_change_from_move(self, move, ori):
        if move == MAPF.Action.CR:
            return (ori + 1) % 4
        elif move == MAPF.Action.CCR:
            return (ori - 1) % 4
        return ori

    def location_change_from_move(self, location, move, ori):
        new_location = location
        if move == MAPF.Action.CR or move == MAPF.Action.CCR or move == MAPF.Action.W:
            return new_location
        elif move == MAPF.Action.FW:
            new_location += DELTA[ori]
        return new_location

    # Generates Candidate Macros for Evaluation
    def generate_candidates(self, agent_id):
        s = self.env.curr_states[agent_id]

        macros = [[MAPF.Action.W]]

        for direction in range(4):
            macros.append(
                self.macro_to_face_and_move(s.orientation, direction)
            )

        candidates = []

        for macro in macros:
            cand = self.simulate_candidate(s.location, s.orientation, macro)
            candidates.append(cand)

        return candidates
    
    def in_bounds(self, loc):
        r, c = divmod(loc, self.env.cols)
        return 0 <= r < self.env.rows and 0 <= c < self.env.cols

    def simulate_candidate(self, start_loc, start_ori, macro):
        loc = start_loc
        ori = start_ori

        is_valid = True

        locs = [loc]
        oris = [ori]
        edges = [] # represented by pair two locations
        
        for i in range(len(macro)):
            locs.append(self.location_change_from_move(locs[i], macro[i], oris[i]))
            oris.append(self.orientation_change_from_move(macro[i],oris[i]))
            if locs[i] == locs[i+1]:
                edges.append(None)
            else:
                edges.append((locs[i],locs[i+1]))

        for loc in locs:
            if not self.in_bounds(loc):
                is_valid = False
                break

            if self.env.map[loc] != 0:
                is_valid = False
                break

        return {
        "locs": locs,
        "oris": oris,
        "edges": edges,
        "macro": macro,
        "is_valid": is_valid,}
    
    def congestion_penalty(self, loc):
        r, c = divmod(loc, self.env.cols)
        penalty = 0

        for other in self.env.curr_states:
            oloc = other.location
            orow, ocol = divmod(oloc, self.env.cols)

            dist = abs(r - orow) + abs(c - ocol)

            if dist == 0:
                penalty += 5
            elif dist == 1:
                penalty += 3
            elif dist == 2:
                penalty += 1

        return penalty
    
    def score_candidate(self, candidate, goal_location=None, occupied=None):
        macro = candidate["macro"]
        locs = candidate["locs"]

        start_loc = locs[0]
        end_loc = locs[-1]

        if goal_location is None:
            if all(a == MAPF.Action.W for a in macro):
                return 0
            return 10 + len(macro)

        start_dist = self.manhattan(start_loc, goal_location)
        end_dist = self.manhattan(end_loc, goal_location)

        score = end_dist

        progress = start_dist - end_dist
        score -= 0.5 * progress

        score += 0.1 * len(macro)

        turn_count = sum(a in [MAPF.Action.CR, MAPF.Action.CCR] for a in macro)
        score += 0.2 * turn_count

        if all(a == MAPF.Action.W for a in macro):
            score += 5

        for loc in locs[1:]:
            score += 0.7 * self.local_congestion_penalty(loc, occupied)

        return score
