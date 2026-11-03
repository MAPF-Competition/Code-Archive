import MAPF
import sys
import collections
import torch
import torch.nn as nn
import numpy as np
import os
import atexit
import traceback

# Orientation:
#   0: east/right, 1: south/down, 2: west/left, 3: north/up
DELTA = {0: 1, 1: None, 2: -1, 3: None}

FOV_SIZE = 5
FOV_OFFSET = FOV_SIZE // 2

MODEL_DIR = "/home/public/xht/LORR26_xht252/model"
ACTOR_PATH = os.path.join(MODEL_DIR, "actor_current.pth")

# -----------------------------
# Rule-layer hyperparameters
# -----------------------------
LONG_WAIT_THRESHOLD = 8
VERY_LONG_WAIT_THRESHOLD = 20
WAIT_PRIORITY_SCALE = 8.0
QUEUE_PRIORITY_SCALE = 0.03
RL_PRIORITY_BOOST = 1.0
RL_LOGIT_SCALE = 0.15
RANDOM_TIE_NOISE = 0.01

# Reward shaping used only for learning the priority micro-policy.
# The safety layer below is always authoritative.
COMPLETION_REWARD_SCALE = 2.0
MOVE_REWARD = 0.55
TURN_OR_WAIT_GO_REWARD = 0.08
BLOCKED_FW_PENALTY = -0.20
STOP_IDLE_PENALTY = -0.02
LONG_STUCK_PENALTY = -0.25
GLOBAL_WAIT_PENALTY_SCALE = -0.03
MOVEMENT_RATE_REWARD_SCALE = 0.25
UNSAFE_PREVENTION_REWARD_SCALE = 0.02


class IPPO_Actor(nn.Module):
    """2-logit actor.

    In the old executor the two actions meant STOP/GO.  In this executor,
    the rule layer decides GO/STOP, and the actor only samples a binary
    priority hint:
        0 -> normal priority
        1 -> priority boost in conflicts / release-chain ordering
    This keeps learned behavior from violating safety.
    """
    def __init__(self, obs_dim, action_dim=2):
        super(IPPO_Actor, self).__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, 64), nn.ReLU(),
            nn.Linear(64, 64), nn.ReLU(),
            nn.Linear(64, action_dim)
        )

    def forward(self, obs):
        return self.net(obs)


class pyExecutor:
    def __init__(self):
        self.env = None
        self.pid = os.getpid()
        gpu_id = self.pid % 2
        self.device = torch.device(f"cuda:{gpu_id}" if torch.cuda.is_available() else "cpu")

        # If LORR_DETERMINISTIC=1, use argmax priority hints for evaluation.
        # During training, leaving it unset keeps small exploration, but the
        # rule layer still guarantees conservative collision safety.
        self.deterministic = os.environ.get("LORR_DETERMINISTIC", "0") == "1"

        self.chunk_idx = 0

        self.agent_queues = collections.defaultdict(collections.deque)
        self.wait_times = None
        self.last_agent_r = None
        self.last_agent_c = None
        self.phy_last_locs = None
        self.phy_last_oris = None

        # Metrics for real objective alignment.
        self.metric_last_locs = None
        self.last_completed_tasks = None
        self.metric_acc = self._empty_metrics()

        self.obs_dim = 25 + 1 + 1
        self.actor = IPPO_Actor(self.obs_dim, action_dim=2).to(self.device)

        if os.path.exists(ACTOR_PATH):
            try:
                self.actor.load_state_dict(
                    torch.load(ACTOR_PATH, map_location=self.device, weights_only=True)
                )
            except Exception:
                traceback.print_exc(file=sys.stderr)

        self.actor.eval()

        self.buffer_obs = []
        self.buffer_actions = []
        self.buffer_logprobs = []
        self.buffer_rewards = []

        atexit.register(self.save_trajectory)

    # ------------------------------------------------------------------
    # Initialization / plan synchronization
    # ------------------------------------------------------------------
    def initialize(self, preprocess_time_limit: int):
        DELTA[1] = self.env.cols
        DELTA[3] = -self.env.cols

        num_agents = self.env.num_of_agents
        self.wait_times = np.zeros(num_agents, dtype=np.int32)
        self.phy_last_locs = np.full(num_agents, -1, dtype=np.int32)
        self.phy_last_oris = np.full(num_agents, -1, dtype=np.int32)
        self.metric_last_locs = np.full(num_agents, -1, dtype=np.int32)
        self.last_completed_tasks = self._get_completed_tasks()

        self.fov_dr = (
            torch.arange(-FOV_OFFSET, FOV_OFFSET + 1, device=self.device)
            .view(-1, 1)
            .repeat(1, FOV_SIZE)
            .view(-1)
        )
        self.fov_dc = torch.arange(-FOV_OFFSET, FOV_OFFSET + 1, device=self.device).repeat(FOV_SIZE)

        self.rows = self.env.rows
        self.cols = self.env.cols
        self.pad = FOV_OFFSET
        self.padded_rows = self.rows + 2 * self.pad
        self.padded_cols = self.cols + 2 * self.pad

        env_map_t = torch.tensor(self.env.map, dtype=torch.float32, device=self.device).view(self.rows, self.cols)
        self.static_map = torch.zeros((self.padded_rows, self.padded_cols), dtype=torch.float32, device=self.device)
        self.static_map[0:self.pad, :] = -1
        self.static_map[-self.pad:, :] = -1
        self.static_map[:, 0:self.pad] = -1
        self.static_map[:, -self.pad:] = -1
        self.static_map[self.pad:self.pad + self.rows, self.pad:self.pad + self.cols][env_map_t == 1] = -1
        self.global_map = self.static_map.clone()

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        """Mirror staged planner actions into an O(1) local deque.

        The C++ runner owns staged_actions; this mirror only helps the executor
        reason about the next action without doing slow list pops.
        """
        try:
            for i in range(len(plan.actions)):
                if len(plan.actions[i]) > 0:
                    # If the engine reset this agent's staged queue, reset ours too.
                    if len(staged_actions[i]) == 0:
                        self.agent_queues[i].clear()

                    for a in plan.actions[i]:
                        staged_actions[i].append(a)
                        self.agent_queues[i].append(a)
        except Exception:
            traceback.print_exc(file=sys.stderr)

        predicted = []
        for i in range(self.env.num_of_agents):
            if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
                predicted.append(MAPF.State(-1, -1, 0))
            else:
                state = self.env.curr_states[i]
                predicted.append(MAPF.State(state.location, -1, state.orientation))
        return predicted

    # ------------------------------------------------------------------
    # Core execution
    # ------------------------------------------------------------------
    def next_command(self, exec_time_limit: int) -> list:
        num_agents = self.env.num_of_agents
        commands = [MAPF.ExecutionCommand.STOP] * num_agents

        try:
            locs, oris, valid_agents, valid_idx = self._read_current_states(num_agents)
            if len(valid_agents) == 0:
                return commands

            actual_moved, forced_noop_go = self._update_physical_progress_and_sync_queues(locs, oris, valid_agents)
            top_actions, wants_fw, next_locs = self._build_intents(locs, oris, valid_agents)

            # If a local W was popped for this tick, the engine still needs a
            # GO command to consume that staged no-op.  Do not accidentally
            # treat the following queued action as executable in the same tick.
            for _aid in np.where(forced_noop_go)[0]:
                top_actions[_aid] = MAPF.Action.W
                wants_fw[_aid] = False
                next_locs[_aid] = locs[_aid]

            # Important: do NOT treat "location has not changed this tick" as stuck.
            # In the Execution Track a FW/turn action may require many ticks
            # to finish (for example -a 100), so physical location changes are
            # sparse even when the executor is making correct progress.
            # wait_times therefore means "blocked-by-safety FW wait", and is
            # updated only after the rule safety layer decides allowed_fw.

            obs, obs_agents = self._build_observations(locs, valid_agents, wants_fw)
            if obs is None or obs.size(0) == 0:
                return commands

            priority_hint, log_probs_t, action_scores = self._sample_priority_hints(obs)

            # Map policy output rows back to global agent ids.
            policy_action_full = np.zeros(num_agents, dtype=np.int32)
            policy_score_full = np.zeros(num_agents, dtype=np.float32)
            policy_action_full[obs_agents] = priority_hint
            policy_score_full[obs_agents] = action_scores

            priorities = self._compute_priorities(
                valid_agents=valid_agents,
                wants_fw=wants_fw,
                policy_action_full=policy_action_full,
                policy_score_full=policy_score_full,
            )

            allowed_fw, safety_stats = self._resolve_safe_forward_set(
                valid_agents=valid_agents,
                locs=locs,
                next_locs=next_locs,
                wants_fw=wants_fw,
                priorities=priorities,
            )

            # Update blocked-wait counters after safety resolution.  This is
            # the counter used for priority aging and reward shaping.
            # A FW that is allowed to GO is progress even if the physical
            # location will not change until the action has accumulated enough
            # execution ticks.
            blocked_fw_mask = wants_fw & valid_idx & (~allowed_fw) & (~forced_noop_go)
            self.wait_times[blocked_fw_mask] += 1
            self.wait_times[~blocked_fw_mask] = 0

            # Final command construction:
            #   - FW is GO only when the rule layer says safe.
            #   - CR/CCR/W are GO so the staged action queue can advance.
            #   - Empty queues are STOP.
            for i in valid_agents:
                if forced_noop_go[i]:
                    commands[i] = MAPF.ExecutionCommand.GO
                    continue

                if len(self.agent_queues[i]) == 0:
                    commands[i] = MAPF.ExecutionCommand.STOP
                    continue

                act = top_actions[i]
                if act == MAPF.Action.FW:
                    commands[i] = MAPF.ExecutionCommand.GO if allowed_fw[i] else MAPF.ExecutionCommand.STOP
                elif act in (MAPF.Action.CR, MAPF.Action.CCR, MAPF.Action.W):
                    commands[i] = MAPF.ExecutionCommand.GO
                else:
                    commands[i] = MAPF.ExecutionCommand.STOP

            completed_delta = self._completed_task_delta()
            tick_metrics = self._update_metrics(
                valid_agents=valid_agents,
                locs=locs,
                actual_moved=actual_moved,
                wants_fw=wants_fw,
                allowed_fw=allowed_fw,
                commands=commands,
                safety_stats=safety_stats,
                completed_delta=completed_delta,
            )

            rewards = self._shape_rewards(
                obs_agents=obs_agents,
                top_actions=top_actions,
                wants_fw=wants_fw,
                allowed_fw=allowed_fw,
                commands=commands,
                policy_action_full=policy_action_full,
                tick_metrics=tick_metrics,
                forced_noop_go=forced_noop_go,
            )

            self.buffer_obs.append(obs.cpu())
            self.buffer_actions.append(torch.tensor(priority_hint, dtype=torch.long).cpu())
            self.buffer_logprobs.append(log_probs_t.cpu())
            self.buffer_rewards.extend(rewards.tolist())

            # Write chunks often enough to survive runner termination.
            if len(self.buffer_obs) >= 500:
                self.save_trajectory()

        except Exception:
            traceback.print_exc(file=sys.stderr)

        return commands

    # ------------------------------------------------------------------
    # State / observation helpers
    # ------------------------------------------------------------------
    def _read_current_states(self, num_agents):
        locs = np.full(num_agents, -1, dtype=np.int32)
        oris = np.zeros(num_agents, dtype=np.int32)

        for i in range(min(num_agents, len(self.env.curr_states))):
            s = self.env.curr_states[i]
            if s:
                locs[i] = int(s.location)
                oris[i] = int(s.orientation)

        valid_idx = locs >= 0
        valid_agents = np.where(valid_idx)[0]
        return locs, oris, valid_agents, valid_idx

    def _update_physical_progress_and_sync_queues(self, locs, oris, valid_agents):
        """Pop local queue entries that have physically completed.

        W needs special handling: it has no physical signature, but the runner
        still needs one GO command to consume the staged no-op.  Therefore we
        pop at most one W and return forced_noop_go[i]=True for this tick.
        """
        actual_moved = np.zeros(len(locs), dtype=bool)
        forced_noop_go = np.zeros(len(locs), dtype=bool)
        if self.metric_last_locs is not None:
            actual_moved = (locs != self.metric_last_locs) & (locs >= 0) & (self.metric_last_locs >= 0)

        for i in valid_agents:
            curr_loc = locs[i]
            curr_ori = oris[i]

            if self.phy_last_locs[i] == -1:
                self.phy_last_locs[i] = curr_loc
                self.phy_last_oris[i] = curr_ori

            while self.agent_queues[i]:
                act = self.agent_queues[i][0]
                finished = False

                if act == MAPF.Action.FW:
                    finished = curr_loc != self.phy_last_locs[i]
                elif act in (MAPF.Action.CR, MAPF.Action.CCR):
                    finished = curr_ori != self.phy_last_oris[i]
                elif act == MAPF.Action.W:
                    # Consume exactly one W with a forced GO this tick, then
                    # stop syncing this agent so the following action is not
                    # considered executable before the engine consumes W.
                    self.agent_queues[i].popleft()
                    self.phy_last_locs[i] = curr_loc
                    self.phy_last_oris[i] = curr_ori
                    forced_noop_go[i] = True
                    break

                if finished:
                    self.agent_queues[i].popleft()
                    self.phy_last_locs[i] = curr_loc
                    self.phy_last_oris[i] = curr_ori
                else:
                    break

        self.metric_last_locs = locs.copy()
        return actual_moved, forced_noop_go

    def _build_intents(self, locs, oris, valid_agents):
        top_actions = np.full(len(locs), None, dtype=object)
        wants_fw = np.zeros(len(locs), dtype=bool)
        next_locs = locs.copy()

        for i in valid_agents:
            if not self.agent_queues[i]:
                continue

            act = self.agent_queues[i][0]
            top_actions[i] = act

            if act == MAPF.Action.FW:
                # wants_fw means the staged top action is FW.  The target may
                # still be invalid; in that case the safety layer will block it
                # and the metrics will correctly count a blocked FW instead of
                # silently treating the agent as idle.
                wants_fw[i] = True
                nxt = self._forward_location(locs[i], oris[i])
                if nxt >= 0:
                    next_locs[i] = nxt
                else:
                    next_locs[i] = locs[i]

        return top_actions, wants_fw, next_locs

    def _forward_location(self, loc, ori):
        if loc < 0:
            return -1

        r, c = divmod(int(loc), self.cols)
        if ori == 0:
            if c + 1 >= self.cols:
                return -1
            nxt = loc + 1
        elif ori == 1:
            if r + 1 >= self.rows:
                return -1
            nxt = loc + self.cols
        elif ori == 2:
            if c - 1 < 0:
                return -1
            nxt = loc - 1
        elif ori == 3:
            if r - 1 < 0:
                return -1
            nxt = loc - self.cols
        else:
            return -1

        if 0 <= nxt < self.rows * self.cols and self.env.map[nxt] == 0:
            return int(nxt)
        return -1

    def _build_observations(self, locs, valid_agents, wants_fw):
        locs_t = torch.tensor(locs, dtype=torch.long, device=self.device)
        valid_mask_t = locs_t >= 0
        valid_locs = locs_t[valid_mask_t]

        if valid_locs.numel() == 0:
            return None, np.array([], dtype=np.int32)

        if self.last_agent_r is not None:
            self.global_map[self.last_agent_r, self.last_agent_c] = self.static_map[self.last_agent_r, self.last_agent_c]

        agent_r = (valid_locs // self.cols) + self.pad
        agent_c = (valid_locs % self.cols) + self.pad

        self.global_map[agent_r, agent_c] = 1.0
        self.last_agent_r, self.last_agent_c = agent_r, agent_c

        idx_r = agent_r.unsqueeze(1) + self.fov_dr.unsqueeze(0)
        idx_c = agent_c.unsqueeze(1) + self.fov_dc.unsqueeze(0)
        fov_t = self.global_map[idx_r, idx_c]
        fov_t[:, FOV_SIZE * FOV_SIZE // 2] = 0.0

        obs_agents = np.where(locs >= 0)[0]
        intents = torch.tensor(wants_fw[obs_agents].astype(np.float32), dtype=torch.float32, device=self.device).unsqueeze(1)
        waits = np.clip(self.wait_times[obs_agents] / float(VERY_LONG_WAIT_THRESHOLD), 0.0, 1.0)
        waits_t = torch.tensor(waits, dtype=torch.float32, device=self.device).unsqueeze(1)

        obs = torch.cat([fov_t, intents, waits_t], dim=1)
        return obs, obs_agents

    def _sample_priority_hints(self, obs):
        with torch.no_grad():
            logits = self.actor(obs)
            dist = torch.distributions.Categorical(logits=logits)

            if self.deterministic:
                actions_t = torch.argmax(logits, dim=1)
                log_probs_t = dist.log_prob(actions_t)
            else:
                actions_t = dist.sample()
                log_probs_t = dist.log_prob(actions_t)

            # Continuous tie-breaker: positive means the actor prefers priority boost.
            scores_t = logits[:, 1] - logits[:, 0]

        return actions_t.cpu().numpy(), log_probs_t, scores_t.cpu().numpy().astype(np.float32)

    # ------------------------------------------------------------------
    # Rule safety layer
    # ------------------------------------------------------------------
    def _compute_priorities(self, valid_agents, wants_fw, policy_action_full, policy_score_full):
        priorities = np.zeros(len(wants_fw), dtype=np.float32)

        for i in valid_agents:
            q_len = len(self.agent_queues[i])
            wait = float(self.wait_times[i])

            # Strong baseline: old/stuck agents and long queues get released first.
            p = WAIT_PRIORITY_SCALE * wait
            p += QUEUE_PRIORITY_SCALE * min(q_len, 200)

            if self.wait_times[i] >= LONG_WAIT_THRESHOLD:
                p += 20.0
            if self.wait_times[i] >= VERY_LONG_WAIT_THRESHOLD:
                p += 50.0

            # RL only nudges ordering.  It cannot directly force GO.
            if policy_action_full[i] == 1:
                p += RL_PRIORITY_BOOST
            p += RL_LOGIT_SCALE * float(policy_score_full[i])

            # Small deterministic-ish random tie noise avoids stable symmetric ties.
            p += np.random.uniform(0.0, RANDOM_TIE_NOISE)
            priorities[i] = p

        return priorities

    def _resolve_safe_forward_set(self, valid_agents, locs, next_locs, wants_fw, priorities):
        """Return safe FW permissions.

        Safety policy:
          1. prevent point conflicts;
          2. forbid two-agent edge swaps;
          3. allow release chains into free cells;
          4. allow directed cycles of length >= 3 to move together;
          5. block all unresolved occupied-target moves.
        """
        n = len(locs)
        allowed = np.zeros(n, dtype=bool)
        candidates = {int(i) for i in valid_agents if wants_fw[i] and next_locs[i] != locs[i]}

        stats = {
            "point_conflict_blocks": 0,
            "edge_swap_blocks": 0,
            "occupied_chain_blocks": 0,
            "cycle_releases": 0,
        }

        if not candidates:
            return allowed, stats

        # 1) Point conflicts: one target cell can have only one entering agent.
        by_target = collections.defaultdict(list)
        for i in candidates:
            by_target[int(next_locs[i])].append(i)

        for cell, contenders in by_target.items():
            if len(contenders) <= 1:
                continue
            contenders.sort(key=lambda a: priorities[a], reverse=True)
            winner = contenders[0]
            for loser in contenders[1:]:
                if loser in candidates:
                    candidates.remove(loser)
                    stats["point_conflict_blocks"] += 1

        if not candidates:
            return allowed, stats

        loc_to_agent = {int(locs[i]): int(i) for i in valid_agents}

        # 2) Forbid two-agent edge swaps.
        to_remove = set()
        for i in list(candidates):
            j = loc_to_agent.get(int(next_locs[i]), -1)
            if j in candidates and int(next_locs[j]) == int(locs[i]):
                to_remove.add(i)
                to_remove.add(j)

        if to_remove:
            stats["edge_swap_blocks"] += len(to_remove)
            candidates.difference_update(to_remove)

        if not candidates:
            return allowed, stats

        # Build dependency graph: i depends on j if i wants to enter j's current cell.
        reverse_deps = collections.defaultdict(list)
        successor = {}
        for i in candidates:
            j = loc_to_agent.get(int(next_locs[i]), -1)
            if j != -1 and j != i:
                successor[i] = j
                reverse_deps[j].append(i)

        movable = {i: False for i in candidates}
        q = collections.deque()

        # 3) Release chains into currently free cells.
        for i in candidates:
            occ = loc_to_agent.get(int(next_locs[i]), -1)
            if occ == -1:
                movable[i] = True
                q.append(i)

        while q:
            released = q.popleft()
            for pred in reverse_deps.get(released, []):
                if pred in candidates and not movable[pred]:
                    movable[pred] = True
                    q.append(pred)

        # 4) Detect directed cycles.  Length >= 3 is safe as a simultaneous rotation.
        visited = set()
        for start in list(candidates):
            if movable.get(start, False) or start in visited:
                continue

            path = []
            pos = {}
            cur = start
            while cur in candidates and not movable.get(cur, False):
                if cur in pos:
                    cycle = path[pos[cur]:]
                    if len(cycle) >= 3:
                        stats["cycle_releases"] += 1
                        for node in cycle:
                            if not movable[node]:
                                movable[node] = True
                                q.append(node)
                    break

                if cur in visited:
                    break

                pos[cur] = len(path)
                path.append(cur)

                nxt_agent = loc_to_agent.get(int(next_locs[cur]), -1)
                if nxt_agent not in candidates:
                    break
                cur = nxt_agent

            visited.update(path)

            # Release any chain feeding into a newly released cycle.
            while q:
                released = q.popleft()
                for pred in reverse_deps.get(released, []):
                    if pred in candidates and not movable[pred]:
                        movable[pred] = True
                        q.append(pred)

        for i in candidates:
            if movable.get(i, False):
                allowed[i] = True
            else:
                stats["occupied_chain_blocks"] += 1

        return allowed, stats

    # ------------------------------------------------------------------
    # Metrics / rewards
    # ------------------------------------------------------------------
    def _empty_metrics(self):
        return {
            "tick_count": 0,
            "completed_delta_sum": 0,
            # physical_move_count: actual cell-location changes observed in env.curr_states.
            # With large -a this is naturally sparse.
            "physical_move_count": 0,
            # productive_move_count: FW actions that the rule layer allowed to GO.
            # This is the better training-selection signal for Execution Track.
            "productive_move_count": 0,
            # Keep actual_move_count for backward compatibility; it mirrors physical_move_count.
            "actual_move_count": 0,
            "valid_agent_count": 0,
            "command_go_count": 0,
            "allowed_fw_count": 0,
            "wanted_fw_count": 0,
            "blocked_fw_count": 0,
            "wait_sum": 0.0,
            "stuck_count_sum": 0,
            "long_stuck_count_sum": 0,
            "point_conflict_blocks": 0,
            "edge_swap_blocks": 0,
            "occupied_chain_blocks": 0,
            "cycle_releases": 0,
        }

    def _get_completed_tasks(self):
        # Different runner bindings have used slightly different names.
        for name in (
            "numTaskFinished",
            "num_task_finished",
            "num_tasks_finished",
            "tasks_finished",
            "finished_tasks",
        ):
            if hasattr(self.env, name):
                try:
                    return int(getattr(self.env, name))
                except Exception:
                    pass
        return 0

    def _completed_task_delta(self):
        cur = self._get_completed_tasks()
        if self.last_completed_tasks is None:
            self.last_completed_tasks = cur
            return 0
        delta = max(0, cur - self.last_completed_tasks)
        self.last_completed_tasks = cur
        return delta

    def _update_metrics(self, valid_agents, locs, actual_moved, wants_fw, allowed_fw, commands, safety_stats, completed_delta):
        valid_count = int(len(valid_agents))
        physical_move_count = int(np.sum(actual_moved[valid_agents]))
        wanted_fw_count = int(np.sum(wants_fw[valid_agents]))
        allowed_fw_count = int(np.sum(allowed_fw[valid_agents]))
        blocked_fw_count = max(0, wanted_fw_count - allowed_fw_count)
        productive_move_count = allowed_fw_count
        # Backward-compatible alias.  Do not use this for score unless you
        # really want sparse physical location changes.
        actual_move_count = physical_move_count
        command_go_count = int(sum(1 for i in valid_agents if commands[i] == MAPF.ExecutionCommand.GO))

        wait_sum = float(np.sum(self.wait_times[valid_agents])) if valid_count else 0.0
        stuck_count = int(np.sum(self.wait_times[valid_agents] > 0)) if valid_count else 0
        long_stuck_count = int(np.sum(self.wait_times[valid_agents] >= LONG_WAIT_THRESHOLD)) if valid_count else 0

        tick_metrics = {
            "valid_count": valid_count,
            "actual_move_count": actual_move_count,
            "physical_move_count": physical_move_count,
            "productive_move_count": productive_move_count,
            "movement_rate": physical_move_count / max(1, valid_count),
            "physical_move_rate": physical_move_count / max(1, valid_count),
            "productive_move_rate": productive_move_count / max(1, valid_count),
            "wanted_fw_count": wanted_fw_count,
            "allowed_fw_count": allowed_fw_count,
            "blocked_fw_count": blocked_fw_count,
            "command_go_count": command_go_count,
            "avg_wait": wait_sum / max(1, valid_count),
            "stuck_rate": stuck_count / max(1, valid_count),
            "long_stuck_rate": long_stuck_count / max(1, valid_count),
            "completed_delta": int(completed_delta),
            "unsafe_prevented": int(
                safety_stats.get("point_conflict_blocks", 0)
                + safety_stats.get("edge_swap_blocks", 0)
                + safety_stats.get("occupied_chain_blocks", 0)
            ),
        }

        self.metric_acc["tick_count"] += 1
        self.metric_acc["completed_delta_sum"] += int(completed_delta)
        self.metric_acc["actual_move_count"] += actual_move_count
        self.metric_acc["physical_move_count"] += physical_move_count
        self.metric_acc["productive_move_count"] += productive_move_count
        self.metric_acc["valid_agent_count"] += valid_count
        self.metric_acc["command_go_count"] += command_go_count
        self.metric_acc["allowed_fw_count"] += allowed_fw_count
        self.metric_acc["wanted_fw_count"] += wanted_fw_count
        self.metric_acc["blocked_fw_count"] += blocked_fw_count
        self.metric_acc["wait_sum"] += wait_sum
        self.metric_acc["stuck_count_sum"] += stuck_count
        self.metric_acc["long_stuck_count_sum"] += long_stuck_count

        for k in ("point_conflict_blocks", "edge_swap_blocks", "occupied_chain_blocks", "cycle_releases"):
            self.metric_acc[k] += int(safety_stats.get(k, 0))

        return tick_metrics

    def _shape_rewards(self, obs_agents, top_actions, wants_fw, allowed_fw, commands, policy_action_full, tick_metrics, forced_noop_go):
        rewards = np.zeros(len(obs_agents), dtype=np.float32)

        global_term = 0.0
        global_term += COMPLETION_REWARD_SCALE * float(tick_metrics["completed_delta"]) / max(1, tick_metrics["valid_count"])
        global_term += MOVEMENT_RATE_REWARD_SCALE * float(tick_metrics.get("productive_move_rate", tick_metrics["movement_rate"]))
        global_term += GLOBAL_WAIT_PENALTY_SCALE * float(tick_metrics["avg_wait"])
        global_term += UNSAFE_PREVENTION_REWARD_SCALE * float(tick_metrics["unsafe_prevented"]) / max(1, tick_metrics["valid_count"])

        for row, aid in enumerate(obs_agents):
            act = top_actions[aid]
            r = global_term

            if forced_noop_go[aid]:
                r += TURN_OR_WAIT_GO_REWARD
                rewards[row] = r
                continue

            if len(self.agent_queues[aid]) == 0:
                rewards[row] = r
                continue

            if act == MAPF.Action.FW:
                if allowed_fw[aid] and commands[aid] == MAPF.ExecutionCommand.GO:
                    r += MOVE_REWARD
                else:
                    r += BLOCKED_FW_PENALTY
            elif act in (MAPF.Action.CR, MAPF.Action.CCR, MAPF.Action.W):
                if commands[aid] == MAPF.ExecutionCommand.GO:
                    r += TURN_OR_WAIT_GO_REWARD
                else:
                    r += STOP_IDLE_PENALTY
            else:
                r += STOP_IDLE_PENALTY

            # Priority hints should help stuck agents win conflicts, not spam boost forever.
            if policy_action_full[aid] == 1 and allowed_fw[aid]:
                r += 0.05
            elif policy_action_full[aid] == 1 and wants_fw[aid] and not allowed_fw[aid]:
                r -= 0.03

            if self.wait_times[aid] >= LONG_WAIT_THRESHOLD:
                r += LONG_STUCK_PENALTY
            if self.wait_times[aid] >= VERY_LONG_WAIT_THRESHOLD:
                r += 2.0 * LONG_STUCK_PENALTY

            rewards[row] = r

        return rewards

    # ------------------------------------------------------------------
    # Persistence
    # ------------------------------------------------------------------
    def save_trajectory(self):
        if len(self.buffer_obs) == 0:
            return

        try:
            os.makedirs(MODEL_DIR, exist_ok=True)

            obs_tensor = torch.cat(self.buffer_obs, dim=0)
            actions_tensor = torch.cat(self.buffer_actions, dim=0)
            logprobs_tensor = torch.cat(self.buffer_logprobs, dim=0)
            sampled_rewards = self.buffer_rewards.copy()
            metrics = dict(self.metric_acc)

            # Derived metrics saved in every chunk for easier training selection.
            valid_total = max(1, metrics["valid_agent_count"])
            metrics["movement_rate"] = metrics["actual_move_count"] / valid_total
            metrics["physical_move_rate"] = metrics.get("physical_move_count", metrics["actual_move_count"]) / valid_total
            metrics["productive_move_rate"] = metrics.get("productive_move_count", 0) / valid_total
            metrics["avg_wait"] = metrics["wait_sum"] / valid_total
            metrics["stuck_rate"] = metrics["stuck_count_sum"] / valid_total
            metrics["long_stuck_rate"] = metrics["long_stuck_count_sum"] / valid_total
            metrics["blocked_fw_rate"] = metrics["blocked_fw_count"] / max(1, metrics["wanted_fw_count"])

            chunk_path = os.path.join(MODEL_DIR, f"trajectory_{self.pid}_{self.chunk_idx}.pt")

            torch.save({
                "obs": obs_tensor,
                "actions": actions_tensor,
                "log_probs": logprobs_tensor,
                "rewards": sampled_rewards,
                "metrics": metrics,
                "semantics": {
                    "actor_action_0": "normal_priority",
                    "actor_action_1": "priority_boost",
                    "rule_layer": "GO/STOP safety authority",
                },
            }, chunk_path)

            self.chunk_idx += 1
            self.buffer_obs.clear()
            self.buffer_actions.clear()
            self.buffer_logprobs.clear()
            self.buffer_rewards.clear()
            self.metric_acc = self._empty_metrics()

        except Exception as e:
            print(f"⚠️ 保存数据碎片发生异常: {e}", file=sys.stderr)
            traceback.print_exc(file=sys.stderr)
