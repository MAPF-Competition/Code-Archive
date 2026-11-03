"""
pyTaskScheduler.py — Task Scheduler with optional DAgger-trained policy.

Modes (controlled by env var LORR_SCHED):
  greedy  (default) : assign tasks to free agents in id order (lowest task first)
  policy            : score each (agent, task) pair with trained PolicyNet
                      falls back to greedy if model not found or encode fails

Policy model path: LORR_POLICY_NET env var (default: data/policy_net.npy)
Lambda weight:     LORR_LAMBDA       env var (default: 1.0)
"""
import os
import sys
import MAPF

# ── module path for lrr_sched ──────────────────────────────────────────────────
_REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if os.path.join(_REPO) not in sys.path:
    sys.path.insert(0, _REPO)

_MODE       = os.environ.get("LORR_SCHED",      "greedy").lower()
_MODEL_PATH = os.environ.get("LORR_POLICY_NET", os.path.join(_REPO, "..", "data", "policy_net.npy"))
_LAMBDA     = float(os.environ.get("LORR_LAMBDA", "1.0"))
_TOPK       = int(os.environ.get("LORR_TOPK",    "0"))   # 0 = consider all tasks


class pyTaskScheduler:
    def __init__(self):
        self.env         = None
        self.free_agents: set[int] = set()
        self.free_tasks:  set[int] = set()
        self._net        = None
        self._enc        = None
        self._t          = 0
        self._initialized = False

    # ── lifecycle ──────────────────────────────────────────────────────────────
    def initialize(self, preprocess_time_limit: int):
        if _MODE == "policy":
            self._try_load_model()

    def _try_load_model(self):
        try:
            from lrr_sched.policy_net   import PolicyNet
            from lrr_sched.state_encoder import StateEncoder
            model_path = os.path.abspath(_MODEL_PATH)
            if os.path.exists(model_path) or os.path.exists(model_path + ".npy"):
                self._net = PolicyNet.load(model_path)
                print(f"[pyTaskScheduler] Policy loaded: {model_path}", flush=True)
            else:
                print(f"[pyTaskScheduler] Policy model not found at {model_path}, "
                      "will initialize randomly", flush=True)
                from lrr_sched.policy_net import PolicyNet
                self._net = PolicyNet()
        except Exception as e:
            print(f"[pyTaskScheduler] WARNING: policy load failed ({e}), using greedy", flush=True)
            self._net = None

    def _ensure_encoder(self):
        if self._enc is None and self.env is not None:
            try:
                from lrr_sched.state_encoder import StateEncoder
                self._enc = StateEncoder(self.env)
                self._enc.initialize()
            except Exception:
                self._enc = None

    # ── main plan call ─────────────────────────────────────────────────────────
    def plan(self, time_limit: int) -> list:
        tf = os.environ.get("LORR_TIME")
        if tf:
            import time
            _t0 = time.perf_counter()
            r = self._plan_impl(time_limit)
            dt = (time.perf_counter() - _t0) * 1000
            try:
                with open(tf, "a") as _f:
                    _f.write(f"{dt:.4f}\n")
            except Exception:
                pass
            return r
        return self._plan_impl(time_limit)

    def _plan_impl(self, time_limit: int) -> list:
        self._t += 1
        self.free_agents.update(self.env.new_freeagents)
        self.free_tasks.update(self.env.new_tasks)

        # Note new tasks to encoder
        if self._enc is not None:
            try:
                self._enc.note_new_tasks(list(self.env.new_tasks), self._t)
            except Exception:
                pass

        schedule = list(self.env.curr_task_schedule)

        if not self.free_agents or not self.free_tasks:
            return schedule

        if _MODE == "policy" and self._net is not None:
            return self._plan_policy(schedule)
        else:
            return self._plan_greedy(schedule)

    # ── greedy mode ───────────────────────────────────────────────────────────
    def _plan_greedy(self, schedule: list) -> list:
        agents = sorted(self.free_agents)
        tasks  = sorted(self.free_tasks)
        assigned_a = []
        assigned_t = []
        for aid in agents:
            if not tasks:
                break
            tid = tasks.pop(0)
            schedule[aid] = tid
            assigned_a.append(aid)
            assigned_t.append(tid)
        for a in assigned_a:
            self.free_agents.discard(a)
        for t in assigned_t:
            self.free_tasks.discard(t)
        return schedule

    # ── policy mode ───────────────────────────────────────────────────────────
    def _plan_policy(self, schedule: list) -> list:
        self._ensure_encoder()

        free_agents = sorted(self.free_agents)
        # Use free_tasks set; convert to list for indexing
        free_tasks  = sorted(self.free_tasks)

        # Optional: limit task candidates to TOPK closest to save time
        if _TOPK > 0 and len(free_tasks) > _TOPK:
            free_tasks = free_tasks[:_TOPK]

        assigned_a: list[int] = []
        assigned_t: list[int] = []

        try:
            if self._enc is None:
                raise RuntimeError("encoder not ready")

            feat = self._enc.encode_pairs(free_agents, free_tasks, self._t)
            # feat: (na, nk, PAIR_FEAT)
            na, nk, _ = feat.shape

            # Get policy scores for all pairs (lower = better, used as cost)
            flat_feat = feat.reshape(na * nk, -1)
            scores    = self._net.score(flat_feat).reshape(na, nk)

            if os.environ.get("LORR_POLICY_GLOBAL"):
                # GLOBAL assignment: minimize total policy cost via Hungarian, matching
                # the teacher's global (min-sum LNS) structure instead of per-agent greedy.
                from lrr_sched.hungarian import linear_sum_assignment
                for ai, ki in linear_sum_assignment(scores.tolist()):
                    aid = free_agents[ai]; tid = free_tasks[ki]
                    schedule[aid] = tid
                    assigned_a.append(aid); assigned_t.append(tid)
            else:
                # Greedy assignment: for each agent, pick lowest-score available task
                available = list(range(nk))
                for ai in range(na):
                    if not available:
                        break
                    best_ki = min(available, key=lambda ki: scores[ai, ki])
                    tid     = free_tasks[best_ki]
                    aid     = free_agents[ai]
                    schedule[aid] = tid
                    assigned_a.append(aid)
                    assigned_t.append(tid)
                    available.remove(best_ki)

        except Exception as e:
            # Fallback: greedy
            print(f"[pyTaskScheduler] policy scoring failed ({e}), greedy fallback", flush=True)
            agents = sorted(self.free_agents)
            tasks  = sorted(self.free_tasks)
            for aid in agents:
                if not tasks:
                    break
                tid = tasks.pop(0)
                schedule[aid] = tid
                assigned_a.append(aid)
                assigned_t.append(tid)

        for a in assigned_a:
            self.free_agents.discard(a)
        for t in assigned_t:
            self.free_tasks.discard(t)
        return schedule
