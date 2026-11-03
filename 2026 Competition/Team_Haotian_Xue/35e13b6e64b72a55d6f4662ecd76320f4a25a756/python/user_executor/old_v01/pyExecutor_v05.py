import MAPF
import sys

MAX_STAGED = 10
DELTA = {0: 1, 1: None, 2: -1, 3: None}

class pyExecutor:
    def __init__(self):
        self.env = None
        self.prev_locations = {}
        # 🌟 V5 核心新增：追踪朝向，防止打断转弯动作
        self.prev_oris = {} 
        self.wait_times = {}

    def initialize(self, preprocess_time_limit: int):
        DELTA[1] = self.env.cols
        DELTA[3] = -self.env.cols
        print("✅ Heuristic Breathing Executor V5 (完美转弯兼容版) 已启动！", flush=True, file=sys.stderr)

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        # 绝对遵循官方规范：只往 C++ 的 staged_actions 里追加
        for i in range(len(plan.actions)):
            for a in plan.actions[i]:
                staged_actions[i].append(a)
            if len(staged_actions[i]) > MAX_STAGED:
                del staged_actions[i][MAX_STAGED:]

        predicted = []
        cols, rows, env_map = self.env.cols, self.env.rows, self.env.map
        for i in range(self.env.num_of_agents):
            loc = self.env.curr_states[i].location
            ori = self.env.curr_states[i].orientation
            for a in staged_actions[i]:
                if a == MAPF.Action.FW:
                    nxt = loc + DELTA[ori]
                    nr, nc = divmod(nxt, cols)
                    if 0 <= nr < rows and 0 <= nc < cols and env_map[nxt] == 0:
                        loc = nxt
                elif a == MAPF.Action.CR:
                    ori = (ori + 1) % 4
                elif a == MAPF.Action.CCR:
                    ori = (ori + 3) % 4
            predicted.append(MAPF.State(loc, -1, ori))
        return predicted

    def next_command(self, exec_time_limit: int) -> list:
        commands = []
        current_tick = self.env.system_timestep
        current_locations = {}
        current_oris = {} # 记录当前帧的朝向

        stuck_count = 0

        for i in range(self.env.num_of_agents):
            if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
                commands.append(MAPF.ExecutionCommand.STOP)
                continue

            state = self.env.curr_states[i]
            loc = state.location
            ori = state.orientation # 提取朝向
            
            current_locations[i] = loc
            current_oris[i] = ori

            # ==========================================================
            # 1. 物理停滞侦测 (Carrier Sense)
            # ==========================================================
            prev_loc = self.prev_locations.get(i, -1)
            prev_ori = self.prev_oris.get(i, -1)
            
            # 🌟 V5 修复：只有 位置没变 且 朝向没变，才算真被堵住了！
            if loc == prev_loc and ori == prev_ori:
                self.wait_times[i] = self.wait_times.get(i, 0) + 1
            else:
                # 只要位置挪了，或者原地转弯了，怒气值立刻清零，绝不打断！
                self.wait_times[i] = 0

            cmd = MAPF.ExecutionCommand.GO

            # ==========================================================
            # 2. 拥塞退避与微扰动 (Collision Detection & Backoff)
            # ==========================================================
            if self.wait_times[i] > 2:
                stuck_count += 1
                
                phase = (current_tick // 3)
                hash_val = (i + loc + phase) % 3
                
                if hash_val != 0:
                    cmd = MAPF.ExecutionCommand.STOP

            commands.append(cmd)

        # 刷新物理帧记录
        self.prev_locations = current_locations
        self.prev_oris = current_oris
        
        if current_tick % 100 == 0:
            print(f"[Tick {current_tick}] 🚦 呼吸调度中 | 拥堵人数: {stuck_count}", flush=True, file=sys.stderr)

        return commands
# test code