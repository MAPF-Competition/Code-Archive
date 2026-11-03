import MAPF
import sys

MAX_STAGED = 10
DELTA = {0: 1, 1: None, 2: -1, 3: None}

class pyExecutor:
    def __init__(self):
        self.env = None
        self.prev_locations = {}
        self.prev_oris = {} 
        self.wait_times = {}

    def initialize(self, preprocess_time_limit: int):
        DELTA[1] = self.env.cols
        DELTA[3] = -self.env.cols
        # print("✅ Ultra-Safe CPU Heuristic Executor V5.2 (防越界装甲版) 已启动！", flush=True, file=sys.stderr)

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        # 🛡️ 保护 1：防止 plan.actions 长度超出预期
        safe_plan_len = min(len(plan.actions), self.env.num_of_agents)
        for i in range(safe_plan_len):
            for a in plan.actions[i]:
                staged_actions[i].append(a)
            if len(staged_actions[i]) > MAX_STAGED:
                del staged_actions[i][MAX_STAGED:]

        predicted = []
        cols, rows, env_map = self.env.cols, self.env.rows, self.env.map
        
        # 🛡️ 保护 2：严格按照 num_of_agents 循环，绝不漏掉或多出元素
        for i in range(self.env.num_of_agents):
            # 🛡️ 保护 3：如果这个机器人不在视野里，给一个安全的虚拟状态
            if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
                predicted.append(MAPF.State(-1, -1, 0)) # 虚拟的安全坐标
                continue
                
            loc = self.env.curr_states[i].location
            ori = self.env.curr_states[i].orientation
            
            # 🛡️ 保护 4：确保拿到的物理坐标是合法的，再进行运算
            if 0 <= loc < rows * cols:
                for a in staged_actions[i]:
                    if a == MAPF.Action.FW:
                        nxt = loc + DELTA[ori]
                        # 确保下一步也是在地图内
                        if 0 <= nxt < rows * cols:
                            nr, nc = divmod(nxt, cols)
                            if env_map[nxt] == 0:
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
        current_oris = {}

        stuck_count = 0

        # 🛡️ 保护 5：必须保证返回的数组长度 100% 等于 self.env.num_of_agents
        for i in range(self.env.num_of_agents):
            # 如果机器人不存在，给它塞一个 STOP 填补数组空缺
            if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
                commands.append(MAPF.ExecutionCommand.STOP)
                continue

            state = self.env.curr_states[i]
            loc = state.location
            ori = state.orientation 
            
            current_locations[i] = loc
            current_oris[i] = ori

            prev_loc = self.prev_locations.get(i, -1)
            prev_ori = self.prev_oris.get(i, -1)
            
            if loc == prev_loc and ori == prev_ori:
                self.wait_times[i] = self.wait_times.get(i, 0) + 1
            else:
                self.wait_times[i] = 0

            cmd = MAPF.ExecutionCommand.GO

            if self.wait_times[i] > 2:
                stuck_count += 1
                phase = (current_tick // 3)
                hash_val = (i + loc + phase) % 3
                
                if hash_val != 0:
                    cmd = MAPF.ExecutionCommand.STOP

            commands.append(cmd)

        self.prev_locations = current_locations
        self.prev_oris = current_oris
        
        # if current_tick % 500 == 0:
        #     print(f"[Tick {current_tick}] Safety Dispatching | Active Locks: {stuck_count}", flush=True, file=sys.stderr)

        return commands