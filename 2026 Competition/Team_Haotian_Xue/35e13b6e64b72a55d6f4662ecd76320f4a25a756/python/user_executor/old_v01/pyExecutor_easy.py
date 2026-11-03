import MAPF
import sys

MAX_STAGED = 10
DELTA = {0: 1, 1: None, 2: -1, 3: None}

class pyExecutor:
    def __init__(self):
        self.env = None
        # 状态追踪器
        self.prev_locations = {}
        self.wait_times = {}

    def initialize(self, preprocess_time_limit: int):
        DELTA[1] = self.env.cols
        DELTA[3] = -self.env.cols
        print("✅ Rule-Based Executor (智能交替红绿灯) 已启动！", flush=True, file=sys.stderr)

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        # 保留官方要求的规划解析逻辑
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
        current_locations = {}
        
        # 获取当前时间步
        current_tick = self.env.system_timestep

        for i in range(self.env.num_of_agents):
            if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
                commands.append(0) # 异常状态默认 STOP
                continue

            state = self.env.curr_states[i]
            loc = state.location
            current_locations[i] = loc

            # --------------------------------------------------
            # 1. 拥堵与死锁检测
            # --------------------------------------------------
            prev_loc = self.prev_locations.get(i, -1)
            if loc == prev_loc:
                # 如果位置没变，增加等待时间
                self.wait_times[i] = self.wait_times.get(i, 0) + 1
            else:
                # 一旦移动，等待时间清零
                self.wait_times[i] = 0

            # --------------------------------------------------
            # 2. 二分类决策逻辑 (GO=1, STOP=0)
            # --------------------------------------------------
            cmd = 1 # 默认决策：冲！(GO)

            # 如果一个机器人卡在原地超过 3 个 Tick，说明它大概率遇到了冲突
            if self.wait_times[i] > 3:
                # 启用时间片轮转：利用 agent_id 的奇偶性 和 宏观时间片的奇偶性
                # 每 5 个 Tick 切换一次“红绿灯”路权
                time_slice = (current_tick // 5) % 2
                agent_parity = i % 2
                
                # 如果你的奇偶性与当前时间片不符，你必须主动 STOP 让行！
                if agent_parity != time_slice:
                    cmd = 0 

            commands.append(cmd)

        # 刷新状态缓存
        self.prev_locations = current_locations
        
        if current_tick % 100 == 0:
            stuck_count = sum(1 for w in self.wait_times.values() if w > 3)
            print(f"[Tick {current_tick}] 交通指挥中... 当前死锁解除干预人数: {stuck_count}", flush=True, file=sys.stderr)

        return commands