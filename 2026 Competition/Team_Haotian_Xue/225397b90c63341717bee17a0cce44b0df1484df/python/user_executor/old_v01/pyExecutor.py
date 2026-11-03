"""
pyExecutor.py — 纯净版通讯执行器 (Safe Queue Executor)
"""
import MAPF

class pyExecutor:
    def __init__(self):
        self.env = None

    def initialize(self, preprocess_time_limit: int):
        pass

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        num_agents = self.env.num_of_agents
        
        for i in range(num_agents):
            # 🌟 核心防闪退：使用 pop() 从尾部逐个弹出，时间复杂度 O(1)，绝对安全
            while len(staged_actions[i]) > 0:
                staged_actions[i].pop()
                
            # 将 Planner 的新路线安全地压入 C++ 执行队列
            if i < len(plan.actions):
                for a in plan.actions[i]:
                    staged_actions[i].append(a)
                
        # 组装预测状态供下一次规划使用
        predicted = []
        for i in range(num_agents):
            state = self.env.curr_states[i]
            if state and state.location >= 0:
                predicted.append(MAPF.State(state.location, -1, state.orientation))
            else:
                predicted.append(MAPF.State(-1, -1, 0))
                
        return predicted

    def next_command(self, exec_time_limit: int) -> list:
        # 在纯算法框架下，C++ 底层原生引擎会自动处理避让和防撞
        # 执行器只需全员亮绿灯，让底层队列自然消耗即可
        return [MAPF.ExecutionCommand.GO] * self.env.num_of_agents