"""
pyMAPFPlanner.py — 全局序列规划器 (Heatmap Cooperative A*)
"""
import MAPF
import heapq
import numpy as np
import sys

DELTA = {0: 1, 1: None, 2: -1, 3: None} 

class pyMAPFPlanner:
    def __init__(self):
        self.env = None

    def initialize(self, preprocess_time_limit: int):
        self.cols = self.env.cols
        self.rows = self.env.rows
        DELTA[1] = self.cols
        DELTA[3] = -self.cols
        
        num_agents = self.env.num_of_agents
        env_map = self.env.map
        
        self.adj = [[] for _ in range(self.rows * self.cols)]
        for r in range(self.rows):
            for c in range(self.cols):
                loc = r * self.cols + c
                if env_map[loc] == 1: continue 
                if c < self.cols - 1 and env_map[loc + 1] == 0: self.adj[loc].append(loc + 1)
                if c > 0 and env_map[loc - 1] == 0: self.adj[loc].append(loc - 1)
                if r < self.rows - 1 and env_map[loc + self.cols] == 0: self.adj[loc].append(loc + self.cols)
                if r > 0 and env_map[loc - self.cols] == 0: self.adj[loc].append(loc - self.cols)
                    
        total_cells = self.rows * self.cols
        self.g_score = np.full(total_cells, 2147483647, dtype=np.int32)
        self.came_from = np.full(total_cells, -1, dtype=np.int32)
        self.visited_token = np.zeros(total_cells, dtype=np.int32)
        self.current_token = 0
        
        self.agent_goals = np.full(num_agents, -1, dtype=np.int32)
        self.heatmap = np.zeros(total_cells, dtype=np.int32)

    def a_star(self, start, goal):
        self.current_token += 1
        token = self.current_token
        open_set = []
        heapq.heappush(open_set, (0, start))
        
        self.visited_token[start] = token
        self.g_score[start] = 0
        gr, gc = divmod(goal, self.cols)
        
        while open_set:
            f, curr = heapq.heappop(open_set)
            if curr == goal:
                path = []
                while curr != start:
                    path.append(curr)
                    curr = self.came_from[curr]
                path.reverse()
                return path
                
            curr_g = self.g_score[curr]
            for nxt in self.adj[curr]:
                cost = 10 + self.heatmap[nxt] * 50 
                tentative_g = curr_g + cost
                
                if self.visited_token[nxt] != token:
                    self.visited_token[nxt] = token
                    self.g_score[nxt] = 2147483647
                    
                if tentative_g < self.g_score[nxt]:
                    self.came_from[nxt] = curr
                    self.g_score[nxt] = tentative_g
                    nr, nc = divmod(nxt, self.cols)
                    h = (abs(nr - gr) + abs(nc - gc)) * 10
                    heapq.heappush(open_set, (tentative_g + h, nxt))
        return [] 

    def plan(self, time_limit: int) -> list:
        actions = []
        num_agents = self.env.num_of_agents
        
        for i in range(num_agents):
            goals = self.env.goal_locations[i]
            state = self.env.curr_states[i]
            
            if not goals or state is None:
                actions.append([])
                continue

            current_goal = MAPF.pair_first(goals[0])

            if self.agent_goals[i] != current_goal:
                # 🌟 绝杀防护：如果就在终点，丢出 W，并强制 C++ 结算进入下一个任务
                if state.location == current_goal:
                    actions.append([MAPF.Action.W])
                    continue 
                    
                path = self.a_star(state.location, current_goal)
                
                # 🌟 绝杀防护：如果A*找不到路，丢出 W 但不覆盖 agent_goals，让它下次继续尝试！
                if not path:
                    actions.append([MAPF.Action.W])
                    continue
                    
                act_seq = []
                curr_o = state.orientation
                curr_l = state.location
                
                for nxt_l in path:
                    dr = (nxt_l // self.cols) - (curr_l // self.cols)
                    dc = (nxt_l % self.cols) - (curr_l % self.cols)
                    
                    if dc == 1: desired_ori = 0
                    elif dr == 1: desired_ori = 1
                    elif dc == -1: desired_ori = 2
                    elif dr == -1: desired_ori = 3
                    else: desired_ori = curr_o 
                    
                    diff = (desired_ori - curr_o) % 4
                    if diff == 1: act_seq.append(MAPF.Action.CR)
                    elif diff == 2: 
                        act_seq.append(MAPF.Action.CR)
                        act_seq.append(MAPF.Action.CR)
                    elif diff == 3: act_seq.append(MAPF.Action.CCR)
                    
                    act_seq.append(MAPF.Action.FW)
                    curr_o = desired_ori
                    curr_l = nxt_l
                    self.heatmap[nxt_l] += 1 
                    
                actions.append(act_seq)
                self.agent_goals[i] = current_goal
            else:
                actions.append([])

        self.heatmap = (self.heatmap * 0.95).astype(np.int32)
        return actions