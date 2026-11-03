"""
pyMAPFPlanner.py — 极速绕路轮询规划器 (Heatmap A* + 完美启发式)
"""
import MAPF
import heapq
import numpy as np
import sys
import time

DELTA = {0: 1, 1: None, 2: -1, 3: None} 

class pyMAPFPlanner:
    def __init__(self):
        self.env = None
        self.last_planned_agent = 0 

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
        
        self.last_locs = np.full(num_agents, -1, dtype=np.int32)
        self.stuck_ticks = np.zeros(num_agents, dtype=np.int32)
        self.last_planned_agent = 0

    def a_star(self, start, goal, occupied_cells):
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
                cost = 10 
                if self.heatmap[nxt] > 0:
                    cost += 2 
                if nxt in occupied_cells and nxt != goal:
                    cost += 20 
                    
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
        start_time = time.time()
        # 🌟 极限安全预算：严格控制在 120 毫秒以内释放锁，决不让 C++ 判断超时！
        max_budget = 0.12 

        num_agents = self.env.num_of_agents
        actions = [[] for _ in range(num_agents)]
        
        occupied = set()
        for i in range(num_agents):
            if self.env.curr_states[i]:
                loc = self.env.curr_states[i].location
                occupied.add(loc)
                if loc == self.last_locs[i]:
                    self.stuck_ticks[i] += 1
                else:
                    self.stuck_ticks[i] = 0
                self.last_locs[i] = loc

        agents_checked = 0
        curr_i = self.last_planned_agent
        
        while agents_checked < num_agents:
            if time.time() - start_time > max_budget:
                break 
                
            i = curr_i
            goals = self.env.goal_locations[i]
            state = self.env.curr_states[i]
            
            if goals and state is not None:
                current_goal = MAPF.pair_first(goals[0])
                needs_replan = False
                
                if self.agent_goals[i] != current_goal:
                    needs_replan = True
                elif self.stuck_ticks[i] > 10: # 🌟 遇到堵车 10 帧极速响应重规划！
                    needs_replan = True
                    self.stuck_ticks[i] = 0
                    
                if needs_replan:
                    if state.location == current_goal:
                        actions[i] = [MAPF.Action.W]
                        self.agent_goals[i] = current_goal
                    else:
                        path = self.a_star(state.location, current_goal, occupied)
                        if not path:
                            actions[i] = [MAPF.Action.W]
                        else:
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
                                
                            actions[i] = act_seq
                            self.agent_goals[i] = current_goal
                            
            agents_checked += 1
            curr_i = (curr_i + 1) % num_agents

        self.last_planned_agent = curr_i 
        self.heatmap = (self.heatmap * 0.95).astype(np.int32)
        
        return actions