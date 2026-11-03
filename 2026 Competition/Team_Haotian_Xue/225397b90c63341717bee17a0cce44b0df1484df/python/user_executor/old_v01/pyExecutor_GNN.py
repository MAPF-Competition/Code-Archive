# # import MAPF
# # import sys
# # import torch
# # import torch.nn as nn
# # import torch.optim as optim
# # import numpy as np
# # from torch_geometric.nn import GATConv

# # MAX_STAGED = 10
# # DELTA = {0: 1, 1: None, 2: -1, 3: None}

# # class PI_GNN(nn.Module):
# #     def __init__(self, in_channels=3, hidden_channels=32):
# #         super(PI_GNN, self).__init__()
# #         self.gat1 = GATConv(in_channels, hidden_channels, heads=2, concat=True)
# #         self.gat2 = GATConv(hidden_channels * 2, hidden_channels, heads=1, concat=True)
# #         self.out = nn.Linear(hidden_channels, 1)

# #     def forward(self, x, edge_index):
# #         x = torch.relu(self.gat1(x, edge_index))
# #         x = torch.relu(self.gat2(x, edge_index))
# #         return torch.sigmoid(self.out(x).squeeze(-1))

# # class pyExecutor:
# #     def __init__(self):
# #         self.env = None
# #         self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
# #         self.prev_locations = {}
# #         self.prev_oris = {}
# #         self.wait_times = {}
# #         self.model = PI_GNN().to(self.device)
# #         self.optimizer = optim.Adam(self.model.parameters(), lr=0.01)
# #         self.lambda_collision = 10.0  

# #     def initialize(self, preprocess_time_limit: int):
# #         DELTA[1] = self.env.cols
# #         DELTA[3] = -self.env.cols
# #         print(f"🚀 PI-GNN V6.0 (终极路权调停版) 已启动！计算设备: {self.device}", flush=True, file=sys.stderr)

# #     def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
# #         # 🌟 修复一：正常维护队列，绝不胡乱清空
# #         for i in range(len(plan.actions)):
# #             if i < len(staged_actions):
# #                 for a in plan.actions[i]:
# #                     staged_actions[i].append(a)
# #                 if len(staged_actions[i]) > MAX_STAGED:
# #                     del staged_actions[i][MAX_STAGED:]

# #         # 🌟 修复二：必须精确前向模拟预测状态，给 C++ 规划器正确的视野
# #         predicted = []
# #         cols, rows, env_map = self.env.cols, self.env.rows, self.env.map
# #         for i in range(self.env.num_of_agents):
# #             if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
# #                 predicted.append(MAPF.State(-1, -1, 0))
# #                 continue
                
# #             loc = self.env.curr_states[i].location
# #             ori = self.env.curr_states[i].orientation
            
# #             if 0 <= loc < rows * cols:
# #                 if i < len(staged_actions):
# #                     for a in staged_actions[i]:
# #                         if a == MAPF.Action.FW:
# #                             nxt = loc + DELTA[ori]
# #                             if 0 <= nxt < rows * cols:
# #                                 nr, nc = divmod(nxt, cols)
# #                                 if env_map[nxt] == 0:
# #                                     loc = nxt
# #                         elif a == MAPF.Action.CR:
# #                             ori = (ori + 1) % 4
# #                         elif a == MAPF.Action.CCR:
# #                             ori = (ori + 3) % 4
# #             predicted.append(MAPF.State(loc, -1, ori))
# #         return predicted

# #     def _get_cpp_val(self, obj):
# #         if isinstance(obj, (int, float, bool)): return float(obj)
# #         for attr_name in ['inDelay', 'value', 'count', 'time', 'delay']:
# #             if hasattr(obj, attr_name):
# #                 attr = getattr(obj, attr_name)
# #                 return float(attr() if callable(attr) else attr)
# #         try: return float(obj)
# #         except: return 0.0

# #     def next_command(self, exec_time_limit: int) -> list:
# #         num_agents = self.env.num_of_agents
# #         cols, rows = self.env.cols, self.env.rows
# #         current_tick = self.env.system_timestep
        
# #         # 🌟 修复三：必须回归原生的 MAPF.ExecutionCommand 对象，杜绝 1 和 0 被 C++ 吞噬！
# #         # 默认赋予所有人 GO (绿灯通行)
# #         commands = [MAPF.ExecutionCommand.GO] * num_agents 
# #         actual_agent_count = len(self.env.curr_states)
        
# #         current_locs = {}
# #         current_oris = {}
# #         loc_to_agent = {}
        
# #         node_features = []
# #         weights = [] 
# #         active_agents = []

# #         # 获取状态
# #         for i in range(num_agents):
# #             if i >= actual_agent_count or self.env.curr_states[i] is None:
# #                 node_features.append([0.0, 1.0, 0.0])
# #                 weights.append(0.0)
# #                 continue
                
# #             state = self.env.curr_states[i]
# #             loc, ori = state.location, state.orientation
# #             delay = self._get_cpp_val(state.delay)
            
# #             current_locs[i] = loc
# #             current_oris[i] = ori
# #             loc_to_agent[loc] = i
# #             active_agents.append(i)

# #             prev_loc = self.prev_locations.get(i, -1)
# #             prev_ori = self.prev_oris.get(i, -1)
            
# #             # 如果位置没变、头也没转，说明被卡住了
# #             if loc == prev_loc and ori == prev_ori:
# #                 self.wait_times[i] = self.wait_times.get(i, 0) + 1
# #             else:
# #                 self.wait_times[i] = 0

# #             wait_feat = min(self.wait_times[i] / 20.0, 1.0)
# #             delay_feat = 1.0 if delay > 0 else 0.0
# #             id_feat = (i % 10) / 10.0 
            
# #             node_features.append([wait_feat, delay_feat, id_feat])
# #             w = (1.0 + wait_feat * 2.0) if delay == 0 else 0.0
# #             weights.append(w)

# #         # ---------------------------------------------------------
# #         # 🌟 核心进化：基于曼哈顿距离的拥堵调停图
# #         # ---------------------------------------------------------
# #         edges_src = []
# #         edges_dst = []
        
# #         # 只对发生拥堵的邻居进行连线建边
# #         for i in active_agents:
# #             if self.wait_times[i] > 2:
# #                 loc = current_locs[i]
# #                 # 检查上下左右相邻的格子
# #                 neighbors = [loc + 1, loc - 1, loc + cols, loc - cols]
# #                 for nxt in neighbors:
# #                     if 0 <= nxt < rows * cols:
# #                         j = loc_to_agent.get(nxt, -1)
# #                         # 如果邻居也卡住了，建立竞争边
# #                         if j != -1 and j != i and self.wait_times[j] > 2:
# #                             edges_src.append(i)
# #                             edges_dst.append(j)

# #         X = torch.tensor(node_features, dtype=torch.float32, device=self.device)
# #         W = torch.tensor(weights, dtype=torch.float32, device=self.device)
# #         if len(edges_src) > 0:
# #             edge_index = torch.tensor([edges_src, edges_dst], dtype=torch.long, device=self.device)
# #         else:
# #             edge_index = torch.empty((2, 0), dtype=torch.long, device=self.device)

# #         self.model.train()
# #         self.optimizer.zero_grad()
        
# #         probs = self.model(X, edge_index)
        
# #         loss_val_display = 0.0
# #         if len(edges_src) > 0:
# #             # 损失函数强迫网络学出“图着色”：相邻节点一高一低交替通行
# #             loss_throughput = -torch.sum(W * probs)
# #             row, col = edge_index
# #             loss_collision = torch.sum(probs[row] * probs[col])
# #             loss = loss_throughput + self.lambda_collision * loss_collision
# #             loss.backward()
# #             self.optimizer.step()
# #             loss_val_display = loss.item()

# #         self.model.eval()
# #         with torch.no_grad():
# #             final_probs = self.model(X, edge_index).cpu().numpy()
            
# #         noise = np.random.uniform(0, 0.05, num_agents)
# #         noisy_probs = final_probs + noise
        
# #         # 🌟 柔性裁决：只对竞争失败者强行踩刹车，其他所有人畅通无阻
# #         for i in active_agents:
# #             if self.wait_times[i] > 2:
# #                 # GNN 判定的低概率者让行，打破多米诺骨牌死锁
# #                 if noisy_probs[i] < 0.5:
# #                     commands[i] = MAPF.ExecutionCommand.STOP
                
# #         self.prev_locations = current_locs
# #         self.prev_oris = current_oris

# #         if current_tick % 100 == 0:
# #             stuck = sum(1 for w in self.wait_times.values() if w > 5)
# #             print(f"[Tick {current_tick}] 🧠 Loss: {loss_val_display:.2f} | 拥堵边: {len(edges_src)//2} | 拥堵人数: {stuck}", flush=True, file=sys.stderr)

# #         return commands

# import MAPF
# import sys
# import collections  # 🌟 补上这极其致命的一行！
# import torch
# import torch.nn as nn
# import torch.optim as optim
# import numpy as np
# from torch_geometric.nn import GATConv

# class PI_GNN(nn.Module):
#     def __init__(self, in_channels=3, hidden_channels=32):
#         super(PI_GNN, self).__init__()
#         self.gat1 = GATConv(in_channels, hidden_channels, heads=2, concat=True)
#         self.gat2 = GATConv(hidden_channels * 2, hidden_channels, heads=1, concat=True)
#         self.out = nn.Linear(hidden_channels, 1)

#     def forward(self, x, edge_index):
#         x = torch.relu(self.gat1(x, edge_index))
#         x = torch.relu(self.gat2(x, edge_index))
#         return torch.sigmoid(self.out(x).squeeze(-1))

# class pyExecutor:
#     def __init__(self):
#         self.env = None
#         self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
#         self.prev_locations = {}
#         self.prev_oris = {}
#         self.wait_times = {}
#         self.model = PI_GNN().to(self.device)
#         self.optimizer = optim.Adam(self.model.parameters(), lr=0.01)
#         self.lambda_collision = 20.0  

#     def initialize(self, preprocess_time_limit: int):
#         print(f"🚀 PI-GNN V7.1 (已修复依赖项) 已启动！计算设备: {self.device}", flush=True, file=sys.stderr)

#     def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
#         # 绝对不碰队列长度，原封不动地交接给 C++！
#         for i in range(len(plan.actions)):
#             if i < len(staged_actions):
#                 for a in plan.actions[i]:
#                     staged_actions[i].append(a)

#         predicted = []
#         for i in range(self.env.num_of_agents):
#             if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
#                 predicted.append(MAPF.State(-1, -1, 0))
#             else:
#                 loc = self.env.curr_states[i].location
#                 ori = self.env.curr_states[i].orientation
#                 predicted.append(MAPF.State(loc, -1, ori))
#         return predicted

#     def _get_cpp_val(self, obj):
#         if isinstance(obj, (int, float, bool)): return float(obj)
#         for attr_name in ['inDelay', 'value', 'count', 'time', 'delay']:
#             if hasattr(obj, attr_name):
#                 attr = getattr(obj, attr_name)
#                 return float(attr() if callable(attr) else attr)
#         try: return float(obj)
#         except: return 0.0

#     def next_command(self, exec_time_limit: int) -> list:
#         num_agents = self.env.num_of_agents
#         cols, rows = self.env.cols, self.env.rows
#         current_tick = self.env.system_timestep
        
#         commands = [MAPF.ExecutionCommand.GO] * num_agents 
#         actual_agent_count = len(self.env.curr_states)
        
#         current_locs = {}
#         current_oris = {}
#         loc_to_agent = {}
        
#         node_features = []
#         weights = [] 
#         active_agents = []

#         # 第一步：精准追踪物理状态
#         for i in range(num_agents):
#             if i >= actual_agent_count or self.env.curr_states[i] is None:
#                 node_features.append([0.0, 1.0, 0.0])
#                 weights.append(0.0)
#                 continue
                
#             state = self.env.curr_states[i]
#             loc, ori = state.location, state.orientation
#             delay = self._get_cpp_val(state.delay)
            
#             current_locs[i] = loc
#             current_oris[i] = ori
#             loc_to_agent[loc] = i
#             active_agents.append(i)

#             prev_loc = self.prev_locations.get(i, -1)
#             prev_ori = self.prev_oris.get(i, -1)
            
#             if loc == prev_loc and ori == prev_ori:
#                 self.wait_times[i] = self.wait_times.get(i, 0) + 1
#             else:
#                 self.wait_times[i] = 0

#             wait_feat = min(self.wait_times[i] / 15.0, 1.0)
#             delay_feat = 1.0 if delay > 0 else 0.0
#             id_feat = (i % 10) / 10.0 
            
#             node_features.append([wait_feat, delay_feat, id_feat])
            
#             # W 权重：等得越久越愤怒，最高 6.0 权重
#             w = (1.0 + wait_feat * 5.0) if delay == 0 else 0.0
#             weights.append(w)

#         # 第二步：真实物理空间建图 (O(N) 极速曼哈顿图)
#         edges_src = []
#         edges_dst = []
#         neighbors_map = collections.defaultdict(list)
        
#         for i in active_agents:
#             loc = current_locs[i]
#             r, c = divmod(loc, cols)
            
#             # 暴力检查上下左右四个物理格子
#             for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
#                 nr, nc = r + dr, c + dc
#                 if 0 <= nr < rows and 0 <= nc < cols:
#                     neighbor_loc = nr * cols + nc
#                     if neighbor_loc in loc_to_agent:
#                         j = loc_to_agent[neighbor_loc]
#                         if i != j:
#                             edges_src.append(i)
#                             edges_dst.append(j)
#                             neighbors_map[i].append(j)

#         X = torch.tensor(node_features, dtype=torch.float32, device=self.device)
#         W = torch.tensor(weights, dtype=torch.float32, device=self.device)
#         if len(edges_src) > 0:
#             edge_index = torch.tensor([edges_src, edges_dst], dtype=torch.long, device=self.device)
#         else:
#             edge_index = torch.empty((2, 0), dtype=torch.long, device=self.device)

#         # 第三步：GNN 对抗博弈计算
#         self.model.train()
#         self.optimizer.zero_grad()
        
#         probs = self.model(X, edge_index)
#         loss_val_display = 0.0
        
#         if len(edges_src) > 0:
#             loss_throughput = -torch.sum(W * probs)
#             row, col = edge_index
#             loss_collision = torch.sum(probs[row] * probs[col])
            
#             loss = loss_throughput + self.lambda_collision * loss_collision
#             loss.backward()
#             self.optimizer.step()
#             loss_val_display = loss.item()

#         self.model.eval()
#         with torch.no_grad():
#             final_probs = self.model(X, edge_index).cpu().numpy()
            
#         noise = np.random.uniform(0, 0.05, num_agents)
#         noisy_probs = final_probs + noise
        
#         # 第四步：红绿灯微操 (仅在堵车区介入)
#         for i in active_agents:
#             # 判定我是否身处“拥堵灾区” (我自己卡了，或者我周围邻居卡了)
#             in_jam = self.wait_times[i] > 1
#             if not in_jam:
#                 for j in neighbors_map[i]:
#                     if self.wait_times[j] > 1:
#                         in_jam = True
#                         break
                        
#             # 如果在堵车区，严格服从 GNN 调遣；不在堵车区，油门踩到底 (GO)
#             if in_jam:
#                 if noisy_probs[i] < 0.5:
#                     commands[i] = MAPF.ExecutionCommand.STOP
                
#         self.prev_locations = current_locs
#         self.prev_oris = current_oris

#         if current_tick % 500 == 0:
#             stuck = sum(1 for w in self.wait_times.values() if w > 5)
#             print(f"[Tick {current_tick}] 🧠 Loss: {loss_val_display:.2f} | 贴身肉搏边: {len(edges_src)//2} | 拥堵人数: {stuck}", flush=True, file=sys.stderr)

#         return commands

import MAPF
import sys
import collections
import torch
import torch.nn as nn
import torch.optim as optim
import numpy as np
from torch_geometric.nn import GATConv

MAX_STAGED = 10
DELTA = {0: 1, 1: None, 2: -1, 3: None}

class PI_GNN(nn.Module):
    def __init__(self, in_channels=3, hidden_channels=32):
        super(PI_GNN, self).__init__()
        self.gat1 = GATConv(in_channels, hidden_channels, heads=2, concat=True)
        self.gat2 = GATConv(hidden_channels * 2, hidden_channels, heads=1, concat=True)
        self.out = nn.Linear(hidden_channels, 1)

    def forward(self, x, edge_index):
        x = torch.relu(self.gat1(x, edge_index))
        x = torch.relu(self.gat2(x, edge_index))
        return torch.sigmoid(self.out(x).squeeze(-1))

class pyExecutor:
    def __init__(self):
        self.env = None
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.prev_locations = {}
        self.prev_oris = {}
        self.wait_times = {}
        self.model = PI_GNN().to(self.device)
        self.optimizer = optim.Adam(self.model.parameters(), lr=0.01)
        self.lambda_collision = 20.0  

    def initialize(self, preprocess_time_limit: int):
        DELTA[1] = self.env.cols
        DELTA[3] = -self.env.cols
        print(f"🚀 PI-GNN V9.1 (完美修补版) 已启动！计算设备: {self.device}", flush=True, file=sys.stderr)

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        # 敬畏底层：绝对不删队列前缀！只截断超出的部分
        for i in range(len(plan.actions)):
            if i < len(staged_actions):
                for a in plan.actions[i]:
                    staged_actions[i].append(a)
                if len(staged_actions[i]) > MAX_STAGED:
                    del staged_actions[i][MAX_STAGED:]

        predicted = []
        cols, rows, env_map = self.env.cols, self.env.rows, self.env.map
        for i in range(self.env.num_of_agents):
            if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
                predicted.append(MAPF.State(-1, -1, 0))
                continue
                
            loc = self.env.curr_states[i].location
            ori = self.env.curr_states[i].orientation
            
            if 0 <= loc < rows * cols:
                if i < len(staged_actions):
                    for a in staged_actions[i]:
                        if a == MAPF.Action.FW:
                            nxt = loc + DELTA[ori]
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

    def _get_cpp_val(self, obj):
        if isinstance(obj, (int, float, bool)): return float(obj)
        for attr_name in ['inDelay', 'value', 'count', 'time', 'delay']:
            if hasattr(obj, attr_name):
                attr = getattr(obj, attr_name)
                return float(attr() if callable(attr) else attr)
        try: return float(obj)
        except: return 0.0

    def next_command(self, exec_time_limit: int) -> list:
        num_agents = self.env.num_of_agents
        cols, rows, env_map = self.env.cols, self.env.rows, self.env.map
        current_tick = self.env.system_timestep
        
        commands = [MAPF.ExecutionCommand.STOP] * num_agents 
        actual_agent_count = len(self.env.curr_states)
        
        current_locs = {}
        current_oris = {}
        next_locs = {}
        loc_to_agent = {}
        
        node_features = []
        weights = [] 
        active_agents = []

        # 第一步：特征构建与预测意图
        for i in range(num_agents):
            if i >= actual_agent_count or self.env.curr_states[i] is None:
                node_features.append([0.0, 1.0, 0.0])
                weights.append(0.0)
                continue
                
            state = self.env.curr_states[i]
            loc, ori = state.location, state.orientation
            delay = self._get_cpp_val(state.delay)
            
            current_locs[i] = loc
            current_oris[i] = ori
            loc_to_agent[loc] = i
            active_agents.append(i)

            prev_loc = self.prev_locations.get(i, -1)
            prev_ori = self.prev_oris.get(i, -1)
            if loc == prev_loc and ori == prev_ori:
                self.wait_times[i] = self.wait_times.get(i, 0) + 1
            else:
                self.wait_times[i] = 0

            nxt = loc
            potential_nxt = loc + DELTA[ori]
            if 0 <= potential_nxt < rows * cols and env_map[potential_nxt] == 0:
                c = loc % cols
                if not (ori == 0 and c == cols - 1) and not (ori == 2 and c == 0):
                    nxt = potential_nxt
            next_locs[i] = nxt
            
            wait_feat = min(self.wait_times[i] / 15.0, 1.0)
            delay_feat = 1.0 if delay > 0 else 0.0
            id_feat = (i % 10) / 10.0 
            
            node_features.append([wait_feat, delay_feat, id_feat])
            w = (1.0 + wait_feat * 5.0) if delay == 0 else 0.0
            weights.append(w)

        # 第二步：构建绝对真实的冲突图
        edges_src = []
        edges_dst = []
        target_dict = collections.defaultdict(list)
        
        for i in active_agents:
            target_dict[next_locs[i]].append(i)
            
        # 1. 抢占同一格冲突
        for loc_val, agents in target_dict.items():
            if len(agents) > 1:
                for a1 in agents:
                    for a2 in agents:
                        if a1 != a2:
                            edges_src.append(a1)
                            edges_dst.append(a2)
                            
        # 2. 追尾及面对面冲突
        for i in active_agents:
            nxt = next_locs[i]
            if nxt != current_locs[i]:
                j = loc_to_agent.get(nxt, -1)
                if j != -1 and j != i:
                    # 🌟 修复史诗级笔误：正确的双向建图！
                    edges_src.extend([i, j])
                    edges_dst.extend([j, i])

        X = torch.tensor(node_features, dtype=torch.float32, device=self.device)
        W = torch.tensor(weights, dtype=torch.float32, device=self.device)
        
        if len(edges_src) > 0:
            edge_index = torch.tensor([edges_src, edges_dst], dtype=torch.long, device=self.device)
        else:
            edge_index = torch.empty((2, 0), dtype=torch.long, device=self.device)

        # 第三步：GNN 路权概率推演
        self.model.train()
        self.optimizer.zero_grad()
        probs = self.model(X, edge_index)
        loss_val_display = 0.0
        
        if len(edges_src) > 0:
            loss_throughput = -torch.sum(W * probs)
            row, col = edge_index
            loss_collision = torch.sum(probs[row] * probs[col])
            loss = loss_throughput + self.lambda_collision * loss_collision
            loss.backward()
            self.optimizer.step()
            loss_val_display = loss.item()

        self.model.eval()
        with torch.no_grad():
            final_probs = self.model(X, edge_index).cpu().numpy()
            
        noise = np.random.uniform(0, 0.05, num_agents)
        noisy_probs = final_probs + noise
        sorted_agents = sorted(active_agents, key=lambda x: noisy_probs[x], reverse=True)
        
        # 第四步：递归图论仲裁引擎 (彻底消灭死锁环与撞墙)
        status = {i: 'UNRESOLVED' for i in active_agents}
        claimed_targets = {} 

        def resolve(agent_id):
            if status[agent_id] != 'UNRESOLVED':
                return status[agent_id]
            
            status[agent_id] = 'RESOLVING' 
            nxt = next_locs[agent_id]
            curr = current_locs[agent_id]
            
            if nxt == curr:
                status[agent_id] = 'GO'
                return 'GO'
                
            if nxt in claimed_targets and claimed_targets[nxt] != agent_id:
                status[agent_id] = 'STOP'
                return 'STOP'
                
            j = loc_to_agent.get(nxt, -1)
            if j != -1 and j != agent_id:
                if next_locs[j] == curr:
                    status[agent_id] = 'STOP'
                    return 'STOP'
                
                if next_locs[j] == current_locs[j]:
                    status[agent_id] = 'STOP'
                    return 'STOP'
                    
                j_status = resolve(j)
                if j_status == 'STOP':
                    status[agent_id] = 'STOP' 
                    return 'STOP'
                elif j_status == 'RESOLVING':
                    status[agent_id] = 'STOP' 
                    return 'STOP'
                    
            claimed_targets[nxt] = agent_id
            status[agent_id] = 'GO'
            return 'GO'
            
        for i in sorted_agents:
            if status[i] == 'UNRESOLVED':
                resolve(i)
                
        for i in active_agents:
            if status[i] == 'GO':
                commands[i] = MAPF.ExecutionCommand.GO
            else:
                commands[i] = MAPF.ExecutionCommand.STOP

        self.prev_locations = current_locs
        self.prev_oris = current_oris

        if current_tick % 500 == 0:
            stuck = sum(1 for w in self.wait_times.values() if w > 5)
            print(f"[Tick {current_tick}] 🧠 Loss: {loss_val_display:.2f} | 冲突边: {len(edges_src)//2} | 拥堵人数: {stuck}", flush=True, file=sys.stderr)

        return commands