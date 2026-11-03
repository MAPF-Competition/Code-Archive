import MAPF
import sys
import collections
import torch
import torch.nn as nn
import numpy as np
import os

DELTA = {0: 1, 1: None, 2: -1, 3: None}
FOV_SIZE = 5
FOV_OFFSET = FOV_SIZE // 2

# 指向您刚刚训练出来的最高分模型
MODEL_DIR = "/home/public/xht/LORR26_xht252/model"
BEST_ACTOR_PATH = os.path.join(MODEL_DIR, "best_actor.pth")

class IPPO_Actor(nn.Module):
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
        self.device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
        
        self.agent_queues = collections.defaultdict(collections.deque)
        self.wait_times = None
        
        # 物理进度追踪器
        self.phy_last_locs = None
        self.phy_last_oris = None
        self.last_agent_r = None
        self.last_agent_c = None
        
        self.obs_dim = 25 + 1 + 1 
        self.actor = IPPO_Actor(self.obs_dim, action_dim=2).to(self.device)

        # 🔄 加载历史最优权重 (纯净推理模式)
        if os.path.exists(BEST_ACTOR_PATH):
            try:
                self.actor.load_state_dict(torch.load(BEST_ACTOR_PATH, map_location=self.device, weights_only=True))
                print(f"🏆 成功加载至尊评测模型: {BEST_ACTOR_PATH}", flush=True, file=sys.stderr)
            except Exception as e:
                print(f"⚠️ 权重加载失败: {e}", file=sys.stderr)
        else:
            print(f"⚠️ 未找到 {BEST_ACTOR_PATH}，将使用随机权重运行！", file=sys.stderr)
                
        self.actor.eval()

    def initialize(self, preprocess_time_limit: int):
        DELTA[1] = self.env.cols
        DELTA[3] = -self.env.cols
        num_agents = self.env.num_of_agents
        
        self.wait_times = np.zeros(num_agents, dtype=np.int32)
        self.phy_last_locs = np.full(num_agents, -1, dtype=np.int32)
        self.phy_last_oris = np.full(num_agents, -1, dtype=np.int32)
        
        self.fov_dr = torch.arange(-FOV_OFFSET, FOV_OFFSET + 1, device=self.device).view(-1, 1).repeat(1, FOV_SIZE).view(-1)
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
        self.static_map[self.pad:self.pad+self.rows, self.pad:self.pad+self.cols][env_map_t == 1] = -1 
        self.global_map = self.static_map.clone()
        
        print(f"🚀 RL 终极评测版 (Argmax 贪心推理) 已启动！", flush=True, file=sys.stderr)

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        for i in range(len(plan.actions)):
            if len(plan.actions[i]) > 0: 
                while len(staged_actions[i]) > 0:
                    staged_actions[i].pop(0) 
                self.agent_queues[i].clear() 
                
                for a in plan.actions[i]:
                    staged_actions[i].append(a)
                    self.agent_queues[i].append(a)
                    
        predicted = []
        for i in range(self.env.num_of_agents):
            if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
                predicted.append(MAPF.State(-1, -1, 0))
            else:
                state = self.env.curr_states[i]
                predicted.append(MAPF.State(state.location, -1, state.orientation))
        return predicted

    def next_command(self, exec_time_limit: int) -> list:
        num_agents = self.env.num_of_agents
        commands = [MAPF.ExecutionCommand.STOP] * num_agents 
        
        locs = np.full(num_agents, -1, dtype=np.int32)
        oris = np.zeros(num_agents, dtype=np.int32)
        
        for i in range(len(self.env.curr_states)):
            s = self.env.curr_states[i]
            if s:
                locs[i] = s.location
                oris[i] = s.orientation
        
        valid_idx = locs >= 0
        valid_agents = np.where(valid_idx)[0]
        
        # 1. 物理级队列同步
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
                    if curr_loc != self.phy_last_locs[i]: finished = True
                elif act in (MAPF.Action.CR, MAPF.Action.CCR):
                    if curr_ori != self.phy_last_oris[i]: finished = True
                elif act == MAPF.Action.W:
                    finished = True 
                    
                if finished:
                    self.agent_queues[i].popleft()
                    self.phy_last_locs[i] = curr_loc
                    self.phy_last_oris[i] = curr_ori
                else:
                    break 

        intents = np.zeros(num_agents, dtype=np.float32)
        next_locs = locs.copy()
        
        for i in valid_agents:
            if self.agent_queues[i] and self.agent_queues[i][0] == MAPF.Action.FW:
                intents[i] = 1.0
                p_nxt = locs[i] + DELTA.get(oris[i], 0)
                if 0 <= p_nxt < self.rows * self.cols and self.env.map[p_nxt] == 0:
                    next_locs[i] = p_nxt
                    
        stuck_mask = (locs == self.phy_last_locs) & (next_locs != locs) & valid_idx
        self.wait_times[stuck_mask] += 1
        self.wait_times[~stuck_mask] = 0
        
        locs_t = torch.tensor(locs, dtype=torch.long, device=self.device)
        intents_t = torch.tensor(intents, dtype=torch.float32, device=self.device).unsqueeze(1)
        w_norm = np.clip(self.wait_times / 15.0, 0.0, 1.0)
        waits_t = torch.tensor(w_norm, dtype=torch.float32, device=self.device).unsqueeze(1)

        if self.last_agent_r is not None:
            self.global_map[self.last_agent_r, self.last_agent_c] = self.static_map[self.last_agent_r, self.last_agent_c]
        
        valid_locs = locs_t[valid_locs_mask := locs_t >= 0]
        agent_r = (valid_locs // self.cols) + self.pad
        agent_c = (valid_locs % self.cols) + self.pad
        
        self.global_map[agent_r, agent_c] = 1.0
        self.last_agent_r, self.last_agent_c = agent_r, agent_c

        idx_r = agent_r.unsqueeze(1) + self.fov_dr.unsqueeze(0)
        idx_c = agent_c.unsqueeze(1) + self.fov_dc.unsqueeze(0)
        fov_t = self.global_map[idx_r, idx_c] 
        fov_t[:, 12] = 0.0 

        obs = torch.cat([fov_t, intents_t[valid_locs_mask], waits_t[valid_locs_mask]], dim=1)
        
        # 🌟 2. 纯粹贪心推理：抛弃 Categorical，直接 Argmax 获取绝对最大概率动作！
        with torch.no_grad():
            logits = self.actor(obs) 
            actions = torch.argmax(logits, dim=1).cpu().numpy()

        actions_full = np.zeros(num_agents, dtype=np.int32)
        actions_full[valid_agents] = actions

        # 3. 终极安全守护 (Kahn's 仲裁器)：确保测试 0 碰撞
        targets = np.where(actions_full == 1, next_locs, locs)
        staying = (actions_full == 0) | (next_locs == locs)
        targets[staying] = locs[staying]

        cell_bidders = collections.defaultdict(list)
        for i in valid_agents: cell_bidders[targets[i]].append(i)

        priorities = self.wait_times + np.random.uniform(0, 0.05, num_agents)
        for cell, contenders in cell_bidders.items():
            if len(contenders) > 1:
                contenders.sort(key=lambda x: priorities[x], reverse=True)
                for loser in contenders[1:]:
                    staying[loser] = True
                    targets[loser] = locs[loser]

        loc_to_agent = {locs[i]: i for i in valid_agents}
        wait_count = np.zeros(num_agents, dtype=np.int32)
        who_is_waiting_for_me = collections.defaultdict(list)

        for i in valid_agents:
            if staying[i]: wait_count[i] = 999999 
            else:
                tgt_agent = loc_to_agent.get(targets[i], -1)
                if tgt_agent != -1 and tgt_agent != i:
                    wait_count[i] = 1 
                    who_is_waiting_for_me[tgt_agent].append(i)
                else: wait_count[i] = 0 

        free_queue = collections.deque([i for i in valid_agents if wait_count[i] == 0])
        while free_queue:
            curr = free_queue.popleft()
            for waiter in who_is_waiting_for_me[curr]:
                wait_count[waiter] -= 1
                if wait_count[waiter] == 0: free_queue.append(waiter)
        
        # 4. 指令下发 (剔除了所有的奖励记录代码)
        for act_idx, global_idx in enumerate(valid_agents):
            rl_act = actions[act_idx]
            
            wanted_to_move = False
            if len(self.agent_queues[global_idx]) > 0 and self.agent_queues[global_idx][0] == MAPF.Action.FW:
                wanted_to_move = True
            
            if rl_act == 1:
                if wanted_to_move:
                    is_safe_to_go = (wait_count[global_idx] == 0) and not staying[global_idx]
                    if is_safe_to_go:
                        commands[global_idx] = MAPF.ExecutionCommand.GO
                    else:
                        commands[global_idx] = MAPF.ExecutionCommand.STOP
                else:
                    commands[global_idx] = MAPF.ExecutionCommand.GO
            else:
                commands[global_idx] = MAPF.ExecutionCommand.STOP

        return commands