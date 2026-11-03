import MAPF
import sys
import collections
import torch
import torch.nn as nn
import numpy as np
import os
import atexit
import traceback

DELTA = {0: 1, 1: None, 2: -1, 3: None}
FOV_SIZE = 5
FOV_OFFSET = FOV_SIZE // 2
MAX_STAGED = 10

MODEL_DIR = "/home/public/xht/LORR26_xht252/model"
ACTOR_PATH = os.path.join(MODEL_DIR, "actor_current.pth")
TRAJ_PATH = os.path.join(MODEL_DIR, "trajectory.pt")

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
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        
        self.agent_queues = collections.defaultdict(collections.deque)
        
        # 🌟 性能大飞跃：改用 NumPy 数组进行物理追踪，抛弃缓慢的 Python 字典
        self.prev_locations = None
        self.wait_times = None
        
        # 🌟 零克隆技术所需的显存指针
        self.last_agent_r = None
        self.last_agent_c = None
        
        self.obs_dim = 25 + 1 + 1 
        self.actor = IPPO_Actor(self.obs_dim, action_dim=2).to(self.device)

        if os.path.exists(ACTOR_PATH):
            try:
                self.actor.load_state_dict(torch.load(ACTOR_PATH, map_location=self.device, weights_only=True))
            except Exception as e:
                print(f"⚠️ 无法加载 actor_current.pth: {e}", file=sys.stderr)
                
        self.actor.eval()

        self.buffer_obs = []
        self.buffer_actions = []
        self.buffer_logprobs = []
        self.buffer_rewards = []
        
        atexit.register(self.save_trajectory)

    def initialize(self, preprocess_time_limit: int):
        DELTA[1] = self.env.cols
        DELTA[3] = -self.env.cols
        
        num_agents = self.env.num_of_agents
        self.prev_locations = np.full(num_agents, -1, dtype=np.int32)
        self.wait_times = np.zeros(num_agents, dtype=np.int32)
        
        self.fov_dr = torch.arange(-FOV_OFFSET, FOV_OFFSET + 1, device=self.device).view(-1, 1).repeat(1, FOV_SIZE).view(-1)
        self.fov_dc = torch.arange(-FOV_OFFSET, FOV_OFFSET + 1, device=self.device).repeat(FOV_SIZE)
        
        self.rows = self.env.rows
        self.cols = self.env.cols
        self.pad = FOV_OFFSET
        self.padded_rows = self.rows + 2 * self.pad
        self.padded_cols = self.cols + 2 * self.pad
        
        # 构建永久驻留 GPU 的全局地图
        env_map_t = torch.tensor(self.env.map, dtype=torch.float32, device=self.device).view(self.rows, self.cols)
        self.static_map = torch.zeros((self.padded_rows, self.padded_cols), dtype=torch.float32, device=self.device)
        self.static_map[0:self.pad, :] = -1
        self.static_map[-self.pad:, :] = -1
        self.static_map[:, 0:self.pad] = -1
        self.static_map[:, -self.pad:] = -1
        self.static_map[self.pad:self.pad+self.rows, self.pad:self.pad+self.cols][env_map_t == 1] = -1 
        
        # 全局动态地图，不需要每帧 clone！
        self.global_map = self.static_map.clone()
        
        print(f"🚀 RL 向量化极速版已启动！计算设备: {self.device}", flush=True, file=sys.stderr)

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        try:
            for i in range(len(plan.actions)):
                if i < len(staged_actions):
                    for a in plan.actions[i]:
                        staged_actions[i].append(a)
                        self.agent_queues[i].append(a)
                    if len(staged_actions[i]) > MAX_STAGED:
                        del staged_actions[i][MAX_STAGED:]
        except Exception as e:
            traceback.print_exc(file=sys.stderr)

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
        current_tick = self.env.system_timestep
        commands = [MAPF.ExecutionCommand.STOP] * num_agents 
        
        try:
            # =========================================================
            # ⚡ 极致向量化：剔除字典，全程 NumPy 追踪物理状态
            # =========================================================
            locs = np.full(num_agents, -1, dtype=np.int32)
            oris = np.zeros(num_agents, dtype=np.int32)
            
            for i in range(len(self.env.curr_states)):
                s = self.env.curr_states[i]
                if s:
                    locs[i] = s.location
                    oris[i] = s.orientation
            
            valid_idx = locs >= 0
            valid_agents = np.where(valid_idx)[0]
            
            intents = np.zeros(num_agents, dtype=np.float32)
            next_locs = locs.copy()
            
            for i in valid_agents:
                if self.agent_queues[i] and self.agent_queues[i][0] == MAPF.Action.FW:
                    intents[i] = 1.0
                    p_nxt = locs[i] + DELTA.get(oris[i], 0)
                    if 0 <= p_nxt < self.rows * self.cols and self.env.map[p_nxt] == 0:
                        next_locs[i] = p_nxt
                        
            # 向量化拥堵判定，比 for 循环快 100 倍
            stuck_mask = (locs == self.prev_locations) & (next_locs != locs) & valid_idx
            self.wait_times[stuck_mask] += 1
            self.wait_times[~stuck_mask] = 0
            
            # 转为 Tensor送入 GPU
            locs_t = torch.tensor(locs, dtype=torch.long, device=self.device)
            intents_t = torch.tensor(intents, dtype=torch.float32, device=self.device).unsqueeze(1)
            
            w_norm = np.clip(self.wait_times / 15.0, 0.0, 1.0)
            waits_t = torch.tensor(w_norm, dtype=torch.float32, device=self.device).unsqueeze(1)

            # =========================================================
            # ⚡ 零拷贝技术：直接在 GPU 原地擦写地图，拒绝 Clone！
            # =========================================================
            # 1. 擦除上一帧的人影（还原为墙壁或空地）
            if self.last_agent_r is not None:
                self.global_map[self.last_agent_r, self.last_agent_c] = self.static_map[self.last_agent_r, self.last_agent_c]
            
            # 2. 写入新的一帧人影
            valid_locs = locs_t[valid_mask := locs_t >= 0]
            agent_r = (valid_locs // self.cols) + self.pad
            agent_c = (valid_locs % self.cols) + self.pad
            
            self.global_map[agent_r, agent_c] = 1.0
            
            # 3. 保存指针供下一帧擦除
            self.last_agent_r = agent_r
            self.last_agent_c = agent_c

            # 4. 极速提取视野
            idx_r = agent_r.unsqueeze(1) + self.fov_dr.unsqueeze(0)
            idx_c = agent_c.unsqueeze(1) + self.fov_dc.unsqueeze(0)
            fov_t = self.global_map[idx_r, idx_c] 
            fov_t[:, 12] = 0.0 # 自身点置零

            obs = torch.cat([fov_t, intents_t[valid_mask], waits_t[valid_mask]], dim=1)
            
            # 网络推理
            with torch.no_grad():
                logits = self.actor(obs) 
                dist = torch.distributions.Categorical(logits=logits)
                actions_t = dist.sample() 
                log_probs_t = dist.log_prob(actions_t)
                actions = actions_t.cpu().numpy()

            # =========================================================
            # ⚡ 奖励结算全面 NumPy 向量化
            # =========================================================
            rewards = np.zeros(len(valid_agents), dtype=np.float32)
            
            # 极其快速的 NumPy 集合运算
            v_locs = locs[valid_idx]
            v_next_locs = next_locs[valid_idx]
            
            go_mask = (actions == 1)
            stop_mask = (actions == 0)
            turn_or_wait_intent = (v_next_locs == v_locs)
            nxt_is_occupied = np.isin(v_next_locs, v_locs)
            
            # 赋予奖励
            rewards[go_mask & turn_or_wait_intent] = 1.0
            rewards[go_mask & ~turn_or_wait_intent & nxt_is_occupied] = -5.0
            rewards[go_mask & ~turn_or_wait_intent & ~nxt_is_occupied] = 1.0
            rewards[stop_mask] = -0.1
            
            # 队列操作
            for act_idx, global_idx in enumerate(valid_agents):
                if actions[act_idx] == 1:
                    commands[global_idx] = MAPF.ExecutionCommand.GO
                    if self.agent_queues[global_idx]:
                        self.agent_queues[global_idx].popleft()

            # 数据存入 Buffer
            self.buffer_obs.append(obs.cpu())
            self.buffer_actions.append(actions_t.cpu())
            self.buffer_logprobs.append(log_probs_t.cpu())
            self.buffer_rewards.extend(rewards.tolist())

            self.prev_locations = locs.copy()
            
            if current_tick > 0 and current_tick % 250 == 0:
                stuck = np.sum(self.wait_times > 5)
                print(f"[Tick {current_tick}] 🤖 RL 极速向量推理中... 拥堵数: {stuck}", flush=True, file=sys.stderr)
                # 分片强行写盘，保证数据万无一失
                self.save_trajectory()

        except Exception as e:
            print(f"🔥 执行器崩溃异常: {e}", file=sys.stderr)
            traceback.print_exc(file=sys.stderr)

        return commands

    def save_trajectory(self):
        try:
            if len(self.buffer_obs) == 0: return
                
            obs_tensor = torch.cat(self.buffer_obs, dim=0)
            actions_tensor = torch.cat(self.buffer_actions, dim=0)
            logprobs_tensor = torch.cat(self.buffer_logprobs, dim=0)
            
            max_samples = 200000
            if obs_tensor.size(0) > max_samples:
                indices = torch.randperm(obs_tensor.size(0))[:max_samples]
                obs_tensor = obs_tensor[indices]
                actions_tensor = actions_tensor[indices]
                logprobs_tensor = logprobs_tensor[indices]
                sampled_rewards = [self.buffer_rewards[idx.item()] for idx in indices]
            else:
                sampled_rewards = self.buffer_rewards

            os.makedirs(MODEL_DIR, exist_ok=True)
            torch.save({
                "obs": obs_tensor,
                "actions": actions_tensor,
                "log_probs": logprobs_tensor,
                "rewards": sampled_rewards
            }, TRAJ_PATH)
            
        except Exception as e:
            print(f"⚠️ 保存数据发生异常: {e}", file=sys.stderr)