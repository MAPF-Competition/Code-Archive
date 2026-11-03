import MAPF
import random
import torch
import torch.nn as nn
import torch.optim as optim
from torch.distributions import Categorical
import numpy as np
import os
import sys

# ==========================================
# 1. 网络结构定义 (真实 MAPPO: CTDE + Masking)
# ==========================================
class MAPPO_Networks(nn.Module):
    def __init__(self, obs_dim, global_state_dim, action_dim=2):
        super(MAPPO_Networks, self).__init__()
        # Actor: 保持局部视野 (Decentralized Execution)
        self.actor = nn.Sequential(
            nn.Linear(obs_dim, 128), nn.Tanh(),
            nn.Linear(128, 128), nn.Tanh(),
            nn.Linear(128, action_dim)
        )
        # Critic: 上帝视角，输入全局状态 (Centralized Training)
        self.critic = nn.Sequential(
            nn.Linear(global_state_dim, 256), nn.Tanh(),
            nn.Linear(256, 128), nn.Tanh(),
            nn.Linear(128, 1)
        )

    def get_action_and_value(self, obs, global_state, action_mask, action=None):
        logits = self.actor(obs)
        
        # 🌟 核心升级 2：动作掩码 (Action Masking)
        # 将被物理规则判定为非法的动作 logit 设为 -1e8，使其概率逼近于 0
        logits = logits.masked_fill(~action_mask, -1e8)
        
        probs = Categorical(logits=logits)
        if action is None:
            action = probs.sample()
            
        action_logprob = probs.log_prob(action)
        entropy = probs.entropy()
        
        # Critic 评估全局状态
        value = self.critic(global_state) 
        return action, action_logprob, entropy, value

# ==========================================
# 2. 轨迹缓存区 (Rollout Buffer)
# ==========================================
class PPOBuffer:
    def __init__(self):
        # 🌟 新增 states (全局状态) 和 masks (动作掩码)
        self.obs, self.states, self.masks, self.actions = [], [], [], []
        self.logprobs, self.rewards, self.values, self.dones = [], [], [], []

    def clear(self):
        self.obs.clear(); self.states.clear(); self.masks.clear(); self.actions.clear()
        self.logprobs.clear(); self.rewards.clear(); self.values.clear(); self.dones.clear()

# ==========================================
# 3. 核心执行器 (ATC 油门刹车控制器)
# ==========================================
MAX_STAGED = 10
DELTA = {0: 1, 1: None, 2: -1, 3: None}

class pyExecutor:
    def __init__(self):
        self.env = None
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        
        self.gamma, self.gae_lambda = 0.99, 0.95
        self.clip_coef, self.ent_coef, self.vf_coef = 0.2, 0.01, 0.5
        self.update_epochs, self.learning_rate = 4, 3e-4
        
        self.buffer = PPOBuffer()
        self.model_path = "/home/public/xht/LORR26_xht252/model/mappo_weights.pth"
        
        self.prev_locations = {} 
        self.prev_freeagents = set() 

    def initialize(self, preprocess_time_limit: int):
        DELTA[1] = self.env.cols
        DELTA[3] = -self.env.cols
        
        self.obs_dim = 5  
        # 🌟 核心升级 1：构建 N-Invariant 的全局特征维度 (自身5维 + 平均5维 + 最大5维 = 15维)
        self.global_state_dim = self.obs_dim * 3 
        
        self.mappo = MAPPO_Networks(self.obs_dim, self.global_state_dim).to(self.device)
        self.optimizer = optim.Adam(self.mappo.parameters(), lr=self.learning_rate, eps=1e-5)
        
        if os.path.exists(self.model_path):
            self.mappo.load_state_dict(torch.load(self.model_path, map_location=self.device, weights_only=True))
            print(f"✅ Loaded MAPPO weights from {self.model_path}", flush=True, file=sys.stderr)

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        # [保留基线预测逻辑，不变]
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

    def _get_cpp_val(self, obj):
        if isinstance(obj, (int, float, bool)): return float(obj)
        for attr_name in ['inDelay', 'value', 'count', 'time', 'delay', 'duration', 'counter']:
            if hasattr(obj, attr_name):
                attr = getattr(obj, attr_name)
                return float(attr() if callable(attr) else attr)
        try: return float(obj)
        except: return 0.0
    
    def _extract_features(self):
        cols, rows, env_map = self.env.cols, self.env.rows, self.env.map
        local_obs_list = []
        action_masks_list = [] # 🌟 动作掩码列表
        current_locations = {}
        
        for i in range(self.env.num_of_agents):
            try:
                if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
                    local_obs_list.append([0.0] * self.obs_dim)
                    action_masks_list.append([True, False]) # 异常状态：只能 STOP，不能 GO
                    current_locations[i] = -1
                    continue

                state = self.env.curr_states[i]
                loc, ori = state.location, state.orientation
                r, c = divmod(loc, cols)
                current_locations[i] = loc 
                
                # ----------------------------------------------------
                # 🌟 生成 Action Mask (判断前方是否为墙壁/边界)
                # ----------------------------------------------------
                can_go = False
                nxt = loc + DELTA[ori]
                if 0 <= nxt < rows * cols and env_map[nxt] == 0:
                    # 严防左右穿越边界 (East/West bound check)
                    if ori == 0 and c == cols - 1: pass 
                    elif ori == 2 and c == 0: pass
                    else: can_go = True
                
                # 索引0=STOP(永远合法), 索引1=GO(条件合法)
                action_masks_list.append([True, can_go])

                # 提取基础特征
                delay_val = self._get_cpp_val(state.delay)
                counter_val = self._get_cpp_val(state.counter)
                obs_i = [r/rows, c/cols, ori/4.0, 1.0 if delay_val>0 else 0.0, counter_val/3.0]
                local_obs_list.append(obs_i)
                
            except Exception as e:
                local_obs_list.append([0.0] * self.obs_dim)
                action_masks_list.append([True, False])
                current_locations[i] = -1
                
        local_obs_tensor = torch.tensor(local_obs_list, dtype=torch.float32, device=self.device)
        action_masks_tensor = torch.tensor(action_masks_list, dtype=torch.bool, device=self.device)
        
        # ----------------------------------------------------
        # 🌟 CTDE: 构建排列不变的全局上下文向量 (Global Pooling)
        # ----------------------------------------------------
        # 1. 均值池化 (反映全局平均拥堵/故障率)
        mean_pool = local_obs_tensor.mean(dim=0, keepdim=True) 
        # 2. 最大池化 (反映极端情况，比如是否有人在严重 Delay)
        max_pool, _ = local_obs_tensor.max(dim=0, keepdim=True) 
        
        # 拼接成全局 Context [1, 10]，然后扩展给每个 Agent [N, 10]
        global_ctx = torch.cat([mean_pool, max_pool], dim=-1).repeat(self.env.num_of_agents, 1)
        
        # 最终的 global_states 为 [自身局部5维 + 全局10维] = 15维
        global_states = torch.cat([local_obs_tensor, global_ctx], dim=-1)

        return local_obs_tensor, global_states, action_masks_tensor, current_locations

    def _compute_rewards(self, current_locations):
        """完全保留上一版本的反死锁/防印钞逻辑"""
        rewards = torch.zeros(self.env.num_of_agents, dtype=torch.float32, device=self.device)
        last_actions = self.buffer.actions[-1].cpu().numpy() if len(self.buffer.actions) > 0 else None
        curr_freeagents = set(self.env.new_freeagents) if hasattr(self.env, 'new_freeagents') else set()
        
        for i in range(self.env.num_of_agents):
            if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
                continue
                
            r = -0.01 
            
            delay_val = self._get_cpp_val(self.env.curr_states[i].delay)
            if delay_val > 0:
                r -= 0.05 

            curr_loc = current_locations.get(i, -1)
            prev_loc = self.prev_locations.get(i, curr_loc)

            if last_actions is not None and curr_loc != -1 and prev_loc != -1:
                last_act = last_actions[i]
                if last_act == 1:
                    if curr_loc == prev_loc: r -= 0.1 
                    else: r += 0.1 
                elif last_act == 0:
                    if curr_loc == prev_loc: r += 0.0 

            if i in curr_freeagents and i not in self.prev_freeagents:
                r += 10.0
                
            rewards[i] = r
            
        self.prev_locations = current_locations 
        self.prev_freeagents = curr_freeagents 
        return rewards
    
    def next_command(self, exec_time_limit: int) -> list:
        # 🌟 接收全新的全局状态和掩码
        local_obs, global_states, action_masks, current_locations = self._extract_features()
        
        if len(self.buffer.actions) > len(self.buffer.rewards):
            self.buffer.rewards.append(self._compute_rewards(current_locations))
            self.buffer.dones.append(torch.zeros(self.env.num_of_agents, device=self.device))

        if len(self.buffer.rewards) >= 500:
            with torch.no_grad():
                # Bootstrap 阶段也需传入全局状态和掩码
                _, _, _, next_value = self.mappo.get_action_and_value(local_obs, global_states, action_masks)
                next_val_flat = next_value.flatten()
            self.update_ppo(next_val_flat)

        with torch.no_grad():
            action, logprob, _, value = self.mappo.get_action_and_value(local_obs, global_states, action_masks)
            
        self.buffer.obs.append(local_obs)
        self.buffer.states.append(global_states)  # 🌟 存入 Buffer
        self.buffer.masks.append(action_masks)    # 🌟 存入 Buffer
        self.buffer.actions.append(action)
        self.buffer.logprobs.append(logprob)
        self.buffer.values.append(value.flatten())
        
        if self.env.system_timestep % 100 == 0:
            print(f"[Tick {self.env.system_timestep}] 正在收集数据... Buffer: {len(self.buffer.rewards)}/500", flush=True, file=sys.stderr)
            
        commands = [1 if action[i] == 1 else 0 for i in range(self.env.num_of_agents)]
        return commands

    def update_ppo(self, next_value):
        print(f"🔥 Training True-MAPPO | Buffer Size: {len(self.buffer.obs)}" , flush=True , file=sys.stderr)
        
        b_obs = torch.stack(self.buffer.obs)
        b_states = torch.stack(self.buffer.states) # 🌟 提取全局状态
        b_masks = torch.stack(self.buffer.masks)   # 🌟 提取动作掩码
        b_actions = torch.stack(self.buffer.actions)
        b_logprobs = torch.stack(self.buffer.logprobs)
        b_rewards = torch.stack(self.buffer.rewards)
        b_values = torch.stack(self.buffer.values)
        b_dones = torch.stack(self.buffer.dones)
        
        T, N = b_rewards.shape
        b_advantages = torch.zeros_like(b_rewards).to(self.device)
        lastgaelam = 0
        for t in reversed(range(T)):
            if t == T - 1:
                nextnonterminal = 0.0
                nextvalues = next_value
            else:
                nextnonterminal = 1.0 - b_dones[t + 1]
                nextvalues = b_values[t + 1]
            
            delta = b_rewards[t] + self.gamma * nextvalues * nextnonterminal - b_values[t]
            b_advantages[t] = lastgaelam = delta + self.gamma * self.gae_lambda * nextnonterminal * lastgaelam
            
        b_returns = b_advantages + b_values
        
        flat_obs = b_obs.view(-1, self.obs_dim)
        flat_states = b_states.view(-1, self.global_state_dim) # 🌟
        flat_masks = b_masks.view(-1, 2)                       # 🌟
        flat_actions = b_actions.view(-1)
        flat_logprobs = b_logprobs.view(-1)
        flat_advantages = b_advantages.view(-1)
        flat_returns = b_returns.view(-1)
        
        flat_advantages = (flat_advantages - flat_advantages.mean()) / (flat_advantages.std() + 1e-8)

        for epoch in range(self.update_epochs):
            # 🌟 前向传播时带上掩码和全局状态
            _, newlogprob, entropy, newvalue = self.mappo.get_action_and_value(flat_obs, flat_states, flat_masks, flat_actions)
            logratio = newlogprob - flat_logprobs
            ratio = logratio.exp()

            pg_loss1 = -flat_advantages * ratio
            pg_loss2 = -flat_advantages * torch.clamp(ratio, 1 - self.clip_coef, 1 + self.clip_coef)
            pg_loss = torch.max(pg_loss1, pg_loss2).mean()

            v_loss = 0.5 * ((newvalue.flatten() - flat_returns) ** 2).mean()
            entropy_loss = entropy.mean()
            loss = pg_loss - self.ent_coef * entropy_loss + self.vf_coef * v_loss

            self.optimizer.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(self.mappo.parameters(), 0.5) 
            self.optimizer.step()

        torch.save(self.mappo.state_dict(), self.model_path)
        self.buffer.clear()
        print(f"💾 Model saved! Reward Mean: {b_rewards.mean().item():.4f}, Loss: {loss.item():.4f}" , flush=True , file=sys.stderr)