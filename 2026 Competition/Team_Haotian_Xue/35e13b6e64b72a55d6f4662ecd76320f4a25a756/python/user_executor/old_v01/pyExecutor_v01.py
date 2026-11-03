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
# 1. 网络结构定义 (Actor-Critic)
# ==========================================
class MAPPO_Networks(nn.Module):
    def __init__(self, obs_dim, action_dim=2):
        super(MAPPO_Networks, self).__init__()
        # Actor: 负责输出动作
        self.actor = nn.Sequential(
            nn.Linear(obs_dim, 128),
            nn.Tanh(),
            nn.Linear(128, 128),
            nn.Tanh(),
            nn.Linear(128, action_dim)
        )
        # Critic: 现在它只评估当前局部状态的价值 (Value)，维度与 N 无关！
        self.critic = nn.Sequential(
            nn.Linear(obs_dim, 128),
            nn.Tanh(),
            nn.Linear(128, 128),
            nn.Tanh(),
            nn.Linear(128, 1)
        )

    def get_action_and_value(self, obs, action=None):
        logits = self.actor(obs)
        probs = Categorical(logits=logits)
        
        if action is None:
            action = probs.sample()
            
        action_logprob = probs.log_prob(action)
        entropy = probs.entropy()
        
        # Critic 现在直接吃局部的 obs，而不是拼接后的 global_state
        value = self.critic(obs) 
        
        return action, action_logprob, entropy, value

# ==========================================
# 2. 轨迹缓存区 (Rollout Buffer)
# ==========================================
class PPOBuffer:
    def __init__(self):
        self.obs = []
        self.states = []
        self.actions = []
        self.logprobs = []
        self.rewards = []
        self.values = []
        self.dones = []

    def clear(self):
        self.obs.clear()
        self.states.clear()
        self.actions.clear()
        self.logprobs.clear()
        self.rewards.clear()
        self.values.clear()
        self.dones.clear()

# ==========================================
# 3. 核心执行器 (集成环境交互与训练)
# ==========================================
MAX_STAGED = 10
DELTA = {0: 1, 1: None, 2: -1, 3: None}

class pyExecutor:
    def __init__(self):
        self.env = None
        # 自动调用 4090 GPU
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        
        # PPO 超参数
        self.gamma = 0.99
        self.gae_lambda = 0.95
        self.clip_coef = 0.2
        self.ent_coef = 0.01  # 鼓励探索
        self.vf_coef = 0.5
        self.update_epochs = 4
        self.learning_rate = 3e-4
        
        self.buffer = PPOBuffer()
        self.model_path = "/home/public/xht/LORR26_xht252/model/mappo_weights.pth"
        
        # 内部状态记录 (用于计算 Reward)
        self.prev_distances = {}

    def initialize(self, preprocess_time_limit: int):
        DELTA[1] = self.env.cols
        DELTA[3] = -self.env.cols
        
        # 维度计算
        self.obs_dim = 7  # r, c, ori, delay, counter, d_row, d_col
        self.global_state_dim = self.obs_dim * self.env.num_of_agents
        
        # 初始化网络和优化器
        self.mappo = MAPPO_Networks(self.obs_dim).to(self.device)
        self.optimizer = optim.Adam(self.mappo.parameters(), lr=self.learning_rate, eps=1e-5)
        
        # 加载历史权重（实现跨 Episode 连续训练）
        if os.path.exists(self.model_path):
            self.mappo.load_state_dict(torch.load(self.model_path, map_location=self.device,weights_only=True))
            print(f"✅ Loaded MAPPO weights from {self.model_path}", flush=True, file=sys.stderr)

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        # [官方基线逻辑：截断到 10 步并预测终点]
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
        """安全提取 C++ MAPF 对象的数值"""
        if isinstance(obj, (int, float, bool)):
            return float(obj)
        
        # 🌟 已经加入了根据 Debug 探测到的 'inDelay'
        for attr_name in ['inDelay', 'value', 'count', 'time', 'delay', 'duration', 'counter']:
            if hasattr(obj, attr_name):
                attr = getattr(obj, attr_name)
                val = attr() if callable(attr) else attr
                return float(val)
        
        try:
            return float(obj)
        except:
            return 0.0
    
    def _extract_features(self):
        cols, rows = self.env.cols, self.env.rows
        local_obs_list = []
        current_distances = {}
        
        for i in range(self.env.num_of_agents):
            try:
                # --- 防御性获取 state ---
                # 检查索引是否越界，以及 env.curr_states[i] 是否有效
                if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
                    local_obs_list.append([0.0] * 7)
                    current_distances[i] = 0.0
                    continue

                state = self.env.curr_states[i]
                r, c = divmod(state.location, cols)
                
                # --- 提取数值 ---
                delay_val = self._get_cpp_val(state.delay)
                counter_val = self._get_cpp_val(state.counter)
                
                obs_i = [r/rows, c/cols, state.orientation/4.0, 1.0 if delay_val>0 else 0.0, counter_val/3.0]
                
                # --- 目标距离提取 ---
                goals = self.env.goal_locations[i]
                if hasattr(goals, '__len__') and len(goals) > 0:
                    goal_loc = goals[0].first if hasattr(goals[0], 'first') else (goals[0][0] if hasattr(goals[0], '__len__') else goals[0])
                    gr, gc = divmod(int(goal_loc), cols)
                    obs_i.extend([(gr-r)/rows, (gc-c)/cols])
                    current_distances[i] = abs(gr-r) + abs(gc-c)
                else:
                    obs_i.extend([0.0, 0.0])
                    current_distances[i] = 0.0
                    
                local_obs_list.append(obs_i)
            except Exception as e:
                local_obs_list.append([0.0] * 7)
                current_distances[i] = 0.0
                
        return torch.tensor(local_obs_list, dtype=torch.float32, device=self.device), current_distances

    def _compute_rewards(self, current_distances):
        """MAPPO 密集奖励函数 (修复了无限白嫖 Bug 的版本)"""
        rewards = torch.zeros(self.env.num_of_agents, dtype=torch.float32, device=self.device)
        
        for i in range(self.env.num_of_agents):
            if i >= len(self.env.curr_states) or self.env.curr_states[i] is None:
                rewards[i] = 0.0
                continue
                
            r = -0.01  # 存活时间惩罚
            
            delay_val = self._get_cpp_val(self.env.curr_states[i].delay)
            if delay_val > 0:
                r -= 0.05 # 卡顿惩罚
                
            # 进度奖励与目标到达检测
            if i in self.prev_distances and self.prev_distances[i] > 0:
                # 距离缩短给正奖，距离拉长给负罚
                dist_diff = self.prev_distances[i] - current_distances[i]
                r += dist_diff * 0.1
                
                # 🌟 核心修复：纯 Python 逻辑判断到达终点
                # 只有当上一帧还有距离，这一帧距离清零时，才给唯一一次大奖
                if current_distances[i] == 0.0:
                    r += 10.0
                
            rewards[i] = r
            
        self.prev_distances = current_distances
        return rewards
    
    def next_command(self, exec_time_limit: int) -> list:
        local_obs, current_distances = self._extract_features()
        
        # 1. 补齐上一帧的 Reward
        if len(self.buffer.actions) > len(self.buffer.rewards):
            self.buffer.rewards.append(self._compute_rewards(current_distances))
            self.buffer.dones.append(torch.zeros(self.env.num_of_agents, device=self.device))

        # 2. 固定步长更新机制 (N-Step PPO)
        if len(self.buffer.rewards) >= 500:
            with torch.no_grad():
                # 仅在预测 next_value 时不需要梯度
                _, _, _, next_value = self.mappo.get_action_and_value(local_obs)
                next_val_flat = next_value.flatten()
                
            # 🌟 核心修复：必须在 no_grad 块之外调用 update_ppo ！！！
            self.update_ppo(next_val_flat)

        # 3. 采样当前帧的新动作
        with torch.no_grad():
            action, logprob, _, value = self.mappo.get_action_and_value(local_obs)
            
        # 4. 存入当前帧的状态
        self.buffer.obs.append(local_obs)
        self.buffer.actions.append(action)
        self.buffer.logprobs.append(logprob)
        self.buffer.values.append(value.flatten())
        
        if self.env.system_timestep % 100 == 0:
            print(f"[Tick {self.env.system_timestep}] 正在收集数据... Buffer: {len(self.buffer.rewards)}/500", flush=True, file=sys.stderr)
            
        # 5. 指令映射与下发
        commands = [MAPF.ExecutionCommand.GO if action[i] == 1 else MAPF.ExecutionCommand.STOP for i in range(self.env.num_of_agents)]
            
        return commands

    def update_ppo(self, next_value):
        print(f"🔥 Training MAPPO | Buffer Size: {len(self.buffer.obs)}" , flush=True , file=sys.stderr)
        
        # 将列表叠成 Tensor: shape [Time, Batch(Num_Agents), Dim]
        b_obs = torch.stack(self.buffer.obs)
        # b_states = torch.stack(self.buffer.states)
        b_actions = torch.stack(self.buffer.actions)
        b_logprobs = torch.stack(self.buffer.logprobs)
        b_rewards = torch.stack(self.buffer.rewards)
        b_values = torch.stack(self.buffer.values)
        b_dones = torch.stack(self.buffer.dones)
        
        # ----------------------------------------
        # 计算 GAE (Generalized Advantage Estimation)
        # ----------------------------------------
        T, N = b_rewards.shape
        b_advantages = torch.zeros_like(b_rewards).to(self.device)
        lastgaelam = 0
        for t in reversed(range(T)):
            if t == T - 1:
                nextnonterminal = 1.0 - 1.0 # 最后一帧必然结束
                nextvalues = next_value
            else:
                nextnonterminal = 1.0 - b_dones[t + 1]
                nextvalues = b_values[t + 1]
            
            delta = b_rewards[t] + self.gamma * nextvalues * nextnonterminal - b_values[t]
            b_advantages[t] = lastgaelam = delta + self.gamma * self.gae_lambda * nextnonterminal * lastgaelam
            
        b_returns = b_advantages + b_values
        
        # 展平 Tensor 用于网络训练 [Time * Num_Agents, ...]
        flat_obs = b_obs.view(-1, self.obs_dim)
        # flat_states = b_states.view(-1, self.global_state_dim)
        flat_actions = b_actions.view(-1)
        flat_logprobs = b_logprobs.view(-1)
        flat_advantages = b_advantages.view(-1)
        flat_returns = b_returns.view(-1)
        
        # 优势归一化 (极大地稳定训练)
        flat_advantages = (flat_advantages - flat_advantages.mean()) / (flat_advantages.std() + 1e-8)

        # ----------------------------------------
        # PPO 梯度更新
        # ----------------------------------------
        for epoch in range(self.update_epochs):
            _, newlogprob, entropy, newvalue = self.mappo.get_action_and_value(flat_obs, flat_actions)
            logratio = newlogprob - flat_logprobs
            ratio = logratio.exp()

            # Actor 截断损失 (Clipped Surrogate Loss)
            pg_loss1 = -flat_advantages * ratio
            pg_loss2 = -flat_advantages * torch.clamp(ratio, 1 - self.clip_coef, 1 + self.clip_coef)
            pg_loss = torch.max(pg_loss1, pg_loss2).mean()

            # Critic 价值损失 (MSE Loss)
            v_loss = 0.5 * ((newvalue.flatten() - flat_returns) ** 2).mean()

            # 熵奖励 (鼓励不要过早收敛为全0或全1)
            entropy_loss = entropy.mean()

            # 总损失
            loss = pg_loss - self.ent_coef * entropy_loss + self.vf_coef * v_loss

            self.optimizer.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(self.mappo.parameters(), 0.5) # 防止梯度爆炸
            self.optimizer.step()

        # 保存权重 & 清理 Buffer
        torch.save(self.mappo.state_dict(), self.model_path)
        self.buffer.clear()
        print(f"💾 Model saved! Reward Mean: {b_rewards.mean().item():.4f}, Loss: {loss.item():.4f}" , flush=True , file=sys.stderr)