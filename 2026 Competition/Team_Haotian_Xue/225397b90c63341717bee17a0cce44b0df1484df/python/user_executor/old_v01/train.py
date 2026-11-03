import os
import json
import subprocess
import torch
import torch.nn as nn
import torch.optim as optim
import numpy as np

# ==========================================================
# 1. 绝对路径配置 
# ==========================================================
ROOT_DIR = "/home/public/xht/LORR26_xht252"
MODEL_DIR = os.path.join(ROOT_DIR, "model")
ACTOR_PATH = os.path.join(MODEL_DIR, "actor_current.pth")
TRAJ_PATH = os.path.join(MODEL_DIR, "trajectory.pt")
LOG_PATH = os.path.join(ROOT_DIR, "output_train_log.json")
SH_PATH = os.path.join(ROOT_DIR, "python/user_executor/run_train.sh")

# 🌟 全量快照与纯净模型路径
BEST_CHECKPOINT_PATH = os.path.join(MODEL_DIR, "best_checkpoint.pth") # 用于断点续训
BEST_ACTOR_PATH = os.path.join(MODEL_DIR, "best_actor.pth")           # 用于最终比赛提交
STATS_PATH = os.path.join(MODEL_DIR, "best_stats.json")

os.makedirs(MODEL_DIR, exist_ok=True)

# ==========================================================
# 2. 网络结构与超参数
# ==========================================================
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

class IPPO_Critic(nn.Module):
    def __init__(self, obs_dim):
        super(IPPO_Critic, self).__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, 64), nn.ReLU(),
            nn.Linear(64, 64), nn.ReLU(),
            nn.Linear(64, 1) 
        )
    def forward(self, obs):
        return self.net(obs)

DEVICE = torch.device("cuda" if torch.cuda.is_available() else "cpu")
OBS_DIM = 27
MAX_EPISODES = 1
PPO_EPOCHS = 4
BATCH_SIZE = 4096
LR = 3e-4
CLIP_EPS = 0.2

def compute_advantages(rewards, values):
    returns = torch.tensor(rewards, dtype=torch.float32, device=DEVICE)
    advantages = returns - values.squeeze(-1)
    if advantages.numel() > 1:
        advantages = (advantages - advantages.mean()) / (advantages.std() + 1e-8)
    return returns, advantages

def train():
    actor = IPPO_Actor(OBS_DIM).to(DEVICE)
    critic = IPPO_Critic(OBS_DIM).to(DEVICE)
    optimizer_actor = optim.Adam(actor.parameters(), lr=LR)
    optimizer_critic = optim.Adam(critic.parameters(), lr=LR)
    
    best_avg_reward = -float('inf') 

    # =========================================================
    # 🌟 核心升级 1：脚本启动时加载全量 Checkpoint
    # =========================================================
    if os.path.exists(BEST_CHECKPOINT_PATH):
        try:
            # 必须设置 weights_only=False，因为包含了优化器状态字典
            checkpoint = torch.load(BEST_CHECKPOINT_PATH, map_location=DEVICE, weights_only=False)
            
            # 恢复两个网络的权重
            actor.load_state_dict(checkpoint["actor_state_dict"])
            critic.load_state_dict(checkpoint["critic_state_dict"])
            
            # 恢复两个优化器的动量和自适应学习率
            optimizer_actor.load_state_dict(checkpoint["optimizer_actor_state_dict"])
            optimizer_critic.load_state_dict(checkpoint["optimizer_critic_state_dict"])
            
            best_avg_reward = checkpoint.get("best_avg_reward", -float('inf'))
            print(f"✅ 成功加载全量历史检查点！完美的无缝断点续训开启，当前最高奖励：{best_avg_reward:.4f}")
        except Exception as e:
            print(f"⚠️ 恢复检查点失败，将重新从零开始训练: {e}")
    else:
        print("💡 未检测到历史检查点，初始化全新网络开始训练。")

    print(f"🚀 IPPO 极速管线已启动! 评价体系：【纯奖励驱动】。")

    for episode in range(1, MAX_EPISODES + 1):
        print("\n==========================================")
        print(f"🎬 Episode: {episode} / {MAX_EPISODES}")
        
        # 将当轮用于探索的 actor 权重发给 C++
        torch.save(actor.state_dict(), ACTOR_PATH)
        
        if os.path.exists(TRAJ_PATH): os.remove(TRAJ_PATH)
        if os.path.exists(LOG_PATH): os.remove(LOG_PATH)
        
        print("⏳ 正在唤醒 C++ 引擎采集数据...")
        subprocess.run(["bash", SH_PATH], check=False) 
        
        if not os.path.exists(TRAJ_PATH):
            print("⚠️ 警告：未生成 trajectory.pt。跳过更新。")
            continue
            
        throughput = 0
        try:
            with open(LOG_PATH, "r") as f:
                throughput = json.load(f).get("numTaskFinished", 0) 
        except: pass
        
        print(f"📊 本轮模拟吞吐量: {throughput} (仅作参考)")
        
        print("🧠 正在读取经验，进行 PPO 梯度更新...")
        try:
            trajectories = torch.load(TRAJ_PATH, weights_only=False)
            old_obs = trajectories["obs"].to(DEVICE)
            old_actions = trajectories["actions"].to(DEVICE)
            old_logprobs = trajectories["log_probs"].to(DEVICE)
            rewards = trajectories["rewards"] 
            
            dataset_size = old_obs.size(0)
            avg_reward = float(np.mean(rewards))
            max_reward = float(np.max(rewards))
            min_reward = float(np.min(rewards))
            
            print(f"   -------------------------------------")
            print(f"   ➤ 样本量: {dataset_size} | 平均奖励: {avg_reward:.4f} | 极值: {max_reward:.1f} / {min_reward:.1f}")
            print(f"   -------------------------------------")

            with torch.no_grad():
                values = critic(old_obs)
            returns, advantages = compute_advantages(rewards, values)
            
            indices = np.arange(dataset_size)
            for _ in range(PPO_EPOCHS):
                np.random.shuffle(indices)
                for start in range(0, dataset_size, BATCH_SIZE):
                    end = start + BATCH_SIZE
                    batch_idx = indices[start:end]
                    
                    b_obs = old_obs[batch_idx]
                    b_actions = old_actions[batch_idx]
                    b_old_logprobs = old_logprobs[batch_idx]
                    b_returns = returns[batch_idx]
                    b_advantages = advantages[batch_idx]
                    
                    logits = actor(b_obs)
                    dist = torch.distributions.Categorical(logits=logits)
                    new_logprobs = dist.log_prob(b_actions)
                    
                    ratio = torch.exp(new_logprobs - b_old_logprobs)
                    surr1 = ratio * b_advantages
                    surr2 = torch.clamp(ratio, 1.0 - CLIP_EPS, 1.0 + CLIP_EPS) * b_advantages
                    actor_loss = -torch.min(surr1, surr2).mean()
                    
                    new_values = critic(b_obs).squeeze(-1)
                    critic_loss = nn.MSELoss()(new_values, b_returns)
                    
                    optimizer_actor.zero_grad()
                    actor_loss.backward()
                    optimizer_actor.step()
                    
                    optimizer_critic.zero_grad()
                    critic_loss.backward()
                    optimizer_critic.step()
        except Exception as e:
            print(f"❌ 训练循环发生错误: {e}")
            continue

        # =========================================================
        # 🌟 核心升级 2：破纪录时打包保存所有的训练基建状态
        # =========================================================
        if avg_reward > best_avg_reward:
            best_avg_reward = avg_reward
            
            # 打包全部状态，保证续训时不会“走火入魔”
            checkpoint = {
                "actor_state_dict": actor.state_dict(),
                "critic_state_dict": critic.state_dict(),
                "optimizer_actor_state_dict": optimizer_actor.state_dict(),
                "optimizer_critic_state_dict": optimizer_critic.state_dict(),
                "best_avg_reward": best_avg_reward
            }
            
            # 保存快照用于训练接力
            torch.save(checkpoint, BEST_CHECKPOINT_PATH)
            
            # 依然单独存一份纯净的 Actor，方便比赛直接提交测评
            torch.save(actor.state_dict(), BEST_ACTOR_PATH)
            
            with open(STATS_PATH, 'w') as f:
                json.dump({"best_avg_reward": best_avg_reward}, f)
            
            print(f"🏆 进化成功！全量训练快照已备份，平均奖励创下新高 ({best_avg_reward:.4f})")
        else:
            print(f"🔹 奖励未破纪录 (历史最高: {best_avg_reward:.4f})，保持当前最优快照。")

if __name__ == "__main__":
    train()