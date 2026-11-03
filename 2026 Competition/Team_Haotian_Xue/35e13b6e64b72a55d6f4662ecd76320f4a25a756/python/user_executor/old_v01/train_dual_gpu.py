import os
import glob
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
SH_PATH = os.path.join(ROOT_DIR, "python/user_executor/run_train_dual_gpu.sh")

BEST_CHECKPOINT_PATH = os.path.join(MODEL_DIR, "best_checkpoint.pth")
BEST_ACTOR_PATH = os.path.join(MODEL_DIR, "best_actor.pth")
STATS_PATH = os.path.join(MODEL_DIR, "best_stats.json")

os.makedirs(MODEL_DIR, exist_ok=True)

# 🌟 并发控制：您可以根据 CPU 核心数调整这里。16 是个非常均衡的数字。
NUM_WORKERS = 16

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

# 训练统筹在 cuda:0 进行即可
DEVICE = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
OBS_DIM = 27
MAX_EPISODES = 500
PPO_EPOCHS = 4
BATCH_SIZE = 8192 # 批次翻倍，适应并发带来的海量数据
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

    if os.path.exists(BEST_CHECKPOINT_PATH):
        try:
            checkpoint = torch.load(BEST_CHECKPOINT_PATH, map_location=DEVICE, weights_only=False)
            actor.load_state_dict(checkpoint["actor_state_dict"])
            critic.load_state_dict(checkpoint["critic_state_dict"])
            optimizer_actor.load_state_dict(checkpoint["optimizer_actor_state_dict"])
            optimizer_critic.load_state_dict(checkpoint["optimizer_critic_state_dict"])
            best_avg_reward = checkpoint.get("best_avg_reward", -float('inf'))
            print(f"✅ 成功加载历史检查点！当前最高奖励门槛：{best_avg_reward:.4f}")
        except Exception as e:
            print(f"⚠️ 恢复检查点失败，将重新开始: {e}")

    print(f"🚀 IPPO 多核并发集群已启动! ({NUM_WORKERS} Workers)")

    for episode in range(1, MAX_EPISODES + 1):
        print("\n==========================================")
        print(f"🎬 Episode: {episode} / {MAX_EPISODES} (多线程突击)")
        
        # 保存基础权重供所有的子进程加载
        torch.save(actor.state_dict(), ACTOR_PATH)
        
        # 清理上一轮的残留文件
        for f in glob.glob(os.path.join(MODEL_DIR, "trajectory_*.pt")): os.remove(f)
        for f in glob.glob(os.path.join(ROOT_DIR, "output_train_log_*.json")): os.remove(f)
        
        print(f"⏳ 正在瞬间拉起 {NUM_WORKERS} 个并发 C++ 引擎...")
        processes = []
        for worker_id in range(NUM_WORKERS):
            # 将 worker_id 传给 Bash 脚本
            p = subprocess.Popen(["bash", SH_PATH, str(worker_id)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            processes.append(p)
            
        # 阻塞等待所有环境跑完
        for p in processes:
            p.wait()
            
        print("✅ 并发采集完成！正在聚合数据...")
        
        # 解析所有的吞吐量日志
        total_throughput = 0
        for i in range(NUM_WORKERS):
            log_path = os.path.join(ROOT_DIR, f"output_train_log_{i}.json")
            if os.path.exists(log_path):
                try:
                    with open(log_path, "r") as f:
                        total_throughput += json.load(f).get("numTaskFinished", 0)
                except: pass

        # 聚合所有的轨迹数据
        all_obs, all_actions, all_logprobs, all_rewards = [], [], [], []
        traj_files = glob.glob(os.path.join(MODEL_DIR, "trajectory_*.pt"))
        
        for t_file in traj_files:
            try:
                traj = torch.load(t_file, weights_only=False)
                all_obs.append(traj["obs"])
                all_actions.append(traj["actions"])
                all_logprobs.append(traj["log_probs"])
                all_rewards.extend(traj["rewards"])
            except: pass
            
        if not all_obs:
            print("⚠️ 警告：本轮未收集到任何有效数据。")
            continue
            
        old_obs = torch.cat(all_obs, dim=0).to(DEVICE)
        old_actions = torch.cat(all_actions, dim=0).to(DEVICE)
        old_logprobs = torch.cat(all_logprobs, dim=0).to(DEVICE)
        
        dataset_size = old_obs.size(0)
        avg_reward = float(np.mean(all_rewards))
        max_reward = float(np.max(all_rewards))
        min_reward = float(np.min(all_rewards))
        
        print(f"📊 {NUM_WORKERS}图总吞吐量: {total_throughput}")
        print(f"   -------------------------------------")
        print(f"   ➤ 聚合样本量: {dataset_size} 条 | 平均奖励: {avg_reward:.4f}")
        print(f"   ➤ 奖励极值: {max_reward:.1f} / {min_reward:.1f}")
        print(f"   -------------------------------------")

        print("🧠 正在进行融合 PPO 梯度更新...")
        with torch.no_grad():
            values = critic(old_obs)
        returns, advantages = compute_advantages(all_rewards, values)
        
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

        if avg_reward > best_avg_reward:
            best_avg_reward = avg_reward
            checkpoint = {
                "actor_state_dict": actor.state_dict(),
                "critic_state_dict": critic.state_dict(),
                "optimizer_actor_state_dict": optimizer_actor.state_dict(),
                "optimizer_critic_state_dict": optimizer_critic.state_dict(),
                "best_avg_reward": best_avg_reward
            }
            torch.save(checkpoint, BEST_CHECKPOINT_PATH)
            torch.save(actor.state_dict(), BEST_ACTOR_PATH)
            with open(STATS_PATH, 'w') as f:
                json.dump({"best_avg_reward": best_avg_reward}, f)
            print(f"🏆 进化成功！模型已安全备份。最高平均奖励: ({best_avg_reward:.4f})")
        else:
            print(f"🔹 未破纪录，最高分保持: {best_avg_reward:.4f}。")

if __name__ == "__main__":
    train()