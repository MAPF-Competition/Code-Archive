import os
import glob
import json
import subprocess
import torch
import torch.nn as nn
import torch.optim as optim
import numpy as np
import collections

# ==========================================================
# 1. Absolute path config
# ==========================================================
ROOT_DIR = "/home/public/xht/LORR26_xht252"
MODEL_DIR = os.path.join(ROOT_DIR, "model")
ACTOR_PATH = os.path.join(MODEL_DIR, "actor_current.pth")
SH_PATH = os.path.join(ROOT_DIR, "python/user_executor/run_train_dual_gpu.sh")

BEST_CHECKPOINT_PATH = os.path.join(MODEL_DIR, "best_checkpoint.pth")
BEST_ACTOR_PATH = os.path.join(MODEL_DIR, "best_actor.pth")
STATS_PATH = os.path.join(MODEL_DIR, "best_stats.json")

os.makedirs(MODEL_DIR, exist_ok=True)

# Adjust this to your CPU / map count.  The original file said 16 is balanced
# but actually used 1.  Keep 1 as the safe default for debugging.
NUM_WORKERS = int(os.environ.get("LORR_NUM_WORKERS", "16"))

# ==========================================================
# 2. Network and hyperparameters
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


DEVICE = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
OBS_DIM = 27
MAX_EPISODES = 10
PPO_EPOCHS = 4
BATCH_SIZE = 8192
LR = 3e-4
CLIP_EPS = 0.2


def compute_advantages(rewards, values):
    returns = torch.tensor(rewards, dtype=torch.float32, device=DEVICE)
    advantages = returns - values.squeeze(-1)
    if advantages.numel() > 1:
        advantages = (advantages - advantages.mean()) / (advantages.std() + 1e-8)
    return returns, advantages


def aggregate_executor_metrics(metric_dicts):
    acc = collections.defaultdict(float)
    for m in metric_dicts:
        if not isinstance(m, dict):
            continue
        for k, v in m.items():
            if isinstance(v, (int, float, np.integer, np.floating)):
                acc[k] += float(v)

    valid_total = max(1.0, acc["valid_agent_count"])
    wanted_fw_total = max(1.0, acc["wanted_fw_count"])
    # movement_rate is kept as the sparse physical location-change rate.
    # productive_move_rate is the rate of FW actions allowed by the rule layer,
    # which is a better per-tick execution-quality signal when -a is large.
    acc["movement_rate"] = acc["actual_move_count"] / valid_total
    acc["physical_move_rate"] = acc.get("physical_move_count", acc["actual_move_count"]) / valid_total
    acc["productive_move_rate"] = acc.get("productive_move_count", acc["allowed_fw_count"]) / valid_total
    acc["avg_wait"] = acc["wait_sum"] / valid_total
    acc["stuck_rate"] = acc["stuck_count_sum"] / valid_total
    acc["long_stuck_rate"] = acc["long_stuck_count_sum"] / valid_total
    acc["blocked_fw_rate"] = acc["blocked_fw_count"] / wanted_fw_total
    return dict(acc)


def compute_selection_score(total_throughput, avg_reward, metrics):
    """Select models by true execution quality, not mean local reward.

    The scale is intentionally throughput-dominant.  Local reward still appears
    as a tiny tie-breaker because PPO is trained with it, but it must not decide
    best checkpoints when throughput/regression metrics disagree.
    """
    movement_rate = float(metrics.get("productive_move_rate", metrics.get("movement_rate", 0.0)))
    avg_wait = float(metrics.get("avg_wait", 0.0))
    long_stuck_rate = float(metrics.get("long_stuck_rate", 0.0))
    blocked_fw_rate = float(metrics.get("blocked_fw_rate", 0.0))
    completed_delta_sum = float(metrics.get("completed_delta_sum", 0.0))
    cycle_releases = float(metrics.get("cycle_releases", 0.0))

    score = 1000.0 * float(total_throughput)
    score += 20.0 * completed_delta_sum
    score += 100.0 * movement_rate
    score += 2.0 * cycle_releases
    score -= 2.0 * avg_wait
    score -= 250.0 * long_stuck_rate
    score -= 80.0 * blocked_fw_rate
    score += 0.1 * float(avg_reward)
    return score


def train():
    actor = IPPO_Actor(OBS_DIM).to(DEVICE)
    critic = IPPO_Critic(OBS_DIM).to(DEVICE)
    optimizer_actor = optim.Adam(actor.parameters(), lr=LR)
    optimizer_critic = optim.Adam(critic.parameters(), lr=LR)

    best_metric_score = -float("inf")

    if os.path.exists(BEST_CHECKPOINT_PATH):
        try:
            checkpoint = torch.load(BEST_CHECKPOINT_PATH, map_location=DEVICE, weights_only=False)
            actor.load_state_dict(checkpoint["actor_state_dict"])
            critic.load_state_dict(checkpoint["critic_state_dict"])
            optimizer_actor.load_state_dict(checkpoint["optimizer_actor_state_dict"])
            optimizer_critic.load_state_dict(checkpoint["optimizer_critic_state_dict"])
            best_metric_score = checkpoint.get(
                "best_metric_score",
                checkpoint.get("best_avg_reward", -float("inf"))
            )
            print(f"✅ Loaded checkpoint. Current best metric score: {best_metric_score:.4f}")
        except Exception as e:
            print(f"⚠️ Failed to load checkpoint, starting fresh: {e}")

    print(f"🚀 IPPO priority-policy training started ({NUM_WORKERS} workers).")

    for episode in range(1, MAX_EPISODES + 1):
        print("\n==========================================")
        print(f"🎬 Episode: {episode} / {MAX_EPISODES}")

        # Save weights for executor subprocesses.
        torch.save(actor.state_dict(), ACTOR_PATH)

        # Clear previous episode artifacts.
        for f in glob.glob(os.path.join(MODEL_DIR, "trajectory_*.pt")):
            os.remove(f)
        for f in glob.glob(os.path.join(ROOT_DIR, "output_train_log_*.json")):
            os.remove(f)

        print(f"⏳ Launching {NUM_WORKERS} runner(s)...")
        processes = []
        child_env = os.environ.copy()
        child_env["LORR_DETERMINISTIC"] = "0"  # allow exploration in priority hints

        for worker_id in range(NUM_WORKERS):
            p = subprocess.Popen(
                ["bash", SH_PATH, str(worker_id)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                env=child_env,
            )
            processes.append(p)

        for p in processes:
            p.wait()

        print("✅ Data collection finished. Aggregating logs...")

        # Public runner throughput log.
        total_throughput = 0
        for i in range(NUM_WORKERS):
            log_path = os.path.join(ROOT_DIR, f"output_train_log_{i}.json")
            if os.path.exists(log_path):
                try:
                    with open(log_path, "r") as f:
                        total_throughput += int(json.load(f).get("numTaskFinished", 0))
                except Exception:
                    pass

        # Aggregate trajectory chunks.
        all_obs, all_actions, all_logprobs, all_rewards = [], [], [], []
        metric_dicts = []
        traj_files = glob.glob(os.path.join(MODEL_DIR, "trajectory_*.pt"))

        for t_file in traj_files:
            try:
                traj = torch.load(t_file, weights_only=False)
                all_obs.append(traj["obs"])
                all_actions.append(traj["actions"])
                all_logprobs.append(traj["log_probs"])
                all_rewards.extend(traj["rewards"])
                if "metrics" in traj:
                    metric_dicts.append(traj["metrics"])
            except Exception:
                pass

        if not all_obs:
            print("⚠️ No valid trajectory data collected this episode.")
            continue

        old_obs = torch.cat(all_obs, dim=0).to(DEVICE)
        old_actions = torch.cat(all_actions, dim=0).to(DEVICE)
        old_logprobs = torch.cat(all_logprobs, dim=0).to(DEVICE)

        dataset_size = old_obs.size(0)
        avg_reward = float(np.mean(all_rewards))
        max_reward = float(np.max(all_rewards))
        min_reward = float(np.min(all_rewards))

        metrics = aggregate_executor_metrics(metric_dicts)
        metric_score = compute_selection_score(total_throughput, avg_reward, metrics)

        print(f"📊 Total throughput: {total_throughput}")
        print("   -------------------------------------")
        print(f"   ➤ Samples: {dataset_size} | Avg reward: {avg_reward:.4f}")
        print(f"   ➤ Reward range: {max_reward:.2f} / {min_reward:.2f}")
        print(f"   ➤ Physical move rate: {metrics.get('physical_move_rate', metrics.get('movement_rate', 0.0)):.6f}")
        print(f"   ➤ Productive FW-GO rate: {metrics.get('productive_move_rate', 0.0):.4f}")
        print(f"   ➤ Avg blocked wait: {metrics.get('avg_wait', 0.0):.4f}")
        print(f"   ➤ Long-stuck rate: {metrics.get('long_stuck_rate', 0.0):.4f}")
        print(f"   ➤ Blocked-FW rate: {metrics.get('blocked_fw_rate', 0.0):.4f}")
        print(f"   ➤ Selection score: {metric_score:.4f}")
        print("   -------------------------------------")

        print("🧠 PPO update for priority micro-policy...")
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

        if metric_score > best_metric_score:
            best_metric_score = metric_score
            checkpoint = {
                "actor_state_dict": actor.state_dict(),
                "critic_state_dict": critic.state_dict(),
                "optimizer_actor_state_dict": optimizer_actor.state_dict(),
                "optimizer_critic_state_dict": optimizer_critic.state_dict(),
                "best_metric_score": best_metric_score,
                "last_avg_reward": avg_reward,
                "last_total_throughput": total_throughput,
                "last_executor_metrics": metrics,
            }
            torch.save(checkpoint, BEST_CHECKPOINT_PATH)
            torch.save(actor.state_dict(), BEST_ACTOR_PATH)
            with open(STATS_PATH, "w") as f:
                json.dump({
                    "best_metric_score": best_metric_score,
                    "last_avg_reward": avg_reward,
                    "last_total_throughput": total_throughput,
                    "last_executor_metrics": metrics,
                }, f, indent=2)
            print(f"🏆 Improved. Saved best actor by metric score: {best_metric_score:.4f}")
        else:
            print(f"🔹 No improvement. Best metric score remains: {best_metric_score:.4f}")


if __name__ == "__main__":
    train()
