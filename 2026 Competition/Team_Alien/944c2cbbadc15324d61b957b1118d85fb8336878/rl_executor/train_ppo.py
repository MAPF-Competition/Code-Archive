"""
PPO training for executor policy using C++ simulator in the loop.

Key fixes over v1:
- MCP-equivalent initialization (no BC distribution shift)
- Per-agent GAE (not across agent boundaries)
- Task counting from output JSON (not fragile stdout parsing)
- Better reward design with task completion events

Pipeline:
1. Initialize policy to MCP-equivalent (always GO) or load BC checkpoint
2. Run C++ simulator with current policy -> collect trajectories
3. Compute per-agent rewards + GAE
4. PPO update
5. Export updated TorchScript model, repeat
"""

import argparse
import subprocess
import json
import os
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.distributions import Categorical
from pathlib import Path
import pandas as pd
import numpy as np
from model import ExecutorPolicy

# PPO hyperparameters
GAMMA = 0.99
GAE_LAMBDA = 0.95
CLIP_EPS = 0.2
ENTROPY_COEF = 0.05  # Higher entropy to prevent policy collapse
VALUE_COEF = 0.5
MAX_GRAD_NORM = 0.5
MAX_SAMPLES_PER_ITER = 500_000  # Cap samples to prevent overfitting on large maps


def get_map_dims(problem_file):
    """Read map dimensions from a problem file."""
    with open(problem_file) as f:
        problem = json.load(f)
    problem_dir = Path(problem_file).parent
    map_file = problem_dir / problem["mapFile"]
    map_cols, map_rows = 32, 32
    with open(map_file) as f:
        for line in f:
            if line.startswith("width"):
                map_cols = int(line.split()[-1])
            elif line.startswith("height"):
                map_rows = int(line.split()[-1])
    return map_cols, map_rows


def create_initial_policy(args, device):
    """Create initial policy: either MCP-equivalent or BC-pretrained."""
    if args.init_mode == "go_biased":
        model = ExecutorPolicy.create_go_biased(hidden_dim=128).to(device)
        print(f"[Init] MCP-equivalent (always GO) policy")
        return model
    else:
        # Load BC checkpoint
        ckpt = torch.load(args.bc_checkpoint, map_location=device, weights_only=False)
        model = ExecutorPolicy(hidden_dim=ckpt.get("hidden_dim", 128)).to(device)
        model.load_state_dict(ckpt["state_dict"])
        print(f"[Init] BC policy from {args.bc_checkpoint}")
        return model


def run_simulator(build_path, problem_file, file_storage_path, output_path, root_dir):
    """Run C++ simulator and return (result, task_count, events)."""
    env = os.environ.copy()
    # Add libtorch to library path
    # IMPORTANT: Use the same LibTorch the binary was built against.
    # Do NOT add Python's torch lib — version mismatch causes crashes.
    for lib_path in ["/tmp/libtorch/lib"]:
        if os.path.exists(lib_path):
            env["LD_LIBRARY_PATH"] = lib_path + ":" + env.get("LD_LIBRARY_PATH", "")

    cmd = [
        build_path,
        "--inputFile", problem_file,
        "-o", output_path,
        "--fileStoragePath", file_storage_path,
        "-c", "2",  # output screen level 2: include events but skip plannerPaths
    ]

    result = subprocess.run(
        cmd, capture_output=True, text=True, timeout=900, env=env, cwd=root_dir
    )

    if result.returncode != 0:
        print(f"Simulator stderr:\n{result.stderr[-500:]}")
        return result, 0, []

    # Parse output JSON for task count and events
    task_count = 0
    events = []
    try:
        with open(output_path) as f:
            output = json.load(f)
        task_count = output.get("numTaskFinished", 0)
        events = output.get("events", [])
    except Exception as e:
        print(f"WARNING: Could not parse output JSON: {e}")
        # Fallback: count from stdout
        for line in result.stdout.split("\n"):
            if "finishes task" in line:
                task_count += 1

    return result, task_count, events


def encode_trajectory_features(df, map_cols, map_rows):
    """Encode trajectory data into feature tensors (vectorized). Returns (n, 29) tensor."""
    n = len(df)

    # Per-row normalization for multi-map support
    if "map_cols" in df.columns and "map_rows" in df.columns:
        mc = np.maximum(df["map_cols"].values - 1, 1).astype(float)
        mr = np.maximum(df["map_rows"].values - 1, 1).astype(float)
    else:
        mc = float(max(map_cols - 1, 1))
        mr = float(max(map_rows - 1, 1))

    features = torch.zeros(n, 29, dtype=torch.float32)

    features[:, 0] = torch.tensor(df["actual_x"].values / mc, dtype=torch.float32)
    features[:, 1] = torch.tensor(df["actual_y"].values / mr, dtype=torch.float32)

    ori = df["orientation"].values.astype(int)
    for i in range(4):
        features[:, 2 + i] = torch.tensor((ori == i).astype(float), dtype=torch.float32)

    features[:, 6] = torch.tensor(df["in_delay"].values.astype(float), dtype=torch.float32)
    features[:, 7] = torch.tensor(df["predicted_x"].values / mc, dtype=torch.float32)
    features[:, 8] = torch.tensor(df["predicted_y"].values / mr, dtype=torch.float32)
    features[:, 9] = torch.tensor((df["predicted_x"].values - df["actual_x"].values) / mc, dtype=torch.float32)
    features[:, 10] = torch.tensor((df["predicted_y"].values - df["actual_y"].values) / mr, dtype=torch.float32)
    features[:, 11] = torch.tensor(np.minimum(df["staged_count"].values / 20.0, 1.0), dtype=torch.float32)

    sf = df["staged_front"].values.astype(int)
    features[:, 12] = torch.tensor((sf == -1).astype(float), dtype=torch.float32)
    for i in range(4):
        features[:, 13 + i] = torch.tensor((sf == i).astype(float), dtype=torch.float32)

    features[:, 17] = torch.tensor(np.minimum(df["tpg_current"].values / 10.0, 1.0), dtype=torch.float32)
    features[:, 18] = torch.tensor(np.minimum(df["tpg_target"].values / 10.0, 1.0), dtype=torch.float32)

    dist = df["dist_to_goal"].values.copy()
    features[:, 19] = torch.tensor(np.where(dist < 0, 1.0, np.minimum(dist / 100.0, 1.0)), dtype=torch.float32)
    features[:, 20] = torch.tensor(df["has_goal"].values.astype(float), dtype=torch.float32)

    # Local context features [21-25]
    if "nearby_agents" in df.columns:
        features[:, 21] = torch.tensor(np.minimum(df["nearby_agents"].values / 10.0, 1.0), dtype=torch.float32)
        features[:, 22] = torch.tensor(df["blocker_exists"].values.astype(float), dtype=torch.float32)
        features[:, 23] = torch.tensor(df["blocker_moving"].values.astype(float), dtype=torch.float32)
        features[:, 24] = torch.tensor(df["blocker_same_dir"].values.astype(float), dtype=torch.float32)
        features[:, 25] = torch.tensor(df["cell_degree"].values / 4.0, dtype=torch.float32)

    # Path-ahead features [26-28]
    if "tpg_pressure" in df.columns:
        features[:, 26] = torch.tensor(np.minimum(df["tpg_pressure"].values / 15.0, 1.0), dtype=torch.float32)
        features[:, 27] = torch.tensor(np.minimum(df["opposing_flow"].values / 10.0, 1.0), dtype=torch.float32)
        features[:, 28] = torch.tensor(df["next_cell_degree"].values / 4.0, dtype=torch.float32)

    return features


def compute_rewards(df, events):
    """
    Compute per-agent per-tick rewards.

    Rewards:
    - Progress: +0.1 per cell closer to goal
    - Task completion: +5.0 when an errand is completed (from events)
    - Movement: +0.005 when agent moves
    - Stuck penalty: -0.02 when stuck (not in delay)
    """
    rewards = np.zeros(len(df), dtype=np.float32)

    # Drop rows with NaN values (can happen on large maps)
    df = df.dropna(subset=["agent_id", "timestep"]).reset_index(drop=True)

    # Build a lookup from (timestep, agent_id) -> df index for event matching
    df_sorted = df.sort_values(["agent_id", "timestep"]).reset_index(drop=True)

    # Create index for fast (agent, timestep) -> row lookup
    event_index = {}
    for idx, row in df_sorted.iterrows():
        event_index[(int(row["agent_id"]), int(row["timestep"]))] = idx

    # Task completion bonuses from events
    for event in events:
        timestep, agent_id = int(event[0]), int(event[1])
        key = (agent_id, timestep)
        if key in event_index:
            rewards[event_index[key]] += 5.0

    # Per-agent progress and movement rewards
    for agent_id in df_sorted["agent_id"].unique():
        mask = df_sorted["agent_id"] == agent_id
        agent_data = df_sorted[mask]
        indices = df_sorted.index[mask].values

        if len(agent_data) < 2:
            continue

        dists = agent_data["dist_to_goal"].values
        xs = agent_data["actual_x"].values
        ys = agent_data["actual_y"].values
        in_delay = agent_data["in_delay"].values

        for t in range(1, len(agent_data)):
            idx = indices[t]

            # Progress reward
            if dists[t] >= 0 and dists[t - 1] >= 0:
                progress = (dists[t - 1] - dists[t]) * 0.1
                rewards[idx] += progress

            # Movement reward / stuck penalty
            moved = (xs[t] != xs[t - 1]) or (ys[t] != ys[t - 1])
            if moved:
                rewards[idx] += 0.005
            elif not in_delay[t]:
                rewards[idx] -= 0.02  # stuck but not delayed = bad decision

    return rewards, df_sorted


def compute_gae_per_agent(df_sorted, rewards, values, gamma=GAMMA, lam=GAE_LAMBDA):
    """Compute GAE per agent (not across agent boundaries)."""
    advantages = np.zeros_like(rewards)
    returns = np.zeros_like(rewards)

    for agent_id in df_sorted["agent_id"].unique():
        mask = (df_sorted["agent_id"] == agent_id).values
        indices = np.where(mask)[0]

        agent_r = rewards[indices]
        agent_v = values[indices]
        T = len(agent_r)

        last_gae = 0.0
        for t in reversed(range(T)):
            next_val = 0.0 if t == T - 1 else agent_v[t + 1]
            delta = agent_r[t] + gamma * next_val - agent_v[t]
            last_gae = delta + gamma * lam * last_gae
            advantages[indices[t]] = last_gae

        returns[indices] = advantages[indices] + values[indices]

    return advantages, returns


def ppo_update(model, optimizer, features, actions, old_log_probs, advantages, returns,
               epochs=4, batch_size=4096):
    """PPO clipped objective update."""
    dataset_size = len(features)
    advantages = (advantages - advantages.mean()) / (advantages.std() + 1e-8)

    total_policy_loss = 0.0
    total_value_loss = 0.0
    total_entropy = 0.0
    num_updates = 0

    for epoch in range(epochs):
        indices = torch.randperm(dataset_size)
        for start in range(0, dataset_size, batch_size):
            end = min(start + batch_size, dataset_size)
            batch_idx = indices[start:end]

            batch_features = features[batch_idx]
            batch_actions = actions[batch_idx]
            batch_old_log_probs = old_log_probs[batch_idx]
            batch_advantages = advantages[batch_idx]
            batch_returns = returns[batch_idx]

            logits, values = model(batch_features)
            values = values.squeeze(-1)
            dist = Categorical(logits=logits)
            new_log_probs = dist.log_prob(batch_actions)
            entropy = dist.entropy().mean()

            ratio = torch.exp(new_log_probs - batch_old_log_probs)
            surr1 = ratio * batch_advantages
            surr2 = torch.clamp(ratio, 1 - CLIP_EPS, 1 + CLIP_EPS) * batch_advantages
            policy_loss = -torch.min(surr1, surr2).mean()

            value_loss = F.mse_loss(values, batch_returns)
            loss = policy_loss + VALUE_COEF * value_loss - ENTROPY_COEF * entropy

            optimizer.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(), MAX_GRAD_NORM)
            optimizer.step()

            total_policy_loss += policy_loss.item()
            total_value_loss += value_loss.item()
            total_entropy += entropy.item()
            num_updates += 1

    return {
        "policy_loss": total_policy_loss / max(num_updates, 1),
        "value_loss": total_value_loss / max(num_updates, 1),
        "entropy": total_entropy / max(num_updates, 1),
    }


def export_model(model, output_path):
    """Export model as TorchScript for C++ inference."""
    model_cpu = model.cpu()
    scripted = torch.jit.script(model_cpu)
    scripted.save(str(output_path))


def train(args):
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Using device: {device}")

    script_dir = Path(__file__).resolve().parent
    root_dir = script_dir.parent

    # Resolve build path
    if Path(args.build_path).is_absolute():
        build_path = str(Path(args.build_path).resolve())
    else:
        build_path = str((script_dir / args.build_path).resolve())

    # Resolve all problem files
    problem_files = []
    for pf in args.problem_files:
        if Path(pf).is_absolute():
            problem_files.append(str(Path(pf).resolve()))
        else:
            problem_files.append(str((script_dir / pf).resolve()))

    # Get map dimensions for each problem file
    map_dims = {}
    for pf in problem_files:
        mc, mr = get_map_dims(pf)
        map_dims[pf] = (mc, mr)
        print(f"  Map: {Path(pf).stem} -> {mc}x{mr}")

    # Initialize policy
    model = create_initial_policy(args, device)
    optimizer = torch.optim.Adam(model.parameters(), lr=args.lr)

    checkpoint_dir = script_dir / args.model_dir
    checkpoint_dir.mkdir(parents=True, exist_ok=True)

    # Save config (feature_dim only — normalization uses actual map dims at runtime)
    config_path = checkpoint_dir / "model_config.json"
    mc0, mr0 = map_dims[problem_files[0]]
    with open(config_path, "w") as f:
        json.dump({"map_cols": mc0, "map_rows": mr0, "feature_dim": 29}, f)

    model_path = checkpoint_dir / "bc_policy_scripted.pt"
    output_json = str(root_dir / "ppo_output.json")
    log_path = script_dir / args.data_dir / "executor_log.csv"

    best_total_tasks = 0

    for iteration in range(args.num_iterations):
        # Cycle through maps
        problem_file = problem_files[iteration % len(problem_files)]
        map_cols, map_rows = map_dims[problem_file]
        map_name = Path(problem_file).stem

        print(f"\n{'='*60}")
        print(f"PPO Iteration {iteration + 1}/{args.num_iterations} [{map_name}] ({map_cols}x{map_rows})")
        print(f"{'='*60}")

        # Export current model
        export_model(model, model_path)
        model.to(device)

        if log_path.exists():
            log_path.unlink()

        # Run simulator on this map
        print("Running simulator...")
        result, task_count, events = run_simulator(
            build_path, problem_file,
            str(checkpoint_dir), output_json, str(root_dir),
        )

        if result.returncode != 0:
            print(f"Simulator failed (exit code {result.returncode}), skipping")
            continue

        if not log_path.exists():
            print("WARNING: No trajectory data, skipping")
            continue

        df = pd.read_csv(log_path)
        orig_len = len(df)

        # Cap samples to prevent overfitting on large maps
        if len(df) > MAX_SAMPLES_PER_ITER:
            df = df.sample(n=MAX_SAMPLES_PER_ITER, random_state=iteration).reset_index(drop=True)

        print(f"Collected {orig_len} samples (using {len(df)}), {task_count} tasks, {len(events)} events")

        if len(df) < 100:
            print("Too few samples, skipping")
            continue

        # Compute rewards
        rewards_np, df_sorted = compute_rewards(df, events)

        # Encode features using THIS map's dimensions
        features = encode_trajectory_features(df_sorted, map_cols, map_rows).to(device)
        actions = torch.tensor(df_sorted["action"].values.astype(int), dtype=torch.long).to(device)

        # Compute values and old log probs
        model.eval()
        with torch.no_grad():
            logits, values = model(features)
            values = values.squeeze(-1)
            dist = Categorical(logits=logits)
            old_log_probs = dist.log_prob(actions)

        values_np = values.cpu().numpy()

        # Per-agent GAE
        advantages_np, returns_np = compute_gae_per_agent(
            df_sorted, rewards_np, values_np
        )
        advantages = torch.tensor(advantages_np, dtype=torch.float32).to(device)
        returns = torch.tensor(returns_np, dtype=torch.float32).to(device)

        # PPO update
        model.train()
        stats = ppo_update(
            model, optimizer, features, actions, old_log_probs,
            advantages, returns,
            epochs=args.ppo_epochs,
            batch_size=args.batch_size,
        )

        go_pct = (df_sorted["action"] == 1).mean() * 100
        print(f"Tasks: {task_count} | GO%: {go_pct:.1f}% | "
              f"PL: {stats['policy_loss']:.4f} | VL: {stats['value_loss']:.4f} | "
              f"Ent: {stats['entropy']:.4f}")

        # Save best model (track total across all maps every full cycle)
        if task_count > best_total_tasks:
            best_total_tasks = task_count
            best_path = checkpoint_dir / "best_policy.pt"
            torch.save({
                "state_dict": model.state_dict(),
                "hidden_dim": 128,
                "tasks_completed": task_count,
                "iteration": iteration,
                "map": map_name,
            }, best_path)
            best_scripted = checkpoint_dir / "best_policy_scripted.pt"
            export_model(model, best_scripted)
            model.to(device)
            print(f"  -> New best: {task_count} tasks on {map_name} (saved)")

        # Periodic checkpoint
        if (iteration + 1) % 5 == 0:
            ckpt_path = checkpoint_dir / f"ppo_iter_{iteration + 1}.pt"
            torch.save({
                "state_dict": model.state_dict(),
                "hidden_dim": 128,
                "tasks_completed": task_count,
                "iteration": iteration,
            }, ckpt_path)

    print(f"\nTraining complete. Best: {best_total_tasks} tasks")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="PPO training for Executor Policy")
    parser.add_argument("--init-mode", type=str, default="go_biased",
                        choices=["go_biased", "bc"],
                        help="Policy initialization: go_biased (MCP-equivalent) or bc (from checkpoint)")
    parser.add_argument("--bc-checkpoint", type=str, default="checkpoints/bc_policy.pt",
                        help="Path to BC checkpoint (only used with --init-mode bc)")
    parser.add_argument("--build-path", type=str, default="../build_rl/lifelong",
                        help="Path to compiled simulator (needs EXECUTOR_USE_RL + EXECUTOR_LOG_DATA)")
    parser.add_argument("--problem-files", type=str, nargs="+",
                        default=["../example_problems/random.domain/random_32_32_20_100.json"],
                        help="Problem file(s) for simulator — cycles through them")
    parser.add_argument("--model-dir", type=str, default="checkpoints",
                        help="Directory for model checkpoints")
    parser.add_argument("--data-dir", type=str, default="data",
                        help="Directory for trajectory logs")
    parser.add_argument("--num-iterations", type=int, default=20,
                        help="Number of PPO iterations")
    parser.add_argument("--ppo-epochs", type=int, default=4,
                        help="PPO epochs per iteration")
    parser.add_argument("--batch-size", type=int, default=4096,
                        help="Batch size for PPO updates")
    parser.add_argument("--lr", type=float, default=3e-4,
                        help="Learning rate")
    args = parser.parse_args()
    train(args)
