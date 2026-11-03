"""
DAgger (Dataset Aggregation) training for executor policy.

Fixes BC's compounding distribution shift by iteratively collecting data
under the learned policy but labeling with the expert (MCP).

Pipeline:
1. Train initial BC on baseline data
2. For each DAgger iteration:
   a. Export current model as TorchScript
   b. Run simulator with RL policy (EXECUTOR_USE_RL=1, EXECUTOR_LOG_DATA=1)
   c. Collect new data — the 'expert_action' column has MCP labels
   d. Aggregate with all previous data
   e. Retrain BC on aggregated data
3. The model learns to handle states it actually visits (not just baseline states)
"""

import argparse
import subprocess
import os
import json
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, TensorDataset
from pathlib import Path
import pandas as pd
import numpy as np
from model import ExecutorPolicy


def run_simulator(build_path, problem_file, file_storage_path, output_path, root_dir):
    """Run C++ simulator and return (success, task_count)."""
    env = os.environ.copy()
    # Use the same LibTorch the binary was built against
    for lib_path in ["/tmp/libtorch/lib"]:
        if os.path.exists(lib_path):
            env["LD_LIBRARY_PATH"] = lib_path + ":" + env.get("LD_LIBRARY_PATH", "")

    cmd = [
        build_path,
        "--inputFile", problem_file,
        "-o", output_path,
        "--fileStoragePath", file_storage_path,
        "-c", "3",
    ]
    result = subprocess.run(cmd, capture_output=True, text=True, timeout=900, env=env, cwd=root_dir)

    task_count = 0
    if result.returncode == 0:
        try:
            with open(output_path) as f:
                output = json.load(f)
            task_count = output.get("numTaskFinished", 0)
        except Exception:
            pass
    return result.returncode == 0, task_count


def encode_features(df, map_cols, map_rows):
    """Vectorized feature encoding, returns (n, 21) tensor."""
    n = len(df)
    mc = max(map_cols - 1, 1)
    mr = max(map_rows - 1, 1)

    features = torch.zeros(n, 21, dtype=torch.float32)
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
    return features


def train_bc_on_data(model, features, labels, device, epochs=10, lr=1e-3, batch_size=4096):
    """Train model with weighted cross-entropy on features/labels."""
    model.to(device)
    features = features.to(device)
    labels = labels.to(device)

    # Class weights for imbalance
    go_count = (labels == 1).sum().item()
    stop_count = (labels == 0).sum().item()
    total = go_count + stop_count
    weights = torch.tensor([total / (2 * max(stop_count, 1)), total / (2 * max(go_count, 1))],
                           dtype=torch.float32).to(device)

    criterion = nn.CrossEntropyLoss(weight=weights)
    optimizer = torch.optim.Adam(model.parameters(), lr=lr)

    dataset = TensorDataset(features, labels)
    loader = DataLoader(dataset, batch_size=batch_size, shuffle=True)

    model.train()
    for epoch in range(epochs):
        total_loss = 0.0
        correct = 0
        total = 0
        for batch_x, batch_y in loader:
            logits, _ = model(batch_x)
            loss = criterion(logits, batch_y)
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()

            total_loss += loss.item() * len(batch_y)
            correct += (logits.argmax(1) == batch_y).sum().item()
            total += len(batch_y)

        acc = correct / max(total, 1)
        if (epoch + 1) % 5 == 0 or epoch == 0:
            print(f"  Epoch {epoch+1}/{epochs}: loss={total_loss/total:.4f} acc={acc:.4f}")

    return acc


def export_model(model, output_path):
    """Export as TorchScript."""
    model_cpu = model.cpu()
    scripted = torch.jit.script(model_cpu)
    scripted.save(str(output_path))


def train(args):
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Using device: {device}")

    script_dir = Path(__file__).resolve().parent
    root_dir = script_dir.parent
    checkpoint_dir = script_dir / args.model_dir
    checkpoint_dir.mkdir(parents=True, exist_ok=True)
    data_dir = script_dir / args.data_dir

    # Resolve paths
    if Path(args.build_path).is_absolute():
        build_path = str(Path(args.build_path).resolve())
    else:
        build_path = str((script_dir / args.build_path).resolve())

    if Path(args.problem_file).is_absolute():
        problem_file = str(Path(args.problem_file).resolve())
    else:
        problem_file = str((script_dir / args.problem_file).resolve())

    output_json = str(root_dir / "dagger_output.json")
    model_path = checkpoint_dir / "bc_policy_scripted.pt"
    log_path = data_dir / "executor_log.csv"

    # Detect map dimensions from problem file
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
    print(f"Map: {map_cols}x{map_rows}")

    # Save config
    config_path = checkpoint_dir / "model_config.json"
    with open(config_path, "w") as f:
        json.dump({"map_cols": map_cols, "map_rows": map_rows, "feature_dim": 21}, f)

    # Step 1: Load baseline data and train initial BC
    print("\n=== Step 1: Initial BC Training ===")
    baseline_csvs = sorted(data_dir.glob("*.csv"))
    baseline_csvs = [p for p in baseline_csvs if "executor_log" not in p.name]

    if not baseline_csvs:
        print("No baseline CSV files found. Starting with go-biased model.")
        model = ExecutorPolicy.create_go_biased(hidden_dim=128)
    else:
        dfs = [pd.read_csv(p) for p in baseline_csvs]
        baseline_df = pd.concat(dfs, ignore_index=True)
        print(f"Loaded {len(baseline_df)} baseline samples from {len(baseline_csvs)} files")

        features = encode_features(baseline_df, map_cols, map_rows)
        labels = torch.tensor(baseline_df["action"].values.astype(int), dtype=torch.long)

        model = ExecutorPolicy(hidden_dim=128)
        acc = train_bc_on_data(model, features, labels, device, epochs=20, lr=1e-3)
        print(f"Initial BC accuracy: {acc:.4f}")

    # Aggregated DAgger data (features, expert_labels)
    all_features = []
    all_labels = []

    # Add baseline data to aggregated set
    if baseline_csvs:
        all_features.append(features)
        all_labels.append(labels)

    best_tasks = 0

    # Step 2: DAgger iterations
    for iteration in range(args.num_iterations):
        print(f"\n{'='*60}")
        print(f"DAgger Iteration {iteration + 1}/{args.num_iterations}")
        print(f"{'='*60}")

        # Export current model
        export_model(model, model_path)
        model.to(device)

        # Clear old log
        if log_path.exists():
            log_path.unlink()

        # Run simulator with current policy
        print("Running simulator...")
        success, task_count = run_simulator(
            build_path, problem_file,
            str(checkpoint_dir), output_json, str(root_dir),
        )

        if not success:
            print("Simulator failed, skipping")
            continue

        print(f"Tasks completed: {task_count}")

        # Load DAgger data (states under learned policy, expert labels from MCP)
        if not log_path.exists():
            print("No log data, skipping")
            continue

        dagger_df = pd.read_csv(log_path)
        print(f"Collected {len(dagger_df)} DAgger samples")

        if "expert_action" not in dagger_df.columns:
            print("WARNING: No expert_action column. Build with EXECUTOR_LOG_DATA=1")
            continue

        # Encode new data with expert labels
        new_features = encode_features(dagger_df, map_cols, map_rows)
        new_labels = torch.tensor(dagger_df["expert_action"].values.astype(int), dtype=torch.long)

        # Aggregate data (weight recent data more by including it twice)
        all_features.append(new_features)
        all_labels.append(new_labels)
        if iteration >= 1:
            # Extra weight for DAgger data (on-policy distribution matters more)
            all_features.append(new_features)
            all_labels.append(new_labels)

        # Combine all data
        combined_features = torch.cat(all_features, dim=0)
        combined_labels = torch.cat(all_labels, dim=0)
        print(f"Training on {len(combined_labels)} total samples "
              f"(GO: {(combined_labels == 1).sum().item()}, STOP: {(combined_labels == 0).sum().item()})")

        # Retrain from scratch on aggregated data
        model = ExecutorPolicy(hidden_dim=128)
        acc = train_bc_on_data(
            model, combined_features, combined_labels, device,
            epochs=args.bc_epochs, lr=1e-3, batch_size=args.batch_size,
        )
        print(f"DAgger BC accuracy: {acc:.4f}, Tasks: {task_count}")

        # Save best model
        if task_count > best_tasks:
            best_tasks = task_count
            best_path = checkpoint_dir / "dagger_best.pt"
            torch.save({
                "state_dict": model.state_dict(),
                "map_cols": map_cols,
                "map_rows": map_rows,
                "hidden_dim": 128,
                "tasks_completed": task_count,
                "iteration": iteration,
            }, best_path)
            best_scripted = checkpoint_dir / "dagger_best_scripted.pt"
            export_model(model, best_scripted)
            model.to(device)
            print(f"  -> New best: {task_count} tasks")

    print(f"\nDAgger complete. Best: {best_tasks} tasks")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="DAgger training for Executor Policy")
    parser.add_argument("--build-path", type=str, default="/tmp/build_rl/lifelong",
                        help="Simulator binary (needs EXECUTOR_USE_RL + EXECUTOR_LOG_DATA)")
    parser.add_argument("--problem-file", type=str,
                        default="../example_problems/random.domain/random_32_32_20_100.json")
    parser.add_argument("--model-dir", type=str, default="checkpoints")
    parser.add_argument("--data-dir", type=str, default="data")
    parser.add_argument("--num-iterations", type=int, default=10,
                        help="Number of DAgger iterations")
    parser.add_argument("--bc-epochs", type=int, default=15,
                        help="BC training epochs per DAgger iteration")
    parser.add_argument("--batch-size", type=int, default=4096)
    args = parser.parse_args()
    train(args)
