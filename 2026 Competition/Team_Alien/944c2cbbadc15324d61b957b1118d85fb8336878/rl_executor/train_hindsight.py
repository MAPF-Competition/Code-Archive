"""
Hindsight-labeled training for executor policy.

Instead of PPO (which fails because immediate rewards always favor GO),
this approach:
1. Reads MCP trajectory data (where action ≈ always GO for TPG-clear)
2. Labels each FW+TPG-clear decision with Time-to-Clear (TTC):
   how long does the agent remain stuck after going?
   If TTC > threshold → STOP label (proactive yielding)
3. Trains BC with Focal Loss on these "smart" labels.

The model learns: given current features, will going forward lead to
getting stuck? If yes → STOP proactively.
"""

import argparse
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import Dataset, DataLoader, random_split
from pathlib import Path
import pandas as pd
import numpy as np

from model import ExecutorPolicy


# TTC labeling parameters
TTC_THRESHOLD = 5       # If stuck for ≥5 consecutive ticks after GO → label STOP
LOOKAHEAD_TICKS = 15    # How far ahead to look for stuckness
MIN_FUTURE_TICKS = 5    # Need at least this many future ticks to label


class FocalLoss(nn.Module):
    """Focal Loss for handling class imbalance — focuses on hard examples."""
    def __init__(self, alpha=None, gamma=2.0):
        super().__init__()
        self.alpha = alpha  # class weights tensor
        self.gamma = gamma

    def forward(self, logits, targets):
        ce = F.cross_entropy(logits, targets, weight=self.alpha, reduction='none')
        p_t = torch.exp(-ce)
        focal = ((1 - p_t) ** self.gamma) * ce
        return focal.mean()


class HindsightDataset(Dataset):
    """Dataset with TTC-based hindsight labels for GO/STOP decisions."""

    def __init__(self, csv_paths, max_per_map=500_000):
        all_features = []
        all_labels = []

        for path in csv_paths:
            print(f"Processing {Path(path).name}...")
            features, labels = self._process_map(path, max_per_map)
            if len(features) > 0:
                all_features.append(features)
                all_labels.append(labels)
                go_pct = labels.float().mean() * 100
                print(f"  {len(labels)} samples, {go_pct:.1f}% GO, {100-go_pct:.1f}% STOP")

        self.features = torch.cat(all_features, dim=0)
        self.labels = torch.cat(all_labels, dim=0)

        go_total = (self.labels == 1).sum().item()
        stop_total = (self.labels == 0).sum().item()
        print(f"\nTotal: {len(self.labels)} samples, "
              f"GO: {go_total} ({go_total/len(self.labels)*100:.1f}%), "
              f"STOP: {stop_total} ({stop_total/len(self.labels)*100:.1f}%)")

    def _process_map(self, path, max_per_map):
        """Process a single map CSV — fully vectorized."""
        df = pd.read_csv(path)

        # Sort by agent_id, timestep
        df = df.sort_values(["agent_id", "timestep"]).reset_index(drop=True)

        # --- Step 1: Filter to RL-relevant decisions ---
        # FW + TPG-clear (where MCP says GO and RL could override)
        expert_col = "expert_action" if "expert_action" in df.columns else "action"
        is_fw = df["staged_front"] == 0  # FW action
        is_expert_go = df[expert_col] == 1
        rl_relevant = is_fw & is_expert_go

        # --- Step 2: Compute TTC (Time-to-Clear) per row vectorized ---
        # For each row, count consecutive ticks where position doesn't change
        # We do this per-agent using groupby + shift

        # Create position columns for comparison
        df["pos_key"] = df["actual_x"] * 100000 + df["actual_y"]

        # Vectorized TTC per agent: count consecutive future ticks at same position
        ttc = np.zeros(len(df), dtype=np.int32)

        for agent_id, group in df.groupby("agent_id"):
            idx = group.index.values
            pos = group["pos_key"].values
            n = len(pos)

            # Vectorized: for each offset k=1..LOOKAHEAD, check if pos[i+k] == pos[i]
            local_ttc = np.zeros(n, dtype=np.int32)
            still_stuck = np.ones(n, dtype=bool)
            for k in range(1, LOOKAHEAD_TICKS + 1):
                same = np.zeros(n, dtype=bool)
                same[:n-k] = (pos[:n-k] == pos[k:])
                still_stuck[:n-k] &= same[:n-k]
                still_stuck[n-k:] = False
                local_ttc += still_stuck.astype(np.int32)

            ttc[idx] = local_ttc

        df["ttc"] = ttc

        # --- Step 3: Create labels ---
        # Filter to RL-relevant rows with enough future data
        agent_counts = df.groupby("agent_id").cumcount(ascending=False)
        has_future = agent_counts >= MIN_FUTURE_TICKS
        mask = rl_relevant & has_future

        filtered = df[mask].copy()

        if len(filtered) == 0:
            return torch.zeros(0, 26), torch.zeros(0, dtype=torch.long)

        # TTC-based label: STOP if stuck for ≥ TTC_THRESHOLD consecutive ticks
        labels_np = (filtered["ttc"].values < TTC_THRESHOLD).astype(np.int64)  # 1=GO, 0=STOP

        # --- Step 4: Encode features (vectorized) ---
        features = self._encode_vectorized(filtered)

        # Subsample if needed
        if len(features) > max_per_map:
            idx = np.random.choice(len(features), max_per_map, replace=False)
            features = features[idx]
            labels_np = labels_np[idx]

        return features, torch.tensor(labels_np, dtype=torch.long)

    def _encode_vectorized(self, df):
        """Vectorized feature encoding — returns (n, 26) tensor."""
        n = len(df)
        features = torch.zeros(n, 29, dtype=torch.float32)

        # Per-row normalization
        if "map_cols" in df.columns:
            mc = np.maximum(df["map_cols"].values - 1, 1).astype(float)
            mr = np.maximum(df["map_rows"].values - 1, 1).astype(float)
        else:
            mc = float(max(df["actual_x"].max(), df["predicted_x"].max()))
            mr = float(max(df["actual_y"].max(), df["predicted_y"].max()))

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

        if "nearby_agents" in df.columns:
            features[:, 21] = torch.tensor(np.minimum(df["nearby_agents"].values / 10.0, 1.0), dtype=torch.float32)
            features[:, 22] = torch.tensor(df["blocker_exists"].values.astype(float), dtype=torch.float32)
            features[:, 23] = torch.tensor(df["blocker_moving"].values.astype(float), dtype=torch.float32)
            features[:, 24] = torch.tensor(df["blocker_same_dir"].values.astype(float), dtype=torch.float32)
            features[:, 25] = torch.tensor(df["cell_degree"].values / 4.0, dtype=torch.float32)

        if "tpg_pressure" in df.columns:
            features[:, 26] = torch.tensor(np.minimum(df["tpg_pressure"].values / 15.0, 1.0), dtype=torch.float32)
            features[:, 27] = torch.tensor(np.minimum(df["opposing_flow"].values / 10.0, 1.0), dtype=torch.float32)
            features[:, 28] = torch.tensor(df["next_cell_degree"].values / 4.0, dtype=torch.float32)

        return features

    def __len__(self):
        return len(self.features)

    def __getitem__(self, idx):
        return self.features[idx], self.labels[idx]


def train(args):
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Using device: {device}")

    data_dir = Path(args.data_dir)
    csv_files = sorted(data_dir.glob("*.csv"))
    if not csv_files:
        raise FileNotFoundError(f"No CSV files in {data_dir}")

    print(f"Loading {len(csv_files)} maps...")
    dataset = HindsightDataset(csv_files, max_per_map=args.max_per_map)

    # Split
    val_size = int(len(dataset) * 0.1)
    train_size = len(dataset) - val_size
    train_ds, val_ds = random_split(dataset, [train_size, val_size])

    train_loader = DataLoader(train_ds, batch_size=args.batch_size, shuffle=True, num_workers=4)
    val_loader = DataLoader(val_ds, batch_size=args.batch_size, shuffle=False, num_workers=4)

    # Model — start from scratch (not go-biased, since we have real labels now)
    model = ExecutorPolicy(hidden_dim=128).to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=args.lr, weight_decay=1e-5)
    lr_scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=args.epochs)

    # Focal Loss with class weights
    go_count = (dataset.labels == 1).sum().item()
    stop_count = (dataset.labels == 0).sum().item()
    total = go_count + stop_count
    alpha = torch.tensor(
        [total / (2 * max(stop_count, 1)), total / (2 * max(go_count, 1))],
        dtype=torch.float32
    ).to(device)
    criterion = FocalLoss(alpha=alpha, gamma=2.0)

    print(f"\nTraining: {train_size} samples, Val: {val_size} samples")
    print(f"Class weights: STOP={alpha[0]:.3f}, GO={alpha[1]:.3f}")
    print(f"Using Focal Loss (gamma=2.0)")

    best_val_f1 = 0.0
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    for epoch in range(args.epochs):
        model.train()
        total_loss = 0.0
        correct = 0
        total_n = 0

        for features, labels in train_loader:
            features, labels = features.to(device), labels.to(device)
            logits, _ = model(features)
            loss = criterion(logits, labels)

            optimizer.zero_grad()
            loss.backward()
            optimizer.step()

            total_loss += loss.item() * features.size(0)
            correct += (logits.argmax(dim=-1) == labels).sum().item()
            total_n += features.size(0)

        train_loss = total_loss / total_n
        train_acc = correct / total_n

        # Validate
        model.eval()
        val_correct = 0
        val_total = 0
        val_tp = 0  # True positives (predicted STOP, was STOP)
        val_fp = 0  # False positives (predicted STOP, was GO)
        val_fn = 0  # False negatives (predicted GO, was STOP)
        val_go_correct = 0
        val_go_total = 0
        val_stop_correct = 0
        val_stop_total = 0

        with torch.no_grad():
            for features, labels in val_loader:
                features, labels = features.to(device), labels.to(device)
                preds = model(features)[0].argmax(dim=-1)

                val_correct += (preds == labels).sum().item()
                val_total += features.size(0)

                go_mask = labels == 1
                stop_mask = labels == 0
                val_go_correct += (preds[go_mask] == 1).sum().item()
                val_go_total += go_mask.sum().item()
                val_stop_correct += (preds[stop_mask] == 0).sum().item()
                val_stop_total += stop_mask.sum().item()

                # F1 for STOP class
                val_tp += ((preds == 0) & (labels == 0)).sum().item()
                val_fp += ((preds == 0) & (labels == 1)).sum().item()
                val_fn += ((preds == 1) & (labels == 0)).sum().item()

        val_acc = val_correct / val_total
        val_go_acc = val_go_correct / max(val_go_total, 1)
        val_stop_acc = val_stop_correct / max(val_stop_total, 1)

        # F1 score for STOP class (more meaningful than accuracy for imbalanced data)
        precision = val_tp / max(val_tp + val_fp, 1)
        recall = val_tp / max(val_tp + val_fn, 1)
        f1_stop = 2 * precision * recall / max(precision + recall, 1e-8)

        lr_scheduler.step()

        print(f"Epoch {epoch+1}/{args.epochs} | "
              f"Loss: {train_loss:.4f}, Acc: {train_acc:.4f} | "
              f"Val: {val_acc:.4f} (GO: {val_go_acc:.4f}, STOP: {val_stop_acc:.4f}) | "
              f"F1_STOP: {f1_stop:.4f} (P:{precision:.3f} R:{recall:.3f})")

        # Save based on F1 score (not just accuracy)
        if f1_stop > best_val_f1:
            best_val_f1 = f1_stop
            torch.save({
                "state_dict": model.state_dict(),
                "hidden_dim": 128,
                "val_acc": val_acc,
                "f1_stop": f1_stop,
            }, output_dir / "bc_policy.pt")

            scripted = torch.jit.script(model.cpu())
            scripted.save(str(output_dir / "bc_policy_scripted.pt"))
            model.to(device)
            print(f"  Saved best (F1_STOP={f1_stop:.4f})")

    print(f"\nBest F1 (STOP class): {best_val_f1:.4f}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Hindsight-labeled training")
    parser.add_argument("--data-dir", type=str, default="data/all_maps_v2",
                        help="Directory with MCP trajectory CSVs")
    parser.add_argument("--output-dir", type=str, default="checkpoints")
    parser.add_argument("--max-per-map", type=int, default=500_000)
    parser.add_argument("--batch-size", type=int, default=4096)
    parser.add_argument("--epochs", type=int, default=30)
    parser.add_argument("--lr", type=float, default=1e-3)
    args = parser.parse_args()
    train(args)
