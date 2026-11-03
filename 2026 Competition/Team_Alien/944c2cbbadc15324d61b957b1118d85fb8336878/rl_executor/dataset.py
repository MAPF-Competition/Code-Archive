"""
PyTorch Dataset for executor training data.
Reads CSV logs produced by the instrumented Executor.
"""

import torch
from torch.utils.data import Dataset
import pandas as pd
import numpy as np
from pathlib import Path
from model import encode_features


class ExecutorDataset(Dataset):
    """
    Dataset of (observation, action) pairs from executor logs.

    Each row in the CSV is one agent at one tick:
        timestep, agent_id, actual_x, actual_y, orientation, in_delay,
        predicted_x, predicted_y, staged_count, staged_front,
        tpg_current, tpg_target, dist_to_goal, has_goal, action
    """

    RAW_COLUMNS = [
        "timestep", "agent_id",
        "actual_x", "actual_y", "orientation", "in_delay",
        "predicted_x", "predicted_y",
        "staged_count", "staged_front",
        "tpg_current", "tpg_target",
        "dist_to_goal", "has_goal",
        "action",
        "expert_action",  # MCP expert label (for DAgger); may not be present in old data
    ]

    def __init__(self, csv_paths, map_cols=None, map_rows=None):
        """
        Args:
            csv_paths: list of paths to CSV log files
            map_cols: number of columns in the map (for normalization). Auto-detected if None.
            map_rows: number of rows in the map (for normalization). Auto-detected if None.
        """
        dfs = []
        for path in csv_paths:
            df = pd.read_csv(path)
            dfs.append(df)
        self.data = pd.concat(dfs, ignore_index=True)

        # Use per-row map dimensions if available (multi-map support)
        self.has_map_dims = "map_cols" in self.data.columns and "map_rows" in self.data.columns

        # Fallback: auto-detect or use provided values
        if map_cols is None:
            map_cols = int(max(self.data["actual_x"].max(), self.data["predicted_x"].max())) + 1
        if map_rows is None:
            map_rows = int(max(self.data["actual_y"].max(), self.data["predicted_y"].max())) + 1
        self.map_cols = map_cols
        self.map_rows = map_rows

        # Check if expert_action column exists (DAgger data)
        self.has_expert = "expert_action" in self.data.columns

        # Pre-encode all features as tensors for faster __getitem__
        self._precompute_features()

        print(f"Loaded {len(self.data)} samples from {len(csv_paths)} files")
        print(f"  Map normalization: {self.map_cols}x{self.map_rows}")
        label_col = "expert_action" if self.has_expert else "action"
        print(f"  Label column: {label_col}")
        print(f"  GO actions: {(self.data[label_col] == 1).sum()} ({(self.data[label_col] == 1).mean()*100:.1f}%)")
        print(f"  STOP actions: {(self.data[label_col] == 0).sum()} ({(self.data[label_col] == 0).mean()*100:.1f}%)")

    def _precompute_features(self):
        """Pre-encode all features into tensors for fast access."""
        n = len(self.data)
        self.features = torch.zeros(n, 29, dtype=torch.float32)
        self.actions = torch.zeros(n, dtype=torch.long)

        d = self.data

        # Per-row normalization for multi-map support
        if self.has_map_dims:
            mc = np.maximum(d["map_cols"].values - 1, 1).astype(float)
            mr = np.maximum(d["map_rows"].values - 1, 1).astype(float)
        else:
            mc = float(max(self.map_cols - 1, 1))
            mr = float(max(self.map_rows - 1, 1))

        # Vectorized encoding
        self.features[:, 0] = torch.tensor(d["actual_x"].values / mc, dtype=torch.float32)
        self.features[:, 1] = torch.tensor(d["actual_y"].values / mr, dtype=torch.float32)

        # Orientation one-hot (cols 2-5)
        ori = d["orientation"].values.astype(int)
        for i in range(4):
            self.features[:, 2 + i] = torch.tensor((ori == i).astype(float), dtype=torch.float32)

        # in_delay
        self.features[:, 6] = torch.tensor(d["in_delay"].values.astype(float), dtype=torch.float32)

        # Predicted position
        self.features[:, 7] = torch.tensor(d["predicted_x"].values / mc, dtype=torch.float32)
        self.features[:, 8] = torch.tensor(d["predicted_y"].values / mr, dtype=torch.float32)

        # Divergence
        self.features[:, 9] = torch.tensor((d["predicted_x"].values - d["actual_x"].values) / mc, dtype=torch.float32)
        self.features[:, 10] = torch.tensor((d["predicted_y"].values - d["actual_y"].values) / mr, dtype=torch.float32)

        # Staged count (normalized)
        self.features[:, 11] = torch.tensor(np.minimum(d["staged_count"].values / 20.0, 1.0), dtype=torch.float32)

        # Staged front one-hot (cols 12-16)
        sf = d["staged_front"].values.astype(int)
        self.features[:, 12] = torch.tensor((sf == -1).astype(float), dtype=torch.float32)
        for i in range(4):
            self.features[:, 13 + i] = torch.tensor((sf == i).astype(float), dtype=torch.float32)

        # TPG queue lengths
        self.features[:, 17] = torch.tensor(np.minimum(d["tpg_current"].values / 10.0, 1.0), dtype=torch.float32)
        self.features[:, 18] = torch.tensor(np.minimum(d["tpg_target"].values / 10.0, 1.0), dtype=torch.float32)

        # Distance to goal
        dist = d["dist_to_goal"].values.copy()
        dist_norm = np.where(dist < 0, 1.0, np.minimum(dist / 100.0, 1.0))
        self.features[:, 19] = torch.tensor(dist_norm, dtype=torch.float32)

        # has_goal
        self.features[:, 20] = torch.tensor(d["has_goal"].values.astype(float), dtype=torch.float32)

        # --- Local context features [21-25] ---
        if "nearby_agents" in d.columns:
            self.features[:, 21] = torch.tensor(np.minimum(d["nearby_agents"].values / 10.0, 1.0), dtype=torch.float32)
            self.features[:, 22] = torch.tensor(d["blocker_exists"].values.astype(float), dtype=torch.float32)
            self.features[:, 23] = torch.tensor(d["blocker_moving"].values.astype(float), dtype=torch.float32)
            self.features[:, 24] = torch.tensor(d["blocker_same_dir"].values.astype(float), dtype=torch.float32)
            self.features[:, 25] = torch.tensor(d["cell_degree"].values / 4.0, dtype=torch.float32)

        # --- Path-ahead features [26-28] ---
        if "tpg_pressure" in d.columns:
            self.features[:, 26] = torch.tensor(np.minimum(d["tpg_pressure"].values / 15.0, 1.0), dtype=torch.float32)
            self.features[:, 27] = torch.tensor(np.minimum(d["opposing_flow"].values / 10.0, 1.0), dtype=torch.float32)
            self.features[:, 28] = torch.tensor(d["next_cell_degree"].values / 4.0, dtype=torch.float32)

        # Use expert_action as label for DAgger, otherwise use action
        label_col = "expert_action" if self.has_expert else "action"
        self.actions = torch.tensor(d[label_col].values.astype(int), dtype=torch.long)

    def __len__(self):
        return len(self.features)

    def __getitem__(self, idx):
        return self.features[idx], self.actions[idx]


def load_dataset(data_dir="data", map_cols=None, map_rows=None):
    """Load all CSV files from data directory."""
    data_path = Path(data_dir)
    csv_files = sorted(data_path.glob("*.csv"))
    if not csv_files:
        raise FileNotFoundError(f"No CSV files found in {data_dir}")
    return ExecutorDataset(csv_files, map_cols, map_rows)
