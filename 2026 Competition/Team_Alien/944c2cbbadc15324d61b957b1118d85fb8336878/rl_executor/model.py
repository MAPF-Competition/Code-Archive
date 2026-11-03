"""
MLP policy network for GO/STOP executor decisions.
Shared across all agents — parameter sharing.
"""

import torch
import torch.nn as nn


class ExecutorPolicy(nn.Module):
    """
    Simple MLP that takes per-agent features and outputs GO/STOP logits.

    Input features (per agent):
        0: actual_x (normalized by cols)
        1: actual_y (normalized by rows)
        2: orientation (one-hot encoded -> 4 dims)
        3: in_delay (binary)
        4: predicted_x (normalized)
        5: predicted_y (normalized)
        6: divergence_x (pred - actual)
        7: divergence_y (pred - actual)
        8: staged_count (normalized)
        9: staged_front (one-hot -> 5 dims: empty/FW/CR/CCR/W)
        10: tpg_current (normalized)
        11: tpg_target (normalized)
        12: dist_to_goal (normalized)
        13: has_goal (binary)

    After encoding: ~20 input features
    Output: 2 logits (STOP=0, GO=1)
    """

    FEATURE_DIM = 29  # 21 original + 5 local context + 3 path-ahead features

    def __init__(self, hidden_dim=128):
        super().__init__()
        self.policy = nn.Sequential(
            nn.Linear(self.FEATURE_DIM, hidden_dim),
            nn.ReLU(),
            nn.Linear(hidden_dim, hidden_dim // 2),
            nn.ReLU(),
            nn.Linear(hidden_dim // 2, 2),
        )
        self.value = nn.Sequential(
            nn.Linear(self.FEATURE_DIM, hidden_dim),
            nn.ReLU(),
            nn.Linear(hidden_dim, hidden_dim // 2),
            nn.ReLU(),
            nn.Linear(hidden_dim // 2, 1),
        )

    def forward(self, x):
        """Returns policy logits and value estimate."""
        return self.policy(x), self.value(x)

    def get_action_probs(self, x):
        """Returns action probabilities (softmax of logits)."""
        logits, _ = self.forward(x)
        return torch.softmax(logits, dim=-1)

    def get_action(self, x):
        """Returns greedy action (argmax)."""
        logits, _ = self.forward(x)
        return torch.argmax(logits, dim=-1)

    @classmethod
    def create_go_biased(cls, hidden_dim=128):
        """Create a model initialized to always output GO (matching MCP baseline).

        For FW+TPG-clear cases (the only cases where the model is consulted),
        MCP always says GO. This initialization matches that, giving PPO a
        baseline-equivalent starting point without BC distribution shift.
        """
        model = cls(hidden_dim=hidden_dim)
        with torch.no_grad():
            # Bias policy output toward GO (action=1)
            # Moderate bias (~88% GO) allows PPO to explore STOP decisions
            model.policy[-1].bias[0] = -2.0  # STOP logit
            model.policy[-1].bias[1] = 2.0   # GO logit
        return model


def encode_features(raw_features, map_cols=32, map_rows=32, max_staged=20, max_tpg=10, max_dist=100):
    """
    Encode raw CSV features into model input tensor.

    raw_features: dict or array with keys:
        actual_x, actual_y, orientation, in_delay,
        predicted_x, predicted_y, staged_count, staged_front,
        tpg_current, tpg_target, dist_to_goal, has_goal,
        nearby_agents, blocker_exists, blocker_moving, blocker_same_dir, cell_degree

    Returns: tensor of shape (FEATURE_DIM=26,)
    """
    features = []

    # Normalized positions
    features.append(raw_features["actual_x"] / max(map_cols - 1, 1))
    features.append(raw_features["actual_y"] / max(map_rows - 1, 1))

    # Orientation one-hot (4 dims)
    ori = int(raw_features["orientation"])
    ori_onehot = [0.0] * 4
    if 0 <= ori < 4:
        ori_onehot[ori] = 1.0
    features.extend(ori_onehot)

    # Delay flag
    features.append(float(raw_features["in_delay"]))

    # Predicted position (normalized)
    features.append(raw_features["predicted_x"] / max(map_cols - 1, 1))
    features.append(raw_features["predicted_y"] / max(map_rows - 1, 1))

    # Divergence (predicted - actual)
    features.append((raw_features["predicted_x"] - raw_features["actual_x"]) / max(map_cols - 1, 1))
    features.append((raw_features["predicted_y"] - raw_features["actual_y"]) / max(map_rows - 1, 1))

    # Staged actions count (normalized)
    features.append(min(raw_features["staged_count"] / max_staged, 1.0))

    # Staged front action one-hot (5 dims: empty=-1, FW=0, CR=1, CCR=2, W=3)
    sf = int(raw_features["staged_front"])
    sf_onehot = [0.0] * 5
    if sf == -1:
        sf_onehot[0] = 1.0  # empty
    elif 0 <= sf <= 3:
        sf_onehot[sf + 1] = 1.0
    features.extend(sf_onehot)

    # TPG queue lengths (normalized)
    features.append(min(raw_features["tpg_current"] / max_tpg, 1.0))
    features.append(min(raw_features["tpg_target"] / max_tpg, 1.0))

    # Distance to goal (normalized)
    dist = raw_features["dist_to_goal"]
    if dist < 0:  # no goal
        features.append(1.0)  # max distance
    else:
        features.append(min(dist / max_dist, 1.0))

    # Has goal
    features.append(float(raw_features["has_goal"]))

    # --- Local context features [21-25] ---
    features.append(min(raw_features.get("nearby_agents", 0) / 10.0, 1.0))
    features.append(float(raw_features.get("blocker_exists", 0)))
    features.append(float(raw_features.get("blocker_moving", 0)))
    features.append(float(raw_features.get("blocker_same_dir", 0)))
    features.append(float(raw_features.get("cell_degree", 4)) / 4.0)

    # --- Path-ahead features [26-28] ---
    features.append(min(raw_features.get("tpg_pressure", 0) / 15.0, 1.0))
    features.append(min(raw_features.get("opposing_flow", 0) / 10.0, 1.0))
    features.append(float(raw_features.get("next_cell_degree", 4)) / 4.0)

    return torch.tensor(features, dtype=torch.float32)
