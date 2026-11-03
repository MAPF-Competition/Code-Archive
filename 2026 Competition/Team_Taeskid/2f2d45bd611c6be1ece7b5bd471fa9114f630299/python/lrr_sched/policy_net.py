"""
policy_net.py — Task-assignment policy network for DAgger training (numpy-only).

PRD Section 6.1 / 6.3:
  The network takes an (agent, task) feature vector and outputs a preference score.
  Lower score = stronger preference.  The scheduler picks the task with the lowest
  weighted cost: lambda_dist * dist_cost + lambda_net * net_score.

Architecture:
  Input : PAIR_FEAT-dimensional vector describing one (agent, task) pair
  Hidden: two layers with ReLU
  Output: scalar score

All weights stored as flat numpy arrays for easy save/load and ES-compatible
parameter representation.

PAIR_FEAT layout (10 dims):
  0  dist_to_pick         normalized dist(agent_loc -> task_pickup)
  1  dist_pick_to_drop    normalized dist(pickup -> dropoff) = makespan proxy
  2  agent_wait_frac      fraction of recent ticks agent spent waiting
  3  agent_zone_r         agent zone row / (ZONES-1)
  4  agent_zone_c         agent zone col / (ZONES-1)
  5  task_zone_r          pickup zone row / (ZONES-1)
  6  task_zone_c          pickup zone col / (ZONES-1)
  7  zone_occupancy       normalized agent count in task's zone
  8  task_reveal_age      (now - reveal_time) / horizon
  9  n_tasks_in_zone      normalized #open tasks in same zone as pickup (competition)
"""
from __future__ import annotations

import numpy as np
import os

PAIR_FEAT = 10

# Network hidden sizes
H1 = 64
H2 = 32

# Adam hyper-params
LR          = 3e-3
BETA1       = 0.9
BETA2       = 0.999
EPS_ADAM    = 1e-8
WEIGHT_DECAY= 1e-4


def _relu(x: np.ndarray) -> np.ndarray:
    return np.maximum(0.0, x)


def _relu_grad(x: np.ndarray) -> np.ndarray:
    return (x > 0.0).astype(np.float32)


def _shapes() -> list[tuple]:
    """Return (W_shape, b_shape) for each layer."""
    return [
        ((H1, PAIR_FEAT), (H1,)),
        ((H2, H1),        (H2,)),
        ((1,  H2),        (1,)),
    ]


def _n_params() -> int:
    return sum(w[0] * w[1] + b[0] for w, b in _shapes())


def _unpack(v: np.ndarray):
    """Unpack flat param vector into [(W1,b1), (W2,b2), (W3,b3)]."""
    layers = []
    i = 0
    for (r, c), (d,) in _shapes():
        W = v[i:i + r*c].reshape(r, c); i += r*c
        b = v[i:i + d];                  i += d
        layers.append((W, b))
    return layers


def _pack(layers) -> np.ndarray:
    parts = []
    for W, b in layers:
        parts.append(W.ravel())
        parts.append(b)
    return np.concatenate(parts).astype(np.float32)


def forward(params: np.ndarray, X: np.ndarray) -> np.ndarray:
    """
    params : (n_params,)
    X      : (N, PAIR_FEAT)
    Returns: (N,) scores
    """
    layers = _unpack(params)
    h = X
    for i, (W, b) in enumerate(layers):
        h = h @ W.T + b
        if i < len(layers) - 1:
            h = _relu(h)
    return h.ravel()


def forward_and_grad(params: np.ndarray, X: np.ndarray, y_target: np.ndarray,
                     w_sample: np.ndarray | None = None) -> tuple[float, np.ndarray]:
    """
    MSE loss + L2 reg, returns (loss, grad_params).
    X         : (N, PAIR_FEAT)
    y_target  : (N,)  — 0 for expert choice, 1 for non-expert
    w_sample  : (N,)  optional per-sample weights
    """
    layers = _unpack(params)
    activations = [X]
    h = X
    pre_activations = []
    for i, (W, b) in enumerate(layers):
        z = h @ W.T + b
        pre_activations.append(z)
        if i < len(layers) - 1:
            h = _relu(z)
        else:
            h = z      # final linear
        activations.append(h)

    pred = h.ravel()
    residuals = pred - y_target.astype(np.float32)
    if w_sample is not None:
        residuals = residuals * w_sample.astype(np.float32)
    N = max(1, len(X))
    loss = float(0.5 * np.mean(residuals ** 2))

    # Backward
    d = residuals / N   # (N,) if final layer output is (N,1) we need shape right
    d = d.reshape(-1, 1)

    grads = []
    for i in range(len(layers) - 1, -1, -1):
        W, b = layers[i]
        z = pre_activations[i]
        a_prev = activations[i]
        if i < len(layers) - 1:
            d = d * _relu_grad(z)
        dW = d.T @ a_prev / N
        db = d.mean(axis=0)
        # L2 reg on weights
        dW += WEIGHT_DECAY * W
        grads.insert(0, (dW, db))
        d = d @ W

    # L2 reg loss term
    l2 = WEIGHT_DECAY * 0.5 * sum(float(np.sum(W**2)) for W, b in layers)
    loss += l2

    grad_flat = _pack(grads)
    return loss, grad_flat


class PolicyNet:
    """
    Lightweight numpy MLP for task preference scoring.

    Scoring convention: lower score = more preferred (like a cost).
    The scheduler uses: total_cost = dist_cost + lambda_net * policy_score(agent, task)
    """

    def __init__(self, params: np.ndarray | None = None, seed: int = 42):
        rng = np.random.default_rng(seed)
        if params is not None:
            self.params = params.astype(np.float32)
        else:
            # Xavier-like init
            parts = []
            for (r, c), (d,) in _shapes():
                std = np.sqrt(2.0 / (r + c))
                parts.append(rng.standard_normal(r * c).astype(np.float32) * std)
                parts.append(np.zeros(d, dtype=np.float32))
            self.params = np.concatenate(parts)

        # Adam state
        self._m = np.zeros_like(self.params)
        self._v = np.zeros_like(self.params)
        self._t = 0

    # ── inference ──────────────────────────────────────────────────────────────
    def score(self, X: np.ndarray) -> np.ndarray:
        """X: (N, PAIR_FEAT) -> scores (N,)"""
        return forward(self.params, X.astype(np.float32))

    # ── training ───────────────────────────────────────────────────────────────
    def step(self, X: np.ndarray, y: np.ndarray,
             w: np.ndarray | None = None) -> float:
        """One mini-batch Adam step. Returns loss."""
        loss, grad = forward_and_grad(self.params, X, y, w)
        self._t += 1
        self._m = BETA1 * self._m + (1 - BETA1) * grad
        self._v = BETA2 * self._v + (1 - BETA2) * grad ** 2
        m_hat = self._m / (1 - BETA1 ** self._t)
        v_hat = self._v / (1 - BETA2 ** self._t)
        self.params -= LR * m_hat / (np.sqrt(v_hat) + EPS_ADAM)
        return loss

    # ── serialization ──────────────────────────────────────────────────────────
    def save(self, path: str):
        np.save(path, self.params)

    @classmethod
    def load(cls, path: str) -> "PolicyNet":
        if path.endswith(".npy"):
            params = np.load(path)
        else:
            params = np.load(path + ".npy")
        return cls(params=params)

    @property
    def n_params(self) -> int:
        return len(self.params)


# ── quick smoke test ──────────────────────────────────────────────────────────
if __name__ == "__main__":
    net = PolicyNet()
    print(f"n_params = {net.n_params}")
    X_dummy = np.random.randn(20, PAIR_FEAT).astype(np.float32)
    scores = net.score(X_dummy)
    print(f"scores shape: {scores.shape}  range [{scores.min():.3f}, {scores.max():.3f}]")
    # supervised step
    y_dummy = np.zeros(20, dtype=np.float32)
    loss = net.step(X_dummy, y_dummy)
    print(f"loss: {loss:.4f}  OK")
