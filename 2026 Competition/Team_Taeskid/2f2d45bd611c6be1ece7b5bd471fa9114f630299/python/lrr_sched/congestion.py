"""
congestion.py — coarse zone congestion features + tiny predictor.

Idea: divide the map into a coarse ZxZ grid of zones. The congestion model takes
the current per-zone agent-density grid and predicts a per-zone "congestion cost"
(expected extra delay if more agents are routed through that zone). The scheduler
adds lambda * predicted_congestion[zone(task_destination)] to the assignment cost,
discouraging it from piling agents into already-busy zones.

The model is intentionally tiny (1x1 conv / MLP over the zone grid) so CPU
inference is well under the scheduler time budget. If torch or the weights are
unavailable, the scheduler simply skips the congestion term (distance-only).
"""
from __future__ import annotations

import numpy as np

ZONES = 8          # ZxZ coarse grid


def zone_of(loc, cols, rows, zones=ZONES):
    r, c = divmod(loc, cols)
    zr = min(zones - 1, r * zones // rows)
    zc = min(zones - 1, c * zones // cols)
    return zr * zones + zc


def occupancy_grid(locations, cols, rows, zones=ZONES):
    """Normalized per-zone agent count, shape (zones*zones,) float32."""
    g = np.zeros(zones * zones, dtype=np.float32)
    for loc in locations:
        g[zone_of(loc, cols, rows, zones)] += 1.0
    n = len(locations)
    if n > 0:
        g /= n
    return g


class CongestionModel:
    """Tiny MLP: occupancy grid (Z*Z) -> congestion cost per zone (Z*Z)."""

    def __init__(self, zones=ZONES, hidden=128):
        import torch
        import torch.nn as nn
        self.torch = torch
        d = zones * zones
        self.net = nn.Sequential(
            nn.Linear(d, hidden), nn.ReLU(),
            nn.Linear(hidden, hidden), nn.ReLU(),
            nn.Linear(hidden, d),
        )
        self.zones = zones

    def predict(self, occ_grid):
        t = self.torch
        with t.no_grad():
            x = t.from_numpy(occ_grid).float().unsqueeze(0)
            y = self.net(x).squeeze(0).numpy()
        return y                       # (Z*Z,) congestion cost per zone

    def save(self, path):
        self.torch.save({"state_dict": self.net.state_dict(), "zones": self.zones}, path)

    @classmethod
    def load(cls, path):
        import torch
        blob = torch.load(path, map_location="cpu")
        m = cls(zones=blob.get("zones", ZONES))
        m.net.load_state_dict(blob["state_dict"])
        m.net.eval()
        return m
