#!/usr/bin/env python3
"""
Phase 2A v2: Success model with gradient boosting.

Usage:
    python3 scripts/train_success_model_v2.py /tmp/dataset_v1_20seeds/run_*.txt

Trains logistic regression (baseline) and gradient boosting (decision tree ensemble).
Pure numpy + minimal tree implementation (no sklearn/lightgbm dependency).
"""

import sys
import os
import numpy as np
from collections import Counter

# ============================================================
# Parse (reused from v1)
# ============================================================

EVLOG_FIELDS = [
    "prefix", "record_id", "context_id", "timestep",
    "blocker_id", "blocker_loc", "blocker_goal", "blocker_degree",
    "blocker_stall", "at_intersection", "corridor_id", "is_mouth",
    "n_free", "n_stalled_1hop", "n_stalled_2hop", "n_moving_1hop",
    "local_flow_sum", "template", "target_cell", "target_degree",
    "target_corridor", "is_safe", "heuristic_score", "static_h",
    "race_risk", "applied", "reason_skip"
]
EVOUT_FIELDS = [
    "prefix", "record_id", "context_id", "blocker", "target",
    "moved_5", "moved_20", "improved_5", "improved_20",
    "release_gain_20", "refuge_occ_5"
]

def parse_logs(paths):
    evlog, evout = {}, {}
    for fi, path in enumerate(paths):
        pfx = f"f{fi}_"
        with open(path) as f:
            for line in f:
                if line.startswith("EVLOG\t"):
                    p = line.rstrip("\n").split("\t")
                    if len(p)==27:
                        rid = pfx + p[1]
                        evlog[rid] = dict(zip(EVLOG_FIELDS, p))
                        evlog[rid]["_file"] = fi
                elif line.startswith("EVOUT\t"):
                    p = line.rstrip("\n").split("\t")
                    if len(p)==11 and p[1].lstrip("-").isdigit():
                        rid = pfx + p[1]
                        evout[rid] = dict(zip(EVOUT_FIELDS, p))
                        evout[rid]["_file"] = fi
    return evlog, evout

FEATURE_NAMES = [
    "blocker_degree", "blocker_stall", "at_intersection",
    "in_corridor", "is_mouth", "n_free", "n_stalled_1hop",
    "n_stalled_2hop", "n_moving_1hop", "local_flow_sum",
    "heuristic_score", "static_h", "race_risk",
    "target_degree", "target_in_corridor",
]

def build_dataset(evlog, evout):
    X, y, files = [], [], []
    for rid, ev in evlog.items():
        if ev["applied"]!="1" or rid not in evout: continue
        out = evout[rid]
        X.append([
            int(ev["blocker_degree"]), int(ev["blocker_stall"]),
            int(ev["at_intersection"]),
            1 if int(ev["corridor_id"])>=0 else 0,
            int(ev["is_mouth"]),
            int(ev["n_free"]), int(ev["n_stalled_1hop"]),
            int(ev["n_stalled_2hop"]), int(ev["n_moving_1hop"]),
            float(ev["local_flow_sum"]), float(ev["heuristic_score"]),
            int(ev["static_h"]), int(ev["race_risk"]),
            int(ev["target_degree"]),
            1 if int(ev["target_corridor"])>=0 else 0,
        ])
        y.append(int(out["improved_20"]))
        files.append(ev["_file"])
    return np.array(X, dtype=np.float32), np.array(y), np.array(files)

# ============================================================
# Models
# ============================================================

def logistic_train(X, y, lr=0.1, lam=0.01, epochs=500):
    mu, std = X.mean(0), X.std(0)+1e-8
    Xn = np.hstack([(X-mu)/std, np.ones((len(X),1))])
    w = np.zeros(Xn.shape[1])
    for _ in range(epochs):
        p = 1/(1+np.exp(-np.clip(Xn@w,-30,30)))
        w -= lr*(Xn.T@(p-y)/len(y)+lam*w)
    return w, mu, std

def logistic_predict(X, w, mu, std):
    Xn = np.hstack([(X-mu)/std, np.ones((len(X),1))])
    return 1/(1+np.exp(-np.clip(Xn@w,-30,30)))

class DecisionStump:
    """Single split decision tree (weak learner for boosting)."""
    def __init__(self):
        self.feature = 0
        self.threshold = 0.0
        self.left_val = 0.0
        self.right_val = 0.0

    def fit(self, X, residuals, sample_weight=None):
        n, d = X.shape
        if sample_weight is None:
            sample_weight = np.ones(n)/n
        best_loss = float('inf')
        for feat in range(d):
            vals = np.unique(X[:, feat])
            if len(vals) > 20:
                vals = np.percentile(X[:, feat], np.linspace(0, 100, 20))
            for thr in vals:
                left = X[:, feat] <= thr
                right = ~left
                if left.sum()==0 or right.sum()==0: continue
                lv = np.average(residuals[left], weights=sample_weight[left])
                rv = np.average(residuals[right], weights=sample_weight[right])
                pred = np.where(left, lv, rv)
                loss = np.average((residuals - pred)**2, weights=sample_weight)
                if loss < best_loss:
                    best_loss = loss
                    self.feature = feat
                    self.threshold = thr
                    self.left_val = lv
                    self.right_val = rv

    def predict(self, X):
        return np.where(X[:, self.feature] <= self.threshold,
                        self.left_val, self.right_val)

class GradientBoosting:
    """Simple gradient boosting for binary classification (log loss)."""
    def __init__(self, n_estimators=100, learning_rate=0.1, max_depth=1):
        self.n_est = n_estimators
        self.lr = learning_rate
        self.trees = []
        self.init_pred = 0.0

    def fit(self, X, y):
        # Initialize with log-odds of positive class
        p_pos = y.mean()
        self.init_pred = np.log(p_pos / (1 - p_pos + 1e-10))
        F = np.full(len(y), self.init_pred)

        for i in range(self.n_est):
            p = 1 / (1 + np.exp(-np.clip(F, -30, 30)))
            residuals = y - p  # negative gradient of log loss
            tree = DecisionStump()
            tree.fit(X, residuals)
            self.trees.append(tree)
            F += self.lr * tree.predict(X)

    def predict_proba(self, X):
        F = np.full(len(X), self.init_pred)
        for tree in self.trees:
            F += self.lr * tree.predict(X)
        return 1 / (1 + np.exp(-np.clip(F, -30, 30)))

# ============================================================
# Metrics
# ============================================================

def roc_auc(y, s):
    pairs = sorted(zip(s, y), reverse=True)
    np_, nn = sum(y), len(y)-sum(y)
    if np_==0 or nn==0: return 0.5
    tp, auc = 0, 0.0
    for sc, lb in pairs:
        if lb==1: tp+=1
        else: auc+=tp
    return auc/(np_*nn)

def pr_auc(y, s):
    pairs = sorted(zip(s, y), reverse=True)
    tp, n_pos = 0, sum(y)
    if n_pos==0: return 0.0
    precs, recs = [], []
    for i,(sc,lb) in enumerate(pairs):
        if lb==1: tp+=1
        precs.append(tp/(i+1)); recs.append(tp/n_pos)
    a = 0.0
    for i in range(1, len(recs)):
        a += (recs[i]-recs[i-1])*(precs[i]+precs[i-1])/2
    return a

def brier(y, p): return np.mean((p-y)**2)

# ============================================================
# Main
# ============================================================

def main():
    paths = sys.argv[1:]
    if not paths:
        print(f"Usage: {sys.argv[0]} <log1> [log2] ..."); sys.exit(1)

    evlog, evout = parse_logs(paths)
    X, y, files = build_dataset(evlog, evout)
    print(f"Dataset: {len(y)} examples, {sum(y)} pos ({100*sum(y)/len(y):.0f}%), {len(set(files))} runs")

    # File-level split: train=0..59%, val=60..79%, test=80..100%
    uf = sorted(set(files))
    nf = len(uf)
    train_f = set(uf[:int(nf*0.6)])
    val_f = set(uf[int(nf*0.6):int(nf*0.8)])
    test_f = set(uf[int(nf*0.8):])
    if not test_f: test_f={uf[-1]}

    tr = np.array([f in train_f for f in files])
    va = np.array([f in val_f for f in files])
    te = np.array([f in test_f for f in files])

    print(f"Split: train={tr.sum()} val={va.sum()} test={te.sum()}")

    # 1. Logistic regression (baseline)
    w, mu, std = logistic_train(X[tr], y[tr])
    print(f"\n=== Logistic Regression ===")
    for name, mask in [("train",tr),("val",va),("test",te)]:
        if mask.sum()==0: continue
        p = logistic_predict(X[mask], w, mu, std)
        print(f"  {name}: n={mask.sum()} AUC={roc_auc(y[mask],p):.3f} PR={pr_auc(y[mask],p):.3f} Brier={brier(y[mask],p):.3f}")

    # 2. Gradient Boosting
    for n_est in [50, 100, 200]:
        gb = GradientBoosting(n_estimators=n_est, learning_rate=0.1)
        gb.fit(X[tr], y[tr])
        print(f"\n=== Gradient Boosting (n={n_est}) ===")
        for name, mask in [("train",tr),("val",va),("test",te)]:
            if mask.sum()==0: continue
            p = gb.predict_proba(X[mask])
            print(f"  {name}: n={mask.sum()} AUC={roc_auc(y[mask],p):.3f} PR={pr_auc(y[mask],p):.3f} Brier={brier(y[mask],p):.3f}")

        # Feature importance: count feature usage in trees
        feat_count = Counter()
        for tree in gb.trees:
            feat_count[tree.feature] += 1
        print(f"  Top features:")
        for fi, cnt in feat_count.most_common(5):
            print(f"    {FEATURE_NAMES[fi]:25s} splits={cnt}")

    # 3. Calibration of best model
    gb_best = GradientBoosting(n_estimators=100, learning_rate=0.1)
    gb_best.fit(X[tr], y[tr])
    p_test = gb_best.predict_proba(X[te])
    print(f"\n=== Calibration (GB n=100, test) ===")
    for lo, hi in [(0,0.2),(0.2,0.4),(0.4,0.6),(0.6,0.8),(0.8,1.0)]:
        m = (p_test>=lo)&(p_test<hi)
        if m.sum()>0:
            print(f"  [{lo:.1f}-{hi:.1f}): n={m.sum()} actual={y[te][m].mean():.2f}")

    # Baseline
    maj = max(sum(y[te]), len(y[te])-sum(y[te]))/len(y[te])
    print(f"\nMajority baseline: {maj:.3f}")
    print(f"GB100 test AUC: {roc_auc(y[te], p_test):.3f}")


if __name__ == "__main__":
    main()
