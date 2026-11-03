#!/usr/bin/env python3
"""
Phase 2A: Offline success model for improved_at_20 prediction.

Usage:
    python3 scripts/train_success_model.py /tmp/dataset_v1_*.txt

Reads EVLOG + EVOUT from benchmark logs.
Trains logistic regression on applied candidates.
Evaluates: AUC, PR-AUC, Brier, calibration, per-template precision/recall.
"""

import sys
import os
import numpy as np
from collections import defaultdict

# ============================================================
# 1. Parse EVLOG + EVOUT from log files
# ============================================================

def parse_logs(paths):
    """Parse EVLOG and EVOUT from one or more log files.
    Returns (evlog_dict, evout_dict) keyed by record_id."""
    evlog = {}  # rid -> fields
    evout = {}  # rid -> fields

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

    for file_idx, path in enumerate(paths):
        prefix = f"f{file_idx}_"  # prefix to avoid rid collision across runs
        with open(path) as f:
            for line in f:
                if line.startswith("EVLOG\t"):
                    parts = line.rstrip("\n").split("\t")
                    if len(parts) == 27:
                        rid = prefix + parts[1]
                        rec = dict(zip(EVLOG_FIELDS, parts))
                        rec["_rid"] = rid
                        rec["_file_idx"] = file_idx
                        evlog[rid] = rec
                elif line.startswith("EVOUT\t"):
                    parts = line.rstrip("\n").split("\t")
                    if len(parts) == 11 and parts[1].lstrip("-").isdigit():
                        rid = prefix + parts[1]
                        rec = dict(zip(EVOUT_FIELDS, parts))
                        rec["_rid"] = rid
                        rec["_file_idx"] = file_idx
                        evout[rid] = rec
    return evlog, evout


def build_dataset(evlog, evout):
    """Join EVLOG (applied=1) with EVOUT on record_id.
    Returns feature matrix X, label vector y, and metadata."""

    FEATURES = [
        "blocker_degree", "blocker_stall", "at_intersection",
        "corridor_id_flag", "is_mouth", "n_free", "n_stalled_1hop",
        "n_stalled_2hop", "n_moving_1hop", "local_flow_sum",
        "heuristic_score", "static_h", "race_risk",
        "target_degree", "target_corridor_flag"
    ]

    rows = []
    labels = []
    meta = []

    for rid, ev in evlog.items():
        if ev["applied"] != "1":
            continue
        if rid not in evout:
            continue

        out = evout[rid]
        file_idx = ev.get("_file_idx", 0)

        # Features
        cor_id = int(ev["corridor_id"])
        tgt_cor = int(ev["target_corridor"])
        row = [
            int(ev["blocker_degree"]),
            int(ev["blocker_stall"]),
            int(ev["at_intersection"]),
            1 if cor_id >= 0 else 0,
            int(ev["is_mouth"]),
            int(ev["n_free"]),
            int(ev["n_stalled_1hop"]),
            int(ev["n_stalled_2hop"]),
            int(ev["n_moving_1hop"]),
            float(ev["local_flow_sum"]),
            float(ev["heuristic_score"]),
            int(ev["static_h"]),
            int(ev["race_risk"]),
            int(ev["target_degree"]),
            1 if tgt_cor >= 0 else 0,
        ]

        # Label
        label = int(out["improved_20"])

        rows.append(row)
        labels.append(label)
        meta.append({
            "record_id": rid,
            "template": ev["template"],
            "context_id": ev["context_id"],
            "file_idx": file_idx,
        })

    X = np.array(rows, dtype=np.float32)
    y = np.array(labels, dtype=np.int32)

    return X, y, meta, FEATURES


# ============================================================
# 2. Train and evaluate
# ============================================================

def logistic_regression_train(X_train, y_train):
    """Simple logistic regression with L2 regularization.
    No sklearn dependency — pure numpy implementation."""
    n, d = X_train.shape
    # Standardize
    mu = X_train.mean(axis=0)
    std = X_train.std(axis=0) + 1e-8
    X_norm = (X_train - mu) / std

    # Add bias
    X_b = np.hstack([X_norm, np.ones((n, 1))])
    w = np.zeros(d + 1)

    lr = 0.1
    lam = 0.01
    for epoch in range(500):
        z = X_b @ w
        p = 1 / (1 + np.exp(-np.clip(z, -30, 30)))
        grad = X_b.T @ (p - y_train) / n + lam * w
        w -= lr * grad

    return w, mu, std


def predict_proba(X, w, mu, std):
    X_norm = (X - mu) / std
    X_b = np.hstack([X_norm, np.ones((X.shape[0], 1))])
    z = X_b @ w
    return 1 / (1 + np.exp(-np.clip(z, -30, 30)))


def roc_auc(y_true, y_score):
    """Compute ROC AUC without sklearn."""
    pairs = sorted(zip(y_score, y_true), reverse=True)
    n_pos = sum(y_true)
    n_neg = len(y_true) - n_pos
    if n_pos == 0 or n_neg == 0:
        return 0.5
    tp = 0
    auc = 0.0
    for score, label in pairs:
        if label == 1:
            tp += 1
        else:
            auc += tp
    return auc / (n_pos * n_neg)


def brier_score(y_true, y_prob):
    return np.mean((y_prob - y_true) ** 2)


def pr_auc(y_true, y_score):
    """Approximate PR AUC."""
    pairs = sorted(zip(y_score, y_true), reverse=True)
    tp = 0
    precisions = []
    recalls = []
    n_pos = sum(y_true)
    if n_pos == 0:
        return 0.0
    for i, (s, l) in enumerate(pairs):
        if l == 1:
            tp += 1
        precisions.append(tp / (i + 1))
        recalls.append(tp / n_pos)
    # Trapezoidal integration
    auc = 0.0
    for i in range(1, len(recalls)):
        auc += (recalls[i] - recalls[i-1]) * (precisions[i] + precisions[i-1]) / 2
    return auc


# ============================================================
# 3. Main
# ============================================================

def main():
    if len(sys.argv) < 2:
        print(f"Usage: {sys.argv[0]} <log_file1> [log_file2] ...")
        sys.exit(1)

    paths = sys.argv[1:]
    print(f"Loading {len(paths)} log files...")

    evlog, evout = parse_logs(paths)
    print(f"EVLOG: {len(evlog)}, EVOUT: {len(evout)}")

    X, y, meta, feature_names = build_dataset(evlog, evout)
    print(f"Dataset: {len(y)} examples, {sum(y)} positive ({100*sum(y)/len(y):.0f}%)")
    print(f"Features: {len(feature_names)}")

    if len(y) < 50:
        print("Too few examples. Need at least 50.")
        sys.exit(1)

    # Split by file_idx (run/seed level, no leakage)
    file_idxs = np.array([m["file_idx"] for m in meta])
    unique_files = sorted(set(file_idxs))
    n_files = len(unique_files)
    print(f"Unique files/runs: {n_files}")

    # train: files 0-2, val: file 3, test: file 4
    train_files = set(unique_files[:max(1, int(n_files * 0.6))])
    val_files = set(unique_files[int(n_files * 0.6):int(n_files * 0.8)])
    test_files = set(unique_files[int(n_files * 0.8):])
    if not test_files:
        test_files = {unique_files[-1]}
        val_files = val_files - test_files

    train_mask = np.array([f in train_files for f in file_idxs])
    val_mask = np.array([f in val_files for f in file_idxs])
    test_mask = np.array([f in test_files for f in file_idxs])

    X_train, y_train = X[train_mask], y[train_mask]
    X_val, y_val = X[val_mask], y[val_mask]
    X_test, y_test = X[test_mask], y[test_mask]

    print(f"Split: train={len(y_train)} val={len(y_val)} test={len(y_test)}")

    if len(y_train) < 20 or len(y_test) < 10:
        print("Insufficient split sizes.")
        sys.exit(1)

    # Train
    w, mu, std = logistic_regression_train(X_train, y_train)

    # Evaluate
    for name, X_e, y_e in [("train", X_train, y_train), ("val", X_val, y_val), ("test", X_test, y_test)]:
        if len(y_e) == 0:
            continue
        p = predict_proba(X_e, w, mu, std)
        auc = roc_auc(y_e, p)
        pr = pr_auc(y_e, p)
        brier = brier_score(y_e, p)
        pred = (p > 0.5).astype(int)
        acc = np.mean(pred == y_e)
        print(f"\n{name}: n={len(y_e)}, pos={sum(y_e)} ({100*sum(y_e)/len(y_e):.0f}%)")
        print(f"  AUC={auc:.3f} PR-AUC={pr:.3f} Brier={brier:.3f} Acc={acc:.3f}")

    # Feature importance (absolute weight)
    print(f"\nFeature importance (|weight|):")
    w_features = w[:-1]  # exclude bias
    importance = np.abs(w_features) / (std + 1e-8)
    order = np.argsort(-importance)
    for i in order[:10]:
        print(f"  {feature_names[i]:25s} |w|={importance[i]:.3f} w={w_features[i]:.3f}")

    # Per-template breakdown
    templates = [m["template"] for m in meta]
    print(f"\nPer-template (test set):")
    for tmpl in sorted(set(templates)):
        tmask = np.array([templates[i] == tmpl for i in range(len(meta))])[test_mask[:len(meta)]]
        if sum(tmask) < 5:
            continue
        y_t = y_test[tmask[:len(y_test)]]
        p_t = predict_proba(X_test[tmask[:len(y_test)]], w, mu, std)
        pred_t = (p_t > 0.5).astype(int)
        tp = sum((pred_t == 1) & (y_t == 1))
        fp = sum((pred_t == 1) & (y_t == 0))
        fn = sum((pred_t == 0) & (y_t == 1))
        prec = tp / max(1, tp + fp)
        rec = tp / max(1, tp + fn)
        print(f"  {tmpl}: n={len(y_t)} prec={prec:.2f} rec={rec:.2f}")

    # Calibration: binned
    print(f"\nCalibration (test):")
    p_test = predict_proba(X_test, w, mu, std)
    bins = [0, 0.2, 0.4, 0.6, 0.8, 1.0]
    for i in range(len(bins) - 1):
        mask = (p_test >= bins[i]) & (p_test < bins[i+1])
        if sum(mask) > 0:
            print(f"  pred [{bins[i]:.1f}-{bins[i+1]:.1f}): n={sum(mask)} actual={y_test[mask].mean():.2f}")

    # Baseline comparison: majority class
    majority = max(sum(y_test), len(y_test) - sum(y_test)) / len(y_test)
    print(f"\nBaseline (majority class): {majority:.3f}")
    print(f"Model test AUC: {roc_auc(y_test, p_test):.3f}")


if __name__ == "__main__":
    main()
