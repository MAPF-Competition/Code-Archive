#!/usr/bin/env python3
"""Phase ζ-4c: Train a learned successor scorer with reward-shaped fine-tuning.

Pipeline (chosen via --reward flag):

  bc:    Pure behavior cloning. Cross-entropy on chosen index.
         (Equivalent to ζ-2 baseline. Bound by teacher quality.)
  awr:   Advantage Weighted Regression on h_delta only (uses v1 dump).
         Loss = exp(advantage / β) × CE(chosen).
  multi: AWR with multi-objective reward (requires v2 dump):
         r = w_h * h_delta
           + w_action * action_class_bonus
           + w_task   * task_completed_bonus
           + w_future * (h_curr - agent_h_t1)
  multi_kl: multi reward + KL constraint to BC reference (PRIMAL2 style).

Architecture matches custom_planner/learned_scorer.h (20→32→16→1).

Run on remote:
    cd ~/LORR26_ekusiadadus
    python3 scripts/train_scorer.py \\
        --input results/lscorer_dump.bin \\
        --output results/learned_scorer_v2.txt \\
        --reward multi_kl \\
        --warm-start results/learned_scorer_v1.txt \\
        --epochs 10 --batch-size 2048 --lr 1e-4 \\
        --beta 0.5 --kl-alpha 0.1 \\
        --max-records 1000000
"""

import argparse
import os
import sys
import time

import numpy as np


# ----- Hyperparameters tied to C++ LearnedScorer -----
N_FEATURES = 20
HIDDEN_1 = 32
HIDDEN_2 = 16
N_OUTPUT = 1
MAX_SUCC = 5

# v1 record: 16 + 5*20*4 = 416
# v2 record: 416 + 8 = 424
RECORD_BYTES_V1 = 16 + MAX_SUCC * N_FEATURES * 4
RECORD_BYTES_V2 = RECORD_BYTES_V1 + 8


def parse_dump(path, max_records=None):
    """Memory-efficient parser. Returns dict with v1 + (optionally) v2 fields."""
    raw = np.fromfile(path, dtype=np.uint8)
    if len(raw) < 16:
        raise ValueError(f"file too small: {len(raw)} bytes")
    magic = raw[:8].tobytes()
    if magic == b"LSDUMP01":
        version = 1
        record_size = RECORD_BYTES_V1
    elif magic == b"LSDUMP02":
        version = 2
        record_size = RECORD_BYTES_V2
    else:
        raise ValueError(f"bad magic: {magic!r}")

    n_features = int(np.frombuffer(raw[8:12], dtype=np.int32)[0])
    max_succ = int(np.frombuffer(raw[12:16], dtype=np.int32)[0])
    if n_features != N_FEATURES or max_succ != MAX_SUCC:
        raise ValueError(
            f"shape mismatch: file has ({n_features},{max_succ}), "
            f"expected ({N_FEATURES},{MAX_SUCC})"
        )
    body = raw[16:]
    n_records = len(body) // record_size
    if max_records is not None:
        n_records = min(n_records, max_records)
    body = body[: n_records * record_size].reshape(n_records, record_size)
    metas = body[:, :16].view(np.int32).reshape(n_records, 4)
    feats = (
        body[:, 16:RECORD_BYTES_V1]
        .copy()
        .view(np.float32)
        .reshape(n_records, MAX_SUCC, N_FEATURES)
    )
    num_succs = metas[:, 3].astype(np.int64)
    chosen = metas[:, 2].astype(np.int64)
    result = {
        "version": version,
        "n_records": n_records,
        "features": feats,
        "num_succs": num_succs,
        "chosen": chosen,
    }
    if version == 2:
        outcome_block = body[:, RECORD_BYTES_V1 : RECORD_BYTES_V1 + 8]
        result["outcome_action"] = outcome_block[:, 0].astype(np.int8)
        result["task_completed"] = outcome_block[:, 1].astype(np.int8)
        result["agent_h_t1"] = (
            outcome_block[:, 2:4].copy().view(np.int16).reshape(n_records)
        )
    return result


def filter_invalid(d):
    """Drop records with invalid chosen index."""
    feats = d["features"]
    num_succs = d["num_succs"]
    chosen = d["chosen"]
    valid = (chosen >= 0) & (chosen < num_succs) & (num_succs > 0)
    n_before = len(chosen)
    feats = feats[valid]
    num_succs = num_succs[valid]
    chosen = chosen[valid]
    out = {
        "version": d["version"],
        "n_records": int(valid.sum()),
        "features": feats,
        "num_succs": num_succs,
        "chosen": chosen,
    }
    if d["version"] == 2:
        out["outcome_action"] = d["outcome_action"][valid]
        out["task_completed"] = d["task_completed"][valid]
        out["agent_h_t1"] = d["agent_h_t1"][valid]
    n_after = out["n_records"]
    print(f"filtered: {n_before:,} → {n_after:,} valid records")
    return out


def compute_advantages(d, mode, weights):
    """Compute per-decision advantage. Returns (advantage, valid_mask).

    advantage[i] = reward(chosen action) - mean(rewards over all successors)
    """
    n = d["n_records"]
    feats = d["features"]  # (n, MAX_SUCC, N_FEATURES)
    chosen = d["chosen"]

    # h_delta per successor: features[7] (h_curr) - features[6] (h_target)
    # shape (n, MAX_SUCC)
    h_curr = feats[:, 0, 7]  # h_curr is the same for all successors of one record
    h_target_all = feats[:, :, 6]  # (n, MAX_SUCC)
    h_delta_all = h_curr[:, None] - h_target_all  # (n, MAX_SUCC)

    # Mask out padded successors (num_succs[i] < MAX_SUCC).
    succ_idx = np.arange(MAX_SUCC)[None, :]  # (1, MAX_SUCC)
    valid_mask = succ_idx < d["num_succs"][:, None]  # (n, MAX_SUCC)

    if mode == "h_only":
        # Reward = h_delta only (same as v1 BC essentially)
        rewards_all = h_delta_all.copy()
    elif mode == "multi":
        # Multi-objective reward, but only the CHOSEN successor gets the
        # full reward (we observe outcome only for it). Non-chosen
        # successors get h_delta as a heuristic estimate.
        rewards_all = h_delta_all.astype(np.float32) * float(weights["w_h"])
        # The chosen successor gets additional terms from observed outcome
        if d["version"] == 2:
            outcome = d["outcome_action"]
            tc = d["task_completed"].astype(np.float32)
            ht1 = d["agent_h_t1"].astype(np.float32)
            # Action class bonus
            action_bonus = np.zeros(n, dtype=np.float32)
            action_bonus[outcome == 0] = float(weights["bonus_fw"])
            action_bonus[outcome == 1] = float(weights["bonus_rot"])
            action_bonus[outcome == 2] = float(weights["bonus_rot"])
            action_bonus[outcome == 3] = float(weights["bonus_w"])
            # Task completion bonus
            task_bonus = float(weights["w_task"]) * tc
            # Future h delta (true 1-step lookahead)
            future_delta = (h_curr - ht1).astype(np.float32) * float(weights["w_future"])
            extra = action_bonus + task_bonus + future_delta
            # Add to chosen
            for i in range(n):
                rewards_all[i, chosen[i]] += extra[i]
    else:
        raise ValueError(f"unknown reward mode: {mode}")

    # Mask invalid (set to large negative so they don't influence baseline)
    rewards_masked = np.where(valid_mask, rewards_all, 0.0)

    # Baseline: mean over valid successors per record
    sum_rewards = rewards_masked.sum(axis=1)  # (n,)
    n_valid = valid_mask.sum(axis=1)  # (n,)
    baseline = sum_rewards / np.maximum(n_valid, 1)

    # Advantage at chosen index
    chosen_rewards = rewards_all[np.arange(n), chosen]
    advantage = chosen_rewards - baseline
    return advantage.astype(np.float32), valid_mask


class Scorer:
    """Tiny MLP wrapper that mirrors learned_scorer.h layout for export."""

    def __init__(self, torch_module):
        self.module = torch_module

    @staticmethod
    def make(torch):
        import torch.nn as nn
        import torch.nn.functional as F

        class _Net(nn.Module):
            def __init__(self):
                super().__init__()
                self.l1 = nn.Linear(N_FEATURES, HIDDEN_1)
                self.l2 = nn.Linear(HIDDEN_1, HIDDEN_2)
                self.l3 = nn.Linear(HIDDEN_2, N_OUTPUT)

            def forward(self, x):
                h1 = F.relu(self.l1(x))
                h2 = F.relu(self.l2(h1))
                return self.l3(h2)

        return _Net()


def load_text_weights_into_module(module, path):
    """Load weights from a learned_scorer_v*.txt file into a Scorer module."""
    import torch
    with open(path) as fp:
        lines = fp.read().strip().split("\n")
    assert lines[0].startswith("LSCORER v1"), f"bad weights file: {lines[0]}"
    # Lines 1..6 alternate weight rows and bias rows.
    # l1 weight (HIDDEN_1*N_FEATURES), l1 bias (HIDDEN_1),
    # l2 weight (HIDDEN_2*HIDDEN_1), l2 bias (HIDDEN_2),
    # l3 weight (N_OUTPUT*HIDDEN_2), l3 bias (N_OUTPUT)
    def parse_line(s, expected_len):
        vals = [float(x) for x in s.split()]
        assert len(vals) == expected_len, (
            f"got {len(vals)} expected {expected_len}"
        )
        return vals

    w1 = parse_line(lines[1], HIDDEN_1 * N_FEATURES)
    b1 = parse_line(lines[2], HIDDEN_1)
    w2 = parse_line(lines[3], HIDDEN_2 * HIDDEN_1)
    b2 = parse_line(lines[4], HIDDEN_2)
    w3 = parse_line(lines[5], N_OUTPUT * HIDDEN_2)
    b3 = parse_line(lines[6], N_OUTPUT)

    with torch.no_grad():
        module.l1.weight.copy_(
            torch.tensor(w1, dtype=torch.float32).view(HIDDEN_1, N_FEATURES)
        )
        module.l1.bias.copy_(torch.tensor(b1, dtype=torch.float32))
        module.l2.weight.copy_(
            torch.tensor(w2, dtype=torch.float32).view(HIDDEN_2, HIDDEN_1)
        )
        module.l2.bias.copy_(torch.tensor(b2, dtype=torch.float32))
        module.l3.weight.copy_(
            torch.tensor(w3, dtype=torch.float32).view(N_OUTPUT, HIDDEN_2)
        )
        module.l3.bias.copy_(torch.tensor(b3, dtype=torch.float32))


def export_text_weights(module, path):
    """Save weights in the LSCORER v1 text format used by C++ inference."""
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w") as fp:
        fp.write("LSCORER v1\n")
        for name in ["l1", "l2", "l3"]:
            layer = getattr(module, name)
            w = layer.weight.detach().cpu().numpy().astype(np.float32).flatten()
            b = layer.bias.detach().cpu().numpy().astype(np.float32).flatten()
            fp.write(" ".join(f"{x:.7g}" for x in w) + "\n")
            fp.write(" ".join(f"{x:.7g}" for x in b) + "\n")


def train(args):
    import torch
    import torch.nn as nn
    import torch.nn.functional as F

    print(f"loading {args.input}...")
    t0 = time.time()
    d = parse_dump(args.input, args.max_records)
    print(f"  loaded in {time.time()-t0:.1f}s — {d['n_records']:,} records, "
          f"format v{d['version']}")
    if args.reward in ("multi", "multi_kl") and d["version"] != 2:
        raise ValueError(
            f"reward mode {args.reward} requires v2 dump but got v{d['version']}"
        )

    d = filter_invalid(d)

    weights = dict(
        w_h=args.w_h,
        w_task=args.w_task,
        w_future=args.w_future,
        bonus_fw=args.bonus_fw,
        bonus_rot=args.bonus_rot,
        bonus_w=args.bonus_w,
    )

    if args.reward in ("bc", "h_only"):
        adv_mode = "h_only"
    else:
        adv_mode = "multi"

    print(f"computing advantages (mode={adv_mode})...")
    advantages, valid_mask = compute_advantages(d, adv_mode, weights)
    print(
        f"  advantage stats: mean={advantages.mean():.4f} "
        f"std={advantages.std():.4f} min={advantages.min():.4f} "
        f"max={advantages.max():.4f}"
    )

    n = d["n_records"]
    val_n = int(n * args.val_split)
    perm = np.random.RandomState(0).permutation(n)
    feats = d["features"][perm]
    num_succs = d["num_succs"][perm]
    chosen = d["chosen"][perm]
    advantages = advantages[perm]

    val_feats = feats[:val_n]
    val_num_succs = num_succs[:val_n]
    val_chosen = chosen[:val_n]
    val_adv = advantages[:val_n]
    train_feats = feats[val_n:]
    train_num_succs = num_succs[val_n:]
    train_chosen = chosen[val_n:]
    train_adv = advantages[val_n:]
    print(f"train: {len(train_feats):,}, val: {len(val_feats):,}")

    # ----- Model -----
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"device: {device}")

    model = Scorer.make(torch).to(device)
    if args.warm_start:
        print(f"warm-starting from {args.warm_start}")
        load_text_weights_into_module(model, args.warm_start)
        # Move to device after loading
        model = model.to(device)

    # BC reference for KL constraint
    bc_ref = None
    if args.reward == "multi_kl":
        bc_ref = Scorer.make(torch).to(device)
        load_text_weights_into_module(bc_ref, args.warm_start or args.bc_ref)
        bc_ref = bc_ref.to(device)
        for p in bc_ref.parameters():
            p.requires_grad = False

    opt = torch.optim.Adam(model.parameters(), lr=args.lr, weight_decay=1e-5)

    def to_tensor(arr, dtype=None):
        t = torch.tensor(arr.tolist() if dtype == torch.int64 else arr.tolist())
        return t.to(device)

    train_feats_t = torch.tensor(train_feats.tolist(), device=device)
    train_num_succs_t = torch.tensor(train_num_succs.tolist(), device=device, dtype=torch.long)
    train_chosen_t = torch.tensor(train_chosen.tolist(), device=device, dtype=torch.long)
    train_adv_t = torch.tensor(train_adv.tolist(), device=device)
    val_feats_t = torch.tensor(val_feats.tolist(), device=device)
    val_num_succs_t = torch.tensor(val_num_succs.tolist(), device=device, dtype=torch.long)
    val_chosen_t = torch.tensor(val_chosen.tolist(), device=device, dtype=torch.long)
    val_adv_t = torch.tensor(val_adv.tolist(), device=device)

    def forward_logits(batch_feats, batch_num):
        scores = model(batch_feats).squeeze(-1)  # (B, MAX_SUCC)
        logits = -scores  # higher logit = better
        idx = torch.arange(MAX_SUCC, device=device).unsqueeze(0).expand_as(logits)
        mask = idx < batch_num.unsqueeze(1)
        logits = logits.masked_fill(~mask, -1e9)
        return logits

    def evaluate():
        model.eval()
        with torch.no_grad():
            losses = []
            corrects = 0
            total = 0
            B = args.batch_size
            for i in range(0, len(val_feats_t), B):
                bf = val_feats_t[i : i + B]
                bn = val_num_succs_t[i : i + B]
                bc_idx = val_chosen_t[i : i + B]
                logits = forward_logits(bf, bn)
                loss = F.cross_entropy(logits, bc_idx)
                losses.append(loss.item())
                pred = logits.argmax(dim=1)
                corrects += (pred == bc_idx).sum().item()
                total += len(bc_idx)
            mean_loss = float(np.mean(losses))
            acc = corrects / total
        model.train()
        return mean_loss, acc

    print(f"starting training (reward={args.reward}, beta={args.beta}, "
          f"kl_alpha={args.kl_alpha})...")
    n_train = len(train_feats_t)
    B = args.batch_size
    for epoch in range(args.epochs):
        t_start = time.time()
        perm_t = torch.randperm(n_train, device=device)
        train_loss = 0.0
        train_steps = 0
        for i in range(0, n_train, B):
            idx = perm_t[i : i + B]
            bf = train_feats_t[idx]
            bn = train_num_succs_t[idx]
            bc_idx = train_chosen_t[idx]
            badv = train_adv_t[idx]
            logits = forward_logits(bf, bn)
            ce = F.cross_entropy(logits, bc_idx, reduction="none")  # (B,)

            if args.reward == "bc":
                loss = ce.mean()
            else:
                # AWR weight: exp(advantage / beta), clipped for stability
                w = torch.exp(badv / max(args.beta, 1e-3))
                w = torch.clamp(w, max=20.0)
                loss = (w * ce).mean()

            if args.reward == "multi_kl" and bc_ref is not None:
                with torch.no_grad():
                    bc_logits = -bc_ref(bf).squeeze(-1)
                    idx_arr = torch.arange(MAX_SUCC, device=device).unsqueeze(0).expand_as(bc_logits)
                    bc_logits = bc_logits.masked_fill(~(idx_arr < bn.unsqueeze(1)), -1e9)
                    bc_logp = F.log_softmax(bc_logits, dim=1)
                logp = F.log_softmax(logits, dim=1)
                # Forward KL: sum_a P_bc(a) * (log P_bc(a) - log P(a))
                # Implementation as KL(bc_p || p) using kl_div with input=log_p, target=log_bc_p
                kl = F.kl_div(logp, bc_logp, reduction="batchmean", log_target=True)
                loss = loss + args.kl_alpha * kl

            opt.zero_grad()
            loss.backward()
            opt.step()
            train_loss += loss.item()
            train_steps += 1
        train_loss /= max(1, train_steps)
        val_loss, val_acc = evaluate()
        print(
            f"epoch {epoch+1:2d}/{args.epochs} "
            f"train_loss={train_loss:.4f} val_loss={val_loss:.4f} "
            f"val_acc={val_acc*100:.2f}% "
            f"({time.time()-t_start:.1f}s)"
        )

    print(f"exporting weights to {args.output}...")
    export_text_weights(model, args.output)
    print(f"done. final val_acc={val_acc*100:.2f}%")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--input", required=True, help="path to lscorer_dump.bin")
    p.add_argument("--output", required=True, help="path to weights .txt file")
    p.add_argument("--reward", default="bc",
                   choices=["bc", "h_only", "multi", "multi_kl"],
                   help="training mode")
    p.add_argument("--warm-start", default=None,
                   help="path to BC weights to warm-start from")
    p.add_argument("--bc-ref", default=None,
                   help="path to BC weights for KL constraint reference (multi_kl)")
    p.add_argument("--epochs", type=int, default=10)
    p.add_argument("--batch-size", type=int, default=2048)
    p.add_argument("--lr", type=float, default=1e-4)
    p.add_argument("--val-split", type=float, default=0.1)
    p.add_argument("--max-records", type=int, default=1000000)
    p.add_argument("--beta", type=float, default=0.5,
                   help="AWR temperature (lower = harder filtering)")
    p.add_argument("--kl-alpha", type=float, default=0.1,
                   help="KL constraint weight (multi_kl mode)")
    # Reward weights (multi mode)
    p.add_argument("--w-h", type=float, default=1.0)
    p.add_argument("--w-task", type=float, default=5.0)
    p.add_argument("--w-future", type=float, default=0.8)
    p.add_argument("--bonus-fw", type=float, default=0.5)
    p.add_argument("--bonus-rot", type=float, default=-0.1)
    p.add_argument("--bonus-w", type=float, default=-0.5)
    args = p.parse_args()
    train(args)


if __name__ == "__main__":
    main()
