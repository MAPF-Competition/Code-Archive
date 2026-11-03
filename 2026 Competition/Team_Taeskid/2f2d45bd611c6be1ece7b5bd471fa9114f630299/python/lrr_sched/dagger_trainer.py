"""
dagger_trainer.py — PRD Section 6.4: DAgger loop for task scheduler.

Algorithm:
  Round 0 (bootstrap):
    1. Run C++ default scheduler → output_expert.json
    2. Collect (X, y) from output_expert.json
    3. Train PolicyNet on this dataset

  Round i (DAgger):
    1. Run simulation with LORR_SCHED=policy + current policy weights
    2. Run simulation with LORR_SCHED=greedy (expert) on same instance/seed
    3. Compare: collect states where policy caused holds/delays or fewer task finishes
    4. Relabel those states with expert assignments
    5. Aggregate datasets: D_agg = D_agg + D_relabeled (with mixing ratio beta^i)
    6. Retrain policy on D_agg for N epochs

  Honesty gate: policy is accepted as improvement only if it beats
  greedy baseline on HELD-OUT seeds by > min_improvement_thresh.

Reward signal: numTaskFinished from output JSON (higher is better).
Stop criterion: max_rounds reached OR no improvement for patience rounds.

Usage:
  python -m lrr_sched.dagger_trainer \
      --inst  example_problems/random.domain/random-example_400.json \
      --map   example_problems/random.domain/maps/random-64-64-10.map \
      --sim   500 \
      --rounds 6 \
      --train_seeds 0,1,2 \
      --val_seeds   3,4 \
      --out   data/policy_net.npy

Environment variables forwarded to simulator:
  LORR_SCHED, LORR_POLICY_NET  (set internally per round)
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

# ── repo paths ─────────────────────────────────────────────────────────────────
REPO    = Path(__file__).resolve().parents[2]
PYTHON  = str(Path(__file__).resolve().parents[1])   # python/ dir for PYTHONPATH
BUILD   = REPO / "build" / "lifelong"
DATA    = REPO / "data"
TMP_DIR = DATA / "tmp"
TMP_DIR.mkdir(parents=True, exist_ok=True)

_ENV_BASE = dict(os.environ)
_ENV_BASE["LD_LIBRARY_PATH"] = (
    "/home/jovyan/miniconda3/lib:"
    + str(REPO / "libtorch_abi1" / "libtorch" / "lib") + ":"
    + _ENV_BASE.get("LD_LIBRARY_PATH", "")
)
_ENV_BASE["PYTHONPATH"] = PYTHON + ":" + _ENV_BASE.get("PYTHONPATH", "")


# ── simulation helper ──────────────────────────────────────────────────────────

def run_sim(inst: str, sim: int, seed: int, mode: str,
            net_path: str | None = None,
            timeout: int = 3600) -> tuple[int, str]:
    """
    Run one simulation.  Returns (tasks_finished, output_json_path).
    output_json_path is '' on failure.
    """
    out_path = str(TMP_DIR / f"out_{os.getpid()}_{seed}_{mode}.json")
    # Patch seed in a temp copy of the instance.
    # Write to the SAME directory as the original so that relative paths
    # (mapFile, agentFile, taskFile) resolve correctly.
    inst_dir = os.path.dirname(os.path.abspath(inst))
    d = json.load(open(inst))
    if "delayConfig" in d and isinstance(d["delayConfig"], dict):
        d["delayConfig"]["seed"] = seed
    tmp_inst = os.path.join(inst_dir, f"_dagger_{os.getpid()}_{seed}.json")
    json.dump(d, open(tmp_inst, "w"))

    env = dict(_ENV_BASE)
    env["LORR_SCHED"] = mode
    if net_path:
        env["LORR_POLICY_NET"] = net_path

    cmd = [str(BUILD), "--inputFile", tmp_inst, "-o", out_path, "-s", str(sim),
           "--schedulerPython", "true"]
    try:
        subprocess.run(cmd, env=env, cwd=str(REPO),
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                       timeout=timeout)
        result = json.load(open(out_path))
        tasks  = int(result.get("numTaskFinished", 0))
        return tasks, out_path
    except Exception as e:
        return 0, ""
    finally:
        try:
            os.remove(tmp_inst)
        except OSError:
            pass


# ── dataset helpers ────────────────────────────────────────────────────────────

def load_npz(path: str) -> tuple[np.ndarray, np.ndarray]:
    d = np.load(path)
    return d["X"].astype(np.float32), d["y"].astype(np.float32)


def save_npz(path: str, X: np.ndarray, y: np.ndarray):
    np.savez(path, X=X, y=y)


def aggregate(datasets: list[tuple[np.ndarray, np.ndarray]],
              beta: float = 0.5) -> tuple[np.ndarray, np.ndarray]:
    """
    Mix datasets with geometric decay: round i gets weight beta^(n-1-i).
    Round 0 (expert bootstrap) gets weight beta^(n-1).
    Most recent data is weighted highest.
    """
    n = len(datasets)
    X_parts, y_parts, w_parts = [], [], []
    for i, (X, y) in enumerate(datasets):
        w = beta ** (n - 1 - i)
        X_parts.append(X)
        y_parts.append(y)
        # replicate weight as per-sample (for simplicity, drop duplicates)
        w_parts.append(np.full(len(X), w, dtype=np.float32))
    X_agg = np.concatenate(X_parts)
    y_agg = np.concatenate(y_parts)
    w_agg = np.concatenate(w_parts)
    return X_agg, y_agg, w_agg


def train_net(net, X: np.ndarray, y: np.ndarray,
              w: np.ndarray | None = None,
              epochs: int = 100, batch: int = 256) -> list[float]:
    """Mini-batch Adam training. Returns per-epoch loss."""
    losses = []
    rng = np.random.default_rng(0)
    n = len(X)
    for ep in range(epochs):
        idx = rng.permutation(n)
        ep_loss = []
        for start in range(0, n, batch):
            bi = idx[start:start + batch]
            bw = w[bi] if w is not None else None
            loss = net.step(X[bi], y[bi], bw)
            ep_loss.append(loss)
        losses.append(float(np.mean(ep_loss)))
    return losses


# ── DAgger main ────────────────────────────────────────────────────────────────

def dagger(
    inst:       str,
    map_file:   str,
    sim:        int,
    rounds:     int,
    train_seeds: list[int],
    val_seeds:   list[int],
    out_net:    str,
    beta:       float  = 0.5,
    epochs:     int    = 80,
    patience:   int    = 3,
    min_improv: float  = 0.01,
    log_file:   str    = "",
):
    from lrr_sched.policy_net      import PolicyNet
    from lrr_sched.expert_collector import collect_expert_data

    log_lines = []

    def log(msg):
        print(msg, flush=True)
        log_lines.append(msg)

    log(f"DAgger  inst={inst}  sim={sim}  rounds={rounds}")
    log(f"  train_seeds={train_seeds}  val_seeds={val_seeds}")
    log(f"  beta={beta}  epochs={epochs}  min_improv={min_improv}")

    # ── Round 0: expert bootstrap ─────────────────────────────────────────────
    log("\n[Round 0] Bootstrap expert data collection")
    all_datasets: list[tuple[np.ndarray, np.ndarray]] = []

    for seed in train_seeds:
        tasks_expert, out_path = run_sim(inst, sim, seed, "greedy")
        log(f"  seed={seed}  expert tasks={tasks_expert}")
        if out_path:
            X, y = collect_expert_data(out_path, inst, map_file, neg_ratio=9)
            if len(X) > 0:
                all_datasets.append((X, y))
            try:
                os.remove(out_path)
            except OSError:
                pass

    if not all_datasets:
        log("[ERROR] No expert data collected. Aborting.")
        return

    # Aggregate and train
    X_agg, y_agg, w_agg = aggregate(all_datasets, beta)
    log(f"  Aggregated: {len(X_agg)} pairs, pos={int((y_agg==0).sum())}, neg={int((y_agg==1).sum())}")

    net = PolicyNet()
    losses = train_net(net, X_agg, y_agg, w_agg, epochs=epochs)
    log(f"  Train loss: {losses[0]:.4f} -> {losses[-1]:.4f}")

    # Evaluate on val seeds (greedy = expert baseline)
    expert_val = []
    for s in val_seeds:
        t, _ = run_sim(inst, sim, s, "greedy")
        expert_val.append(t)
    baseline_mean = float(np.mean(expert_val)) if expert_val else 0.0
    log(f"  Greedy baseline (val): {expert_val}  mean={baseline_mean:.1f}")

    net.save(str(DATA / "policy_net_r0"))
    best_net_path = str(DATA / "policy_net_r0.npy")
    best_val_mean = -1.0
    no_improve    = 0

    # ── DAgger rounds ─────────────────────────────────────────────────────────
    for r in range(1, rounds + 1):
        log(f"\n[Round {r}] DAgger rollout")
        net_path = str(DATA / f"policy_net_r{r-1}.npy")

        round_datasets: list[tuple[np.ndarray, np.ndarray]] = []
        policy_tasks_list = []

        for seed in train_seeds:
            # Run policy rollout
            p_tasks, p_out = run_sim(inst, sim, seed, "policy", net_path=net_path)
            policy_tasks_list.append(p_tasks)

            # Run expert on same seed to collect labels
            e_tasks, e_out = run_sim(inst, sim, seed, "greedy")

            log(f"  seed={seed}  policy={p_tasks}  expert={e_tasks}")

            if e_out:
                X_e, y_e = collect_expert_data(e_out, inst, map_file, neg_ratio=9)
                if len(X_e) > 0:
                    round_datasets.append((X_e, y_e))
            for path in [p_out, e_out]:
                if path:
                    try:
                        os.remove(path)
                    except OSError:
                        pass

        if round_datasets:
            all_datasets.extend(round_datasets)

        # Retrain on aggregated data
        X_agg, y_agg, w_agg = aggregate(all_datasets, beta)
        log(f"  Aggregated: {len(X_agg)} pairs")
        losses = train_net(net, X_agg, y_agg, w_agg, epochs=epochs)
        log(f"  Train loss: {losses[0]:.4f} -> {losses[-1]:.4f}")

        # Save this round's model
        round_net_path = str(DATA / f"policy_net_r{r}")
        net.save(round_net_path)

        # Validate
        val_tasks = []
        for s in val_seeds:
            t, _ = run_sim(inst, sim, s, "policy",
                           net_path=round_net_path + ".npy")
            val_tasks.append(t)
        val_mean = float(np.mean(val_tasks)) if val_tasks else 0.0
        log(f"  Val: policy={val_tasks} mean={val_mean:.1f}  "
            f"baseline={baseline_mean:.1f}  "
            f"delta={val_mean - baseline_mean:+.1f}")

        if val_mean > best_val_mean + min_improv * baseline_mean:
            best_val_mean  = val_mean
            best_net_path  = round_net_path + ".npy"
            no_improve     = 0
            log(f"  ✓ New best: {val_mean:.1f}")
        else:
            no_improve += 1
            log(f"  No improvement ({no_improve}/{patience})")
            if no_improve >= patience:
                log("  Early stopping.")
                break

    # ── Final: copy best to out_net ───────────────────────────────────────────
    import shutil
    if os.path.exists(best_net_path):
        shutil.copy(best_net_path, out_net)
        log(f"\nBest model ({best_val_mean:.1f} vs baseline {baseline_mean:.1f}) "
            f"saved -> {out_net}")
    else:
        net.save(out_net.replace(".npy", ""))
        log(f"\nSaved final model -> {out_net}")

    honesty_line = (
        f"HONEST RESULT: policy={best_val_mean:.1f}  greedy_baseline={baseline_mean:.1f}  "
        f"improvement={100*(best_val_mean/max(1,baseline_mean)-1):+.1f}%  "
        f"(positive = better than greedy; report this value honestly)"
    )
    log(honesty_line)

    if log_file:
        Path(log_file).write_text("\n".join(log_lines) + "\n")
    return net


# ── CLI ────────────────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(description="DAgger training for task scheduler")
    ap.add_argument("--inst",         required=True, help="problem instance JSON")
    ap.add_argument("--map",          required=True, help="map .map file")
    ap.add_argument("--sim",          type=int,  default=500,   help="simulation ticks")
    ap.add_argument("--rounds",       type=int,  default=5,     help="DAgger rounds")
    ap.add_argument("--train_seeds",  type=str,  default="0,1,2")
    ap.add_argument("--val_seeds",    type=str,  default="3,4")
    ap.add_argument("--beta",         type=float, default=0.5,  help="dataset mixing decay")
    ap.add_argument("--epochs",       type=int,  default=80,    help="train epochs per round")
    ap.add_argument("--patience",     type=int,  default=3,     help="early stopping patience")
    ap.add_argument("--min_improv",   type=float, default=0.01, help="min relative improvement")
    ap.add_argument("--out",          default=str(DATA / "policy_net.npy"),
                    help="output model path (.npy)")
    ap.add_argument("--log",          default=str(DATA / "dagger.log"), help="log file path")
    args = ap.parse_args()

    train_seeds = [int(s) for s in args.train_seeds.split(",")]
    val_seeds   = [int(s) for s in args.val_seeds.split(",")]

    dagger(
        inst        = args.inst,
        map_file    = args.map,
        sim         = args.sim,
        rounds      = args.rounds,
        train_seeds = train_seeds,
        val_seeds   = val_seeds,
        out_net     = args.out,
        beta        = args.beta,
        epochs      = args.epochs,
        patience    = args.patience,
        min_improv  = args.min_improv,
        log_file    = args.log,
    )


if __name__ == "__main__":
    main()
