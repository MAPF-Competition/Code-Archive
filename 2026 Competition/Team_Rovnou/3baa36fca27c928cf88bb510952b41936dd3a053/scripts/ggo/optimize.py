"""GGO-G1 C3: CMA-ES over theta (256 tile mults + 1 lambda) -> guidance field.

Discipline (docs/GGO_G1_IMPL.md §3.3/§6):
  - coordinate-wise bounds: field [0.25,4.0] x256, lambda [0.0,2.0] (C2-B3).
    x0 = [1.0]*256 + [0.10] (template shape, lambda0 inside bound).
  - 3-way split (C1-B1/C1-M4): train (fixed CRN pool, reevaluated) -> search;
    validation (disjoint) -> pick x_best; holdout (disjoint 24) -> ONE go/no-go.
    Train fitness NEVER selects x_best.
  - infra failure (InfraError) -> retry, never recorded as fitness (C2-M2).
    behavioral collapse -> floor (evaluate.py).
  - checkpoint/resume: (es, gen, rng, cfg) atomic-pickled each gen (C2-M1).
CMA minimizes -mean_tasks.
"""
import argparse
import os
import pickle
import sys
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wformat            # noqa: E402
import expand_field       # noqa: E402
import evaluate           # noqa: E402

FIELD_DIM = expand_field.THETA_DIM  # 256
DIM = FIELD_DIM + 1                  # +lambda
LAM_LO, LAM_HI = 0.0, 2.0
FLD_LO, FLD_HI = expand_field.MULT_LO, expand_field.MULT_HI
MAX_INFRA_RETRY = 3


def delta_pct(value, baseline):
    """Percent delta vs baseline; zero baseline is non-informative, not fatal."""
    if baseline <= 0:
        return 0.0
    return (value / baseline - 1.0) * 100.0


def split_theta(x):
    """x (257) -> (field_theta 256, lambda_env hundredths)."""
    field = list(x[:FIELD_DIM])
    lam_env = int(round(float(x[FIELD_DIM]) * 100.0))  # [0,2.0] -> [0,200]
    return field, lam_env


def theta_to_w(x, template, rows, cols, cells, out_w):
    field_theta, _ = split_theta(x)
    field = expand_field.expand(template, rows, cols, field_theta)
    wformat.save_artifact(out_w, rows, cols, cells, field)


def eval_theta(x, cfg, seeds, tag, baselines=None, floors=None):
    """Evaluate one theta over `seeds`. Returns (-mean_tasks), the
    normalized multi-density score, or FLOOR. Retries InfraError up to
    MAX_INFRA_RETRY then penalizes; EngageError (a misengaged arm) is
    penalize-continue too (OF-0d fix: it used to propagate through
    future.result() and kill the whole generation loop).

    Single-problem cfg keeps the shipped fitness() path byte-for-byte
    (regression gate: single-density values unchanged). Multi-problem cfg
    scores via fitness_multi over the (density x seed) CRN grid, dividing
    by the paired per-density baselines (train-pool by default; validation/
    holdout callers pass their own pool's baselines)."""
    problems = cfg.get("problems") or [cfg["problem"]]
    if isinstance(problems, str):
        raise TypeError("cfg['problems'] must be a list, not a comma string")
    is_multi = len(problems) > 1
    out_w = os.path.join(cfg["workdir"], f"theta_{tag}.w")
    theta_to_w(x, cfg["template"], cfg["rows"], cfg["cols"], cfg["cells"], out_w)
    _, lam_env = split_theta(x)
    last = None
    for attempt in range(MAX_INFRA_RETRY):
        try:
            if is_multi:
                return evaluate.fitness_multi(
                    problems, seeds, cfg["workdir"],
                    ticks=cfg["ticks"], agents=cfg["agents"],
                    wfile=out_w, lam=lam_env, fwkeep=cfg["fwkeep"],
                    floors=floors if floors is not None else cfg.get("floors"),
                    baselines=(baselines if baselines is not None
                               else cfg.get("baselines")),
                    mem_cap_mb=cfg["mem_cap_mb"], tag=tag)
            return evaluate.fitness(
                problems[0], seeds, cfg["workdir"],
                ticks=cfg["ticks"], agents=cfg["agents"],
                wfile=out_w, lam=lam_env, fwkeep=cfg["fwkeep"],
                floor_tasks=cfg["floor_tasks"], mem_cap_mb=cfg["mem_cap_mb"],
                tag=tag)
        except evaluate.InfraError as e:
            last = e
        except evaluate.EngageError as e:
            # Misengaged arm: a real fitness would be meaningless and a raise
            # here kills the generation loop. Penalize and keep searching.
            print(f"  [engage] {tag} penalized: {e}", flush=True)
            return evaluate.FLOOR_FITNESS
    # persistent infra failure: penalize but keep search alive
    print(f"  [infra] {tag} failed {MAX_INFRA_RETRY}x: {last}", flush=True)
    return evaluate.FLOOR_FITNESS


def baseline_tasks(cfg, seeds, problem=None, dtag=""):
    """Incumbent (no static) mean tasks over seeds -> for gate + floor.
    `problem`/`dtag` parametrize the multi-density path (per-density
    baselines on the same CRN seed pool); defaults preserve the shipped
    single-problem behavior and output naming.

    A seed that exhausts its InfraError retries raises LOUDLY instead of
    silently contributing 0 to the mean (review MAJOR): the baseline is a
    frozen denominator, so one dropped holdout seed of 24 deflates it by
    23/24 and inflates that density's ratio by +4.35% -- enough to flip
    the >=+3% gate to a false PASS on its own."""
    total = 0
    prob = problem if problem is not None else cfg["problem"]
    for s in seeds:
        out = os.path.join(cfg["workdir"], f"base{dtag}_s{s}.json")
        last = None
        for _ in range(MAX_INFRA_RETRY):
            try:
                r = evaluate.run_one(prob, out, ticks=cfg["ticks"],
                                     agents=cfg["agents"], seed=s, wfile=None,
                                     mem_cap_mb=cfg["mem_cap_mb"])
                total += r["tasks"]
                last = None
                break
            except evaluate.InfraError as e:
                last = e
        if last is not None:
            raise evaluate.InfraError(
                f"baseline seed {s} ({prob}) failed {MAX_INFRA_RETRY}x: {last}")
    return total / len(seeds)


def baselines_multi(cfg, seeds, pool_tag):
    """Per-density incumbent means over the SAME (density, seed) CRN grid."""
    return [baseline_tasks(cfg, seeds, problem=p, dtag=f"_{pool_tag}_d{i}")
            for i, p in enumerate(cfg["problems"])]


def pool_floors(baselines):
    """Behavioral-collapse floors for a seed pool: 20% of its paired
    baseline means (the shipped single-density rule, per density)."""
    return [int(0.2 * b) for b in baselines]


def parse_problems_arg(problem, problems):
    """Resolve --problem/--problems into a non-empty list, loudly."""
    if problems is not None:
        out = [p for p in problems.split(",") if p]
        if not out:
            raise SystemExit(f"--problems {problems!r} contains no problem names")
        return out
    if not problem:
        raise SystemExit("--problem must be a non-empty problem name")
    return [problem]


def checkpoint(path, es, gen, cfg):
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        pickle.dump({"es": es, "gen": gen, "cfg_keys": sorted(cfg)}, f)
    os.replace(tmp, path)  # atomic


def load_checkpoint(path):
    with open(path, "rb") as f:
        return pickle.load(f)


def run(cfg):
    import cma
    os.makedirs(cfg["workdir"], exist_ok=True)
    ckpt = os.path.join(cfg["workdir"], "cma_checkpoint.pkl")
    # Warm-start (NOVEL_ARCHITECTURE_PROPOSALS 5.5): seed the CMA mean from a
    # cross-map transferred field (scripts/ggo/transfer.py) instead of the flat
    # 1.0 prior, so bos-like maps start from a same-structure field. The lambda
    # coordinate keeps its small default; CMA is free to overwrite either.
    warm = cfg.get("warm_start")
    if warm:
        if len(warm) != FIELD_DIM:
            raise ValueError(f"warm-start dim {len(warm)} != {FIELD_DIM}")
        x0 = [min(FLD_HI, max(FLD_LO, float(w))) for w in warm] + [0.10]
        print(f"[warm-start] seeded CMA mean from {FIELD_DIM}-d transfer field",
              flush=True)
    else:
        x0 = [1.0] * FIELD_DIM + [0.10]
    lo = [FLD_LO] * FIELD_DIM + [LAM_LO]
    hi = [FLD_HI] * FIELD_DIM + [LAM_HI]
    opts = {"bounds": [lo, hi], "popsize": cfg["popsize"], "seed": cfg["cma_seed"],
            "maxiter": cfg["gens"], "verb_disp": 1}
    if cfg.get("diagonal"):
        opts["CMA_diagonal"] = True  # O(n) covariance for 257-dim (C: high-dim)
    if os.path.exists(ckpt) and cfg["resume"]:
        st = load_checkpoint(ckpt)
        es, start_gen = st["es"], st["gen"]
        print(f"[resume] from gen {start_gen}", flush=True)
    else:
        es = cma.CMAEvolutionStrategy(x0, cfg["sigma0"], opts)
        start_gen = 0
    is_multi = len(cfg.get("problems") or [1]) > 1
    if is_multi:
        # Per-density paired baselines on the train CRN pool: the fixed
        # denominators of every train fitness. Floors are per density.
        cfg["baselines"] = baselines_multi(cfg, cfg["train_seeds"], "train")
        cfg["floors"] = pool_floors(cfg["baselines"])
        incumbent = 1.0  # normalized: the paired baseline ratio is 1 by construction
        print("[train incumbent] per-density means "
              + ", ".join(f"{p}={b:.1f}" for p, b in
                          zip(cfg["problems"], cfg["baselines"]))
              + f" (floors={cfg['floors']}, normalized incumbent=1.0)", flush=True)
    else:
        incumbent = baseline_tasks(cfg, cfg["train_seeds"])
        cfg["floor_tasks"] = int(0.2 * incumbent)  # collapse < 20% incumbent
        print(f"[train incumbent] {incumbent:.1f} tasks (floor={cfg['floor_tasks']})", flush=True)
    pool = ThreadPoolExecutor(max_workers=cfg["workers"])
    gen = start_gen
    archive = []  # (train_fit, x) across all gens for top-K validation (C1-B1)
    while not es.stop() and gen < cfg["gens"]:
        xs = es.ask()
        futs = [pool.submit(eval_theta, x, cfg, cfg["train_seeds"], f"g{gen}_{i}")
                for i, x in enumerate(xs)]
        fits = [f.result() for f in futs]
        es.tell(xs, fits)
        for x, ff in zip(xs, fits):
            if ff < evaluate.FLOOR_FITNESS:
                archive.append((ff, list(x)))
        best = -min(fits)
        gen += 1
        checkpoint(ckpt, es, gen, cfg)
        print(f"[gen {gen}] best_train={best:.1f} vs incumbent={incumbent:.1f} "
              f"({delta_pct(best, incumbent):+.1f}%)  sigma={es.sigma:.3f}", flush=True)
    # ---- validation: reevaluate top-K (by train fit) + mean on disjoint pool.
    # train fitness NEVER selects x_best directly (C1-B1/C1-M4). ----
    # Multi-density: validation/holdout use THEIR OWN pool's paired
    # baselines (a train-pool denominator on a disjoint seed pool would be
    # an unpaired ratio).
    val_baselines = baselines_multi(cfg, cfg["val_seeds"], "val") if is_multi else None
    val_floors = pool_floors(val_baselines) if is_multi else None
    archive.sort(key=lambda t: t[0])
    if not archive:
        # Every theta floored on every generation (e.g. a systemically
        # misengaged arm): validation/holdout would gate on garbage.
        raise SystemExit("no non-floored theta in the archive -- every "
                         "evaluation collapsed or misengaged; check the "
                         "[engage]/[infra] lines above")
    topk = [x for _, x in archive[:cfg.get("topk", 5)]]
    cands = topk + [list(es.mean)]
    val_scores = []
    for j, x in enumerate(cands):
        v = eval_theta(x, cfg, cfg["val_seeds"], f"val_{j}",
                       baselines=val_baselines, floors=val_floors)
        val_scores.append((-v, x))
        _, lam = split_theta(x)
        if is_multi:
            print(f"[validation cand {j}] ratio={-v:.4f} lambda_env={lam}", flush=True)
        else:
            print(f"[validation cand {j}] tasks={-v:.1f} lambda_env={lam}", flush=True)
    val_scores.sort(reverse=True)
    x_best = val_scores[0][1]
    val_incumbent = (1.0 if is_multi
                     else baseline_tasks(cfg, cfg["val_seeds"]))
    # ---- holdout: ONE go/no-go ----
    ho_baselines = baselines_multi(cfg, cfg["holdout_seeds"], "ho") if is_multi else None
    ho_static = -eval_theta(x_best, cfg, cfg["holdout_seeds"], "holdout",
                            baselines=ho_baselines,
                            floors=pool_floors(ho_baselines) if is_multi else None)
    ho_base = 1.0 if is_multi else baseline_tasks(cfg, cfg["holdout_seeds"])
    _, lam_star = split_theta(x_best)
    result = {
        "train_incumbent": incumbent,
        "val_best_tasks": val_scores[0][0], "val_incumbent": val_incumbent,
        "holdout_static": ho_static, "holdout_incumbent": ho_base,
        "holdout_delta_pct": delta_pct(ho_static, ho_base),
        "lambda_star_env": lam_star, "gens_run": gen,
    }
    if is_multi:
        result["problems"] = list(cfg["problems"])
        result["holdout_baselines"] = ho_baselines
    with open(os.path.join(cfg["workdir"], "result.pkl"), "wb") as f:
        pickle.dump(result, f)
    ho_fmt = ".4f" if is_multi else ".1f"
    print(f"\n=== GGO-G1 RESULT ===\n"
          f"holdout: static={ho_static:{ho_fmt}} incumbent={ho_base:{ho_fmt}} "
          f"delta={result['holdout_delta_pct']:+.1f}%  lambda*={lam_star}\n"
          f"GATE-G1 (>=+3% paired): {'PASS -> eval-server A/B' if result['holdout_delta_pct']>=3 else 'FAIL'}",
          flush=True)
    return result


def main():
    ap = argparse.ArgumentParser()
    group = ap.add_mutually_exclusive_group(required=True)
    group.add_argument("--problem",
                       help="single problem alias/path (shipped GGO-G1 path)")
    group.add_argument("--problems",
                       help="comma-separated density ladder (OF-0d multi-"
                            "density fitness), e.g. maze_100,maze_200,maze_333")
    ap.add_argument("--template", required=True)
    ap.add_argument("--workdir", required=True)
    ap.add_argument("--ticks", type=int, default=3000)
    ap.add_argument("--agents", type=int, default=0)
    ap.add_argument("--gens", type=int, default=100)
    ap.add_argument("--popsize", type=int, default=20)
    ap.add_argument("--sigma0", type=float, default=0.3)
    ap.add_argument("--workers", type=int, default=20)
    ap.add_argument("--cma-seed", type=int, default=1)
    ap.add_argument("--mem-cap-mb", type=int, default=1500)
    ap.add_argument("--train-seeds", default="1,2,3")
    ap.add_argument("--val-seeds", default="11,12,13,14,15,16,17,18")
    ap.add_argument("--holdout-seeds", default=",".join(str(i) for i in range(31, 55)))
    ap.add_argument("--no-resume", action="store_true")
    ap.add_argument("--diagonal", action="store_true", help="O(n) covariance for high-dim")
    ap.add_argument("--topk", type=int, default=5)
    ap.add_argument("--warm-start", default=None,
                    help="256-d transfer theta file (scripts/ggo/transfer.py) "
                         "used as the CMA initial mean instead of the flat prior")
    ap.add_argument("--fwkeep", choices=("on", "off"), default="on",
                    help="on=arm B (static field plus live FW), off=arm P "
                         "(static field replaces live FW)")
    a = ap.parse_args()
    rows, cols, cells, _, template = wformat.read_artifact(a.template)
    problems = parse_problems_arg(a.problem, a.problems)
    cfg = {
        "problem": problems[0], "problems": problems,
        "template": template, "rows": rows, "cols": cols,
        "cells": cells, "workdir": a.workdir, "ticks": a.ticks,
        "agents": a.agents or None, "gens": a.gens, "popsize": a.popsize,
        "sigma0": a.sigma0, "workers": a.workers, "cma_seed": a.cma_seed,
        "mem_cap_mb": a.mem_cap_mb, "resume": not a.no_resume,
        "diagonal": a.diagonal, "topk": a.topk,
        "fwkeep": a.fwkeep == "on",
        "warm_start": ([float(x) for x in open(a.warm_start).read().split()]
                       if a.warm_start else None),
        "train_seeds": [int(x) for x in a.train_seeds.split(",")],
        "val_seeds": [int(x) for x in a.val_seeds.split(",")],
        "holdout_seeds": [int(x) for x in a.holdout_seeds.split(",")],
        "floor_tasks": 0,
    }
    run(cfg)


if __name__ == "__main__":
    main()
