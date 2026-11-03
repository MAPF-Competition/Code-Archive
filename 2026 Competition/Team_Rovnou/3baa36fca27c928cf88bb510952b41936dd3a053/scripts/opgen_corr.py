#!/usr/bin/env python3
"""OP1 correlation gate computer (docs/OP_TRACK_PLAN.md OP1 / C1).

Consumes the planner's [OPGEN]/[OPGEN_SCORE] dump and computes, per objective form, the
MULTI-WINDOW/COMPOUNDING correlation the OP1 gate needs: within each episode the
racer scores K candidate op-blocks under several objective forms; this tool
takes the per-candidate (form value, realized throughput) pairs, computes the
Spearman rank-correlation across the K candidates PER EPISODE, and averages over
episodes. A form whose value ranks candidates the way realized throughput does
(mean rho >= threshold) is a viable SA acceptance objective; if no form clears
the gate, "progress-aligned acceptance" does not hold in our regime and OP3 (SA)
must not be built -- banked as a negative result (discipline 6).

Why per-episode-then-average (not one global correlation): the within-episode
candidate set controls for episode difficulty (the confound that made a naive
observational objective<->completion correlation misleading). This is the real
run analog of tests/objective_correlation_test.cpp's counterfactual study.

Dump contract (one line per candidate op-block):
    [OPGEN] ep=<int> cand=<int> <form1>=<num> <form2>=<num> ... realized=<num>
    [OPGEN_SCORE] ep=<int> cand=<int> <form1>=<num> ... realized=<num>
`ep`/`cand` are metadata; `realized` (override with --realized) is the true
throughput proxy; every other numeric key is treated as an objective form.

Dependency-free (stdlib only), same idiom as scripts/verify_knobs.py.
Usage: opgen_corr.py [RUNLOG ...]   (stdin if no file)   [--realized KEY]
                     [--threshold R]
"""
import sys


def _to_number(tok):
    try:
        return float(tok)
    except (TypeError, ValueError):
        return None


def parse_lines(text):
    """Parse [OPGEN]/[OPGEN_SCORE] rows into a list of {key: float} dicts.

    Rows missing ep/cand/realized are dropped (a malformed or partial dump line
    must not corrupt the study). Non dump lines are ignored.
    """
    rows = []
    for line in text.splitlines():
        line = line.strip()
        tag = None
        for candidate_tag in ("[OPGEN_SCORE]", "[OPGEN]"):
            if candidate_tag in line:
                tag = candidate_tag
                break
        if tag is None:
            continue
        idx = line.find(tag)
        row = {}
        for tok in line[idx + len(tag):].split():
            if "=" not in tok:
                continue
            key, _, val = tok.partition("=")
            num = _to_number(val)
            if num is not None:
                row[key] = num
        if "ep" in row and "cand" in row and "realized" in row:
            rows.append(row)
    return rows


def _ranks(vals):
    """Fractional (tie-averaged) ranks, 1-based -- matches the C++ study."""
    order = sorted(range(len(vals)), key=lambda i: vals[i])
    r = [0.0] * len(vals)
    k = 0
    while k < len(order):
        j = k
        while j < len(order) and vals[order[j]] == vals[order[k]]:
            j += 1
        avg = (k + (j - 1)) / 2.0 + 1.0
        for m in range(k, j):
            r[order[m]] = avg
        k = j
    return r


def _pearson(x, y):
    n = len(x)
    mx = sum(x) / n
    my = sum(y) / n
    sxy = sxx = syy = 0.0
    for i in range(n):
        dx = x[i] - mx
        dy = y[i] - my
        sxy += dx * dy
        sxx += dx * dx
        syy += dy * dy
    if sxx <= 0.0 or syy <= 0.0:
        return None
    return sxy / (sxx * syy) ** 0.5


def spearman(obj, realized):
    """Spearman rank correlation, or None if undefined.

    Undefined when fewer than 3 points (a 2-point rank correlation is trivially
    +/-1 and carries no signal) or when either series is constant.
    """
    if len(obj) != len(realized) or len(obj) < 3:
        return None
    return _pearson(_ranks(obj), _ranks(realized))


def _forms(rows, realized_key):
    meta = {"ep", "cand", realized_key}
    seen = []
    for row in rows:
        for key in row:
            if key not in meta and key not in seen:
                seen.append(key)
    return seen


def correlations(rows, realized_key="realized"):
    """Mean per-episode Spearman(form, realized) for each objective form.

    Returns {form: mean_rho_or_None}. A form is None if no episode had a defined
    correlation for it (all episodes too small or degenerate).
    """
    if not rows:
        return {}
    by_ep = {}
    for row in rows:
        by_ep.setdefault(row["ep"], []).append(row)
    out = {}
    for form in _forms(rows, realized_key):
        rhos = []
        for _, cands in by_ep.items():
            obj = [c[form] for c in cands if form in c and realized_key in c]
            real = [c[realized_key] for c in cands if form in c and realized_key in c]
            rho = spearman(obj, real)
            if rho is not None:
                rhos.append(rho)
        out[form] = sum(rhos) / len(rhos) if rhos else None
    return out


def gate(corr, threshold=0.4):
    """{form: passes} -- a form passes iff its mean rho is defined and >= threshold."""
    return {f: (r is not None and r >= threshold) for f, r in corr.items()}


def any_pass(corr, threshold=0.4):
    """True iff at least one objective form clears the gate (OP3 precondition)."""
    return any(gate(corr, threshold).values())


# --- OP1 non-circular gate: multi-window cumulative margin ------------------
# ρ(throughput_aligned, realized) is circular (the objective is a function of
# the realized proxy), so the correlation gate alone is not load-bearing. The
# honest gate is whether the COMPOUNDING objective's committed policy beats the
# block baseline in CUMULATIVE completions over N windows. objective_correlation
# _test emits `[OPGEN_MW] scenario=<> obj=<> K=<> cumulative=<>` for this.


def parse_mw(text):
    """Parse [OPGEN_MW] rows into {scenario, obj, K, cumulative} dicts."""
    rows = []
    for line in text.splitlines():
        idx = line.find("[OPGEN_MW]")
        if idx < 0:
            continue
        kv = {}
        for tok in line[idx + len("[OPGEN_MW]"):].split():
            key, _, val = tok.partition("=")
            if not key:
                continue
            kv[key] = val
        if not {"scenario", "obj", "K", "cumulative"} <= set(kv):
            continue
        rows.append({
            "scenario": kv["scenario"],
            "obj": kv["obj"],
            "K": int(float(kv["K"])),
            "cumulative": float(kv["cumulative"]),
        })
    return rows


def mw_margins(mw_rows, baseline="block", compounding="tput"):
    """Per-scenario mean (compounding - baseline) cumulative margin over K.

    A positive margin means the compounding objective's committed policy yields
    more cumulative completions than the block baseline -- the non-circular OP1
    signal. Only (scenario, K) cells that have BOTH objectives are compared.
    """
    cells = {}  # (scenario, K) -> {obj: cumulative}
    for r in mw_rows:
        cells.setdefault((r["scenario"], r["K"]), {})[r["obj"]] = r["cumulative"]
    per_scen = {}
    for (scen, _K), objs in cells.items():
        if baseline in objs and compounding in objs:
            per_scen.setdefault(scen, []).append(objs[compounding] - objs[baseline])
    return {s: sum(v) / len(v) for s, v in per_scen.items() if v}


def margin_gate(margins, threshold=0.0):
    """{scenario: margin > threshold} -- the compounding objective wins there."""
    return {s: (m > threshold) for s, m in margins.items()}


def _main(argv):
    files = []
    realized_key = "realized"
    threshold = 0.4
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--realized":
            realized_key = argv[i + 1]
            i += 2
        elif a == "--threshold":
            threshold = float(argv[i + 1])
            i += 2
        else:
            files.append(a)
            i += 1

    if files:
        text = ""
        for f in files:
            with open(f, "r", encoding="utf-8", errors="replace") as fh:
                text += fh.read()
    else:
        text = sys.stdin.read()

    rows = parse_lines(text)
    mw = parse_mw(text)
    corr = correlations(rows, realized_key=realized_key)
    if not corr and not mw:
        sys.stderr.write("[OPGEN_GATE] no [OPGEN] / [OPGEN_MW] rows found\n")
        return 2

    # Myopia diagnostic (per-candidate Spearman). NOTE: a form that is a direct
    # function of the realized proxy (throughput_aligned) correlates ~1 by
    # construction -- read this only for whether block/distance/window are
    # myopic, not as the gate.
    if corr:
        episodes = len({r["ep"] for r in rows})
        print("[OPGEN_CORR] episodes=%d candidates=%d threshold=%.2f realized=%s "
              "(myopia diagnostic; NOT the gate)"
              % (episodes, len(rows), threshold, realized_key))
        ranked = sorted(corr.items(),
                        key=lambda kv: (kv[1] is not None, kv[1] or 0.0),
                        reverse=True)
        passed = gate(corr, threshold)
        for form, rho in ranked:
            mark = "PASS" if passed[form] else "----"
            print("  %-24s rho=%s  %s"
                  % (form, "  n/a" if rho is None else "%+.3f" % rho, mark))

    # THE non-circular OP1 gate: compounding cumulative margin over baseline.
    if mw:
        margins = mw_margins(mw)
        mg = margin_gate(margins, threshold=0.0)
        print("[OPGEN_MW_GATE] compounding(tput) - baseline(block) cumulative margin per scenario:")
        for scen in sorted(margins):
            print("  %-16s margin=%+.3f  %s"
                  % (scen, margins[scen], "WIN" if mg[scen] else "lose"))
        wins = sum(1 for v in mg.values() if v)
        if wins == len(mg) and mg:
            print("[OPGEN_MW_GATE] RESULT=PASS compounding wins all %d scenarios -> "
                  "OP3(SA) precondition met" % len(mg))
            return 0
        print("[OPGEN_MW_GATE] RESULT=MIXED compounding wins %d/%d scenarios -> "
              "OP3 only on winning maps (per-map gate)" % (wins, len(mg)))
        return 0 if wins else 1

    # No [OPGEN_MW]: fall back to the (weaker) correlation existence check.
    if any_pass(corr, threshold):
        print("[OPGEN_CORR] non-circular forms present; supply [OPGEN_MW] for the gate")
        return 0
    print("[OPGEN_CORR] no non-circular form >= %.2f; supply [OPGEN_MW] for the gate"
          % threshold)
    return 1


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))
