#!/usr/bin/env python3
"""
leaderboard_diff.py — Per-map score diff between two LoRR submissions.

Per audit verdict 2026-04-27 — Agent 1 (Evaluation Reader). Reads two
YAML score-breakdowns, surfaces per-map deltas, an iron-first highlight,
warehouse parity check, regression list, and a triage recommendation
matched to the observed delta pattern.

Usage:
    python3 scripts/leaderboard_diff.py <prior.yaml> <new.yaml>

Stdlib only — no PyYAML. The accepted YAML shape is intentionally narrow
(see scripts/samples/sub_template.yaml).
"""

import sys
from pathlib import Path


# ---------------------------------------------------------------------------
# Minimal YAML parser (handles the specific shape used by sub_*.yaml).
# Supports: top-level scalars (key: value), one nested mapping (`maps:`)
# whose children are inline-flow mappings: `name: { k: v, k: v }`.
# Comments (#...) and blank lines are ignored. No lists, no multi-line.
# ---------------------------------------------------------------------------
def _coerce(token: str):
    t = token.strip().strip('"').strip("'")
    if t == "":
        return ""
    try:
        if "." in t or "e" in t or "E" in t:
            return float(t)
        return int(t)
    except ValueError:
        return t


def _parse_inline_mapping(body: str) -> dict:
    # body is the text between `{` and `}`
    out = {}
    for piece in body.split(","):
        piece = piece.strip()
        if not piece:
            continue
        if ":" not in piece:
            raise ValueError(f"bad inline mapping fragment: {piece!r}")
        k, v = piece.split(":", 1)
        out[k.strip()] = _coerce(v)
    return out


def parse_yaml(text: str) -> dict:
    out: dict = {}
    current_block_key = None
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip(" "))
        stripped = line.strip()
        if indent == 0:
            if stripped.endswith(":"):
                current_block_key = stripped[:-1].strip()
                out[current_block_key] = {}
            else:
                if ":" not in stripped:
                    raise ValueError(f"unparsable top-level line: {raw!r}")
                k, v = stripped.split(":", 1)
                out[k.strip()] = _coerce(v)
                current_block_key = None
        else:
            if current_block_key is None:
                raise ValueError(f"indented line with no parent block: {raw!r}")
            if ":" not in stripped:
                raise ValueError(f"unparsable nested line: {raw!r}")
            k, rest = stripped.split(":", 1)
            rest = rest.strip()
            if rest.startswith("{") and rest.endswith("}"):
                out[current_block_key][k.strip()] = _parse_inline_mapping(rest[1:-1])
            else:
                out[current_block_key][k.strip()] = _coerce(rest)
    return out


def load_yaml(path: Path) -> dict:
    return parse_yaml(path.read_text(encoding="utf-8"))


# ---------------------------------------------------------------------------
# Verdict thresholds (per spec).
# ---------------------------------------------------------------------------
BIG_JUMP = 0.20
IMPROVED = 0.05
FLAT = 0.05            # |delta| < FLAT  -> flat
REGRESSED = -0.05
BIG_REGRESSION = -0.20
REGRESSION_LIST_CUTOFF = -0.02


def verdict_for(delta: float) -> str:
    if delta >= BIG_JUMP:
        return "🚀 big jump"
    if delta >= IMPROVED:
        return "🟢 improved"
    if delta <= BIG_REGRESSION:
        return "💥 big regression"
    if delta <= REGRESSED:
        return "🔴 regressed"
    return "⚪ flat"


# ---------------------------------------------------------------------------
# Triage suggestions (5–7 canned, one fires per pattern).
# ---------------------------------------------------------------------------
TRIAGE_NO_CHANGE = (
    "no change — both submissions identical. If you expected movement, the "
    "code change probably didn't reach the binary. Re-check the build / "
    "submission pipeline (audit Bias-Wiring) before dispatching new work."
)

TRIAGE_IRON_FLAT_OTHERS_UP = (
    "Generic AgentToTaskHotspot is helping non-warehouse maps; expand to "
    "A6.1–A6.6 and keep iron on the deferred A7 track."
)

TRIAGE_IRON_FLAT_NOTHING_MOVED = (
    "Iron unchanged; receipt isn't being consumed. Wire bias-weight in "
    "TaskScheduler.cpp (audit Bias-Wiring) and dispatch A9."
)

TRIAGE_WAREHOUSE_REGRESSED = (
    "Warehouse regressed; the per-map dispatch broke the EmitterToService "
    "path. Rollback iron K-widening before next submission."
)

TRIAGE_IRON_BIG_JUMP = (
    "Iron moved — flow approach landed. Lock the receipt shape, then "
    "dispatch A6.1–A6.6 to replicate the gain on the other low-ratio maps."
)

TRIAGE_BROAD_REGRESSION = (
    "Broad regression across maps; the new scheduler is shipping bad bias. "
    "Revert to the prior commit and bisect on the receipt-emit path."
)

TRIAGE_DEFAULT_MIXED = (
    "Mixed result — some maps up, some down. Inspect the regression list "
    "first (root-cause those), then decide whether the wins justify "
    "shipping the trade."
)


def select_triage(per_map: list, totals: tuple, parity_intact: bool) -> str:
    prior_total, new_total = totals
    total_delta = new_total - prior_total

    iron = next((row for row in per_map if row["map"] == "iron"), None)
    iron_delta = iron["score_delta"] if iron else 0.0

    warehouse_maps = [row for row in per_map if row["map"].startswith("fulfill-")]
    warehouse_regressed = any(r["score_delta"] <= REGRESSED for r in warehouse_maps)

    non_iron = [r for r in per_map if r["map"] != "iron"]
    any_non_iron_up = any(r["score_delta"] >= IMPROVED for r in non_iron)
    nothing_moved = all(abs(r["score_delta"]) < FLAT for r in per_map)
    broad_regression = (
        sum(1 for r in per_map if r["score_delta"] <= REGRESSED) >= max(3, len(per_map) // 2)
    )

    if abs(total_delta) < 1e-9 and nothing_moved:
        return TRIAGE_NO_CHANGE
    if iron_delta >= BIG_JUMP:
        return TRIAGE_IRON_BIG_JUMP
    if warehouse_regressed and not parity_intact:
        return TRIAGE_WAREHOUSE_REGRESSED
    if broad_regression:
        return TRIAGE_BROAD_REGRESSION
    if abs(iron_delta) < FLAT and any_non_iron_up:
        return TRIAGE_IRON_FLAT_OTHERS_UP
    if abs(iron_delta) < FLAT and nothing_moved:
        return TRIAGE_IRON_FLAT_NOTHING_MOVED
    return TRIAGE_DEFAULT_MIXED


# ---------------------------------------------------------------------------
# Reporting helpers.
# ---------------------------------------------------------------------------
def fmt_signed(x: float, places: int = 3) -> str:
    if x == 0:
        return f" 0.{'0' * places}"
    sign = "+" if x > 0 else "-"
    return f"{sign}{abs(x):.{places}f}"


def fmt_signed_int(x: int) -> str:
    if x == 0:
        return "  0"
    sign = "+" if x > 0 else "-"
    return f"{sign}{abs(x)}"


def fmt_pct(prior: float, new: float) -> str:
    if prior == 0:
        return "n/a"
    pct = (new - prior) / prior * 100.0
    sign = "+" if pct >= 0 else "-"
    return f"{sign}{abs(pct):.1f}%"


def build_per_map_rows(prior_maps: dict, new_maps: dict) -> list:
    keys = sorted(set(prior_maps) | set(new_maps))
    rows = []
    for k in keys:
        p = prior_maps.get(k, {"tasks": 0, "score": 0.0})
        n = new_maps.get(k, {"tasks": 0, "score": 0.0})
        p_tasks = int(p.get("tasks", 0))
        n_tasks = int(n.get("tasks", 0))
        p_score = float(p.get("score", 0.0))
        n_score = float(n.get("score", 0.0))
        rows.append({
            "map": k,
            "prior_tasks": p_tasks,
            "new_tasks": n_tasks,
            "tasks_delta": n_tasks - p_tasks,
            "tasks_pct": fmt_pct(p_tasks, n_tasks),
            "prior_score": p_score,
            "new_score": n_score,
            "score_delta": n_score - p_score,
        })
    rows.sort(key=lambda r: abs(r["score_delta"]), reverse=True)
    return rows


def render_iron_highlight(rows: list) -> str:
    iron = next((r for r in rows if r["map"] == "iron"), None)
    if iron is None:
        return ""
    delta = iron["score_delta"]
    new_score = iron["new_score"]
    behind_new = (1.0 / new_score) if new_score > 0 else float("inf")
    if delta > 0.001:
        reading = ("flow approach is landing — receipt is reaching the planner. "
                   "Pin the K-widening shape and replicate on other low-ratio maps.")
    elif delta < -0.001:
        reading = ("regression — the new bias is worse than what we shipped. "
                   "Revert iron-side changes and re-investigate before next submit.")
    else:
        reading = ("no movement — receipt isn't being consumed for iron. "
                   "Audit the bias-wiring path (TaskScheduler.cpp).")
    out = ["🎯 Iron-first highlight:",
           f"   Prior: {iron['prior_score']:.3f} (3.64× behind virtual best)",
           f"   New:   {iron['new_score']:.3f} ({behind_new:.2f}× behind virtual best)"
           if new_score > 0 else
           f"   New:   {iron['new_score']:.3f} (no tasks completed)",
           f"   Δ:     {fmt_signed(delta)}",
           f"   Tasks: {fmt_signed_int(iron['tasks_delta'])} (was {iron['prior_tasks']})",
           "",
           f"   Reading: {reading}",
           ""]
    return "\n".join(out)


def render_table(rows: list) -> str:
    header = "| Map         | Tasks Δ | Score Δ  | Tasks %  | Verdict          |"
    sep    = "|-------------|--------:|---------:|---------:|------------------|"
    lines = [header, sep]
    for r in rows:
        lines.append(
            f"| {r['map']:<11} | {fmt_signed_int(r['tasks_delta']):>7} "
            f"| {fmt_signed(r['score_delta']):>8} | {r['tasks_pct']:>8} "
            f"| {verdict_for(r['score_delta']):<16} |"
        )
    return "\n".join(lines)


def render_total_summary(prior_total: float, new_total: float) -> str:
    delta = new_total - prior_total
    pct = fmt_pct(prior_total, new_total)
    return ("\n".join([
        f"Prior total: {prior_total:.3f}",
        f"New total:   {new_total:.3f}",
        f"Delta:       {fmt_signed(delta)}  ({pct})",
    ]))


def render_warehouse_parity(rows: list) -> tuple:
    targets = ["fulfill-A", "fulfill-B", "fulfill-C"]
    lines = ["🏪 Warehouse parity check:"]
    intact = True
    for name in targets:
        row = next((r for r in rows if r["map"] == name), None)
        if row is None:
            lines.append(f"   {name}: (missing)")
            continue
        d = row["score_delta"]
        lines.append(f"   {name}: {fmt_signed(d)}")
        if d <= REGRESSED:
            intact = False
    lines.append(f"   Verdict: {'intact' if intact else 'regressed'}")
    return "\n".join(lines), intact


def render_regressions(rows: list) -> str:
    regs = [r for r in rows if r["score_delta"] < REGRESSION_LIST_CUTOFF]
    if not regs:
        return "🚨 Regressions: (none)"
    lines = ["🚨 Regressions:"]
    for r in regs:
        lines.append(
            f"   - {r['map']}: {fmt_signed(r['score_delta'])}  "
            f"(was {r['prior_score']:.3f}, now {r['new_score']:.3f})"
        )
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# Entry point.
# ---------------------------------------------------------------------------
def main(argv: list) -> int:
    if len(argv) != 3:
        print("usage: python3 scripts/leaderboard_diff.py <prior.yaml> <new.yaml>",
              file=sys.stderr)
        return 2
    prior_path, new_path = Path(argv[1]), Path(argv[2])
    prior = load_yaml(prior_path)
    new = load_yaml(new_path)

    prior_maps = prior.get("maps", {})
    new_maps = new.get("maps", {})
    prior_total = float(prior.get("total", sum(m.get("score", 0.0) for m in prior_maps.values())))
    new_total = float(new.get("total", sum(m.get("score", 0.0) for m in new_maps.values())))

    rows = build_per_map_rows(prior_maps, new_maps)

    print(f"# Leaderboard diff: {prior.get('submission_id', prior_path.name)} "
          f"({prior.get('commit', '?')})  →  "
          f"{new.get('submission_id', new_path.name)} ({new.get('commit', '?')})")
    print()

    iron_block = render_iron_highlight(rows)
    if iron_block:
        print(iron_block)

    print("## Per-map delta (sorted by |score Δ|)")
    print(render_table(rows))
    print()
    print("## Total")
    print(render_total_summary(prior_total, new_total))
    print()
    parity_block, parity_intact = render_warehouse_parity(rows)
    print(parity_block)
    print()
    print(render_regressions(rows))
    print()
    print("## Suggested next-action triage")
    print(f"→ {select_triage(rows, (prior_total, new_total), parity_intact)}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
