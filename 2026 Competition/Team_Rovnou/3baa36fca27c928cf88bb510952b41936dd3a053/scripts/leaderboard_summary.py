#!/usr/bin/env python3
"""Compact leaderboard summary for leaderboard.json (LoRR API dump).

Default: print a plain-text summary (Combined top teams, our row, and the
per-instance normalized-score gap vs the current leader) to stdout.
With --md PATH: additionally write the same content as a markdown document
(the ~30-line artifact intended for LLM/human consumption instead of the
raw 100 KB JSON).

Read-only over the JSON; tolerates missing fields defensively.
"""
import datetime
import json
import sys

OUR_TEAM = "Rovnou"
TOP_N = 8


def norm(entry, vbest):
    """Per-instance normalized scores {instance: tasks/virtual_best}."""
    out = {}
    for inst, cell in (entry.get("score_details") or {}).items():
        tasks = cell.get("my_metric") or 0
        vb = vbest.get(inst) or 0
        out[inst] = (tasks / vb) if vb else 0.0
    return out


def build(data):
    """Extract ranked teams + gap rows once; both renderers consume this."""
    board = data.get("leader_board") or {}
    vbest = board.get("virtual_best") or {}
    combined = board.get("Combined") or []
    ranked = sorted(combined, key=lambda e: e.get("final_score") or 0, reverse=True)
    ours = next(((i, e) for i, e in enumerate(ranked, 1)
                 if e.get("name") == OUR_TEAM), None)
    gaps = []
    if ranked and ours:
        leader, us = ranked[0], ours[1]
        ln, lu = norm(leader, vbest), norm(us, vbest)
        for inst in sorted(set(ln) | set(lu)):
            lt = (leader.get("score_details", {}).get(inst) or {}).get("my_metric") or 0
            ut = (us.get("score_details", {}).get(inst) or {}).get("my_metric") or 0
            gaps.append((ln.get(inst, 0.0) - lu.get(inst, 0.0), inst, ut, lt))
        gaps.sort(reverse=True)
    return ranked, ours, gaps


def render_text(ranked, ours, gaps):
    lines = [f"=== Combined top {TOP_N} (of {len(ranked)}) ==="]
    for i, e in enumerate(ranked, 1):
        mark = "  <== US" if ours and i == ours[0] else ""
        if i <= TOP_N or mark:
            lines.append(f"{i:3d}. {e.get('name', '?'):24s} {e.get('final_score', 0):6.3f}"
                         f"  LH={e.get('line_honours_score', 0)}"
                         f"  ({str(e.get('sub_date', ''))[:10]}){mark}")
    if not ours:
        lines.append(f"team '{OUR_TEAM}' not found in Combined")
        return "\n".join(lines)
    leader = ranked[0]
    lines.append(f"\n=== gap decomposition: {leader.get('name')}"
                 f" ({leader.get('final_score'):.3f}) vs us #{ours[0]}"
                 f" ({ours[1].get('final_score'):.3f}) ===")
    lines.append(f"{'instance':12s} {'us':>8s} {'leader':>8s} {'x':>5s} {'gap(pt)':>8s}")
    for gap, inst, ut, lt in gaps:
        mult = (lt / ut) if ut else float("inf")
        lines.append(f"{inst:12s} {ut:8d} {lt:8d} {mult:5.2f} {gap:+8.3f}")
    lines.append(f"{'TOTAL':12s} {'':8s} {'':8s} {'':5s} {sum(g[0] for g in gaps):+8.3f}")
    return "\n".join(lines)


def render_markdown(ranked, ours, gaps, source):
    now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    lines = ["# LoRR leaderboard summary (auto-generated)",
             "",
             f"Generated: {now} from `{source}` (Combined track,"
             f" {len(ranked)} teams). Do not edit; see scripts/fetch_leaderboard.sh.",
             "",
             f"## Top {TOP_N} + us",
             "",
             "| rank | team | score | line honours | submitted |",
             "|---:|---|---:|---:|---|"]
    for i, e in enumerate(ranked, 1):
        us = ours and i == ours[0]
        if i <= TOP_N or us:
            name = f"**{e.get('name', '?')} (US)**" if us else e.get("name", "?")
            lines.append(f"| {i} | {name} | {e.get('final_score', 0):.3f}"
                         f" | {e.get('line_honours_score', 0)}"
                         f" | {str(e.get('sub_date', ''))[:10]} |")
    if ours:
        leader = ranked[0]
        lines += ["",
                  f"## Gap decomposition: {leader.get('name')}"
                  f" ({leader.get('final_score'):.3f}) vs us #{ours[0]}"
                  f" ({ours[1].get('final_score'):.3f})",
                  "",
                  "| instance | us (tasks) | leader (tasks) | multiplier | gap (pt) |",
                  "|---|---:|---:|---:|---:|"]
        for gap, inst, ut, lt in gaps:
            mult = f"{(lt / ut):.2f}" if ut else "inf"
            lines.append(f"| {inst} | {ut} | {lt} | {mult} | {gap:+.3f} |")
        lines.append(f"| **TOTAL** | | | | **{sum(g[0] for g in gaps):+.3f}** |")
    lines.append("")
    return "\n".join(lines)


def main(argv):
    path = argv[1] if len(argv) > 1 and not argv[1].startswith("--") else "leaderboard.json"
    md_path = None
    if "--md" in argv:
        i = argv.index("--md")
        md_path = argv[i + 1] if i + 1 < len(argv) else "leaderboard_summary.md"
    data = json.load(open(path))
    ranked, ours, gaps = build(data)
    if not ranked:
        print("leaderboard: no Combined entries")
        return
    print(render_text(ranked, ours, gaps))
    if md_path:
        tmp = md_path + ".tmp"
        with open(tmp, "w") as f:
            f.write(render_markdown(ranked, ours, gaps, path))
        import os
        os.replace(tmp, md_path)


if __name__ == "__main__":
    main(sys.argv)
