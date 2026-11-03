"""Theme-driven static HTML rendering for budget profile reports."""

from __future__ import annotations

from html import escape
from typing import Any, Mapping, Sequence


THEME_STYLES = """
:root {
  color-scheme: light;
  --font-sans: Inter, ui-sans-serif, system-ui, -apple-system, sans-serif;
  --page: #f4f7f8;
  --surface: #ffffff;
  --surface-raised: #f7f9fa;
  --border: #d8e0e3;
  --text: #20252b;
  --muted: #66727d;
  --accent: #247b72;
  --healthy: #278a62;
  --tight: #a46a16;
  --danger: #c94f4f;
  --guide: #bf8a39;
  --flow: #dfa84e;
  --search: #efca80;
  --planner-other: #8e6e46;
  --scheduler: #57a59a;
  --idle: #e9edef;
  --shadow: rgba(25, 39, 45, 0.08);
}
* { box-sizing: border-box; }
body {
  margin: 0;
  background: var(--page);
  color: var(--text);
  font-family: var(--font-sans);
  line-height: 1.5;
}
.page { width: min(1640px, calc(100% - 32px)); margin: 0 auto; padding: 40px 0 64px; }
.eyebrow { color: var(--accent); font-size: 0.78rem; letter-spacing: 0.12em; text-transform: uppercase; }
h1, h2, h3, p { margin-top: 0; }
h1 { margin-bottom: 8px; font-size: clamp(1.8rem, 4vw, 3rem); line-height: 1.1; }
h2 { margin: 34px 0 14px; font-size: 1.3rem; }
h3 { margin-bottom: 6px; font-size: 1rem; }
.muted { color: var(--muted); }
.source, .card, .table-shell, .note, .window-panel {
  border: 1px solid var(--border);
  border-radius: 14px;
  background: var(--surface);
  box-shadow: 0 16px 40px var(--shadow);
}
.source { display: flex; flex-wrap: wrap; gap: 10px 24px; padding: 14px 18px; }
.source-item { display: grid; gap: 2px; }
.source-key { color: var(--muted); font-size: 0.72rem; text-transform: uppercase; }
.window-panel { padding: 22px; }
.legend { display: flex; flex-wrap: wrap; gap: 10px 18px; margin-bottom: 18px; color: var(--muted); font-size: 0.78rem; }
.legend-item { display: inline-flex; align-items: center; gap: 6px; }
.legend-swatch { width: 12px; height: 12px; border-radius: 3px; background: var(--segment-color); }
.window-row { display: grid; grid-template-columns: 180px minmax(360px, 1fr) 210px; align-items: center; gap: 14px; margin: 14px 0; }
.window-name { text-align: right; font-weight: 700; }
.window-name small { display: block; color: var(--muted); font-weight: 400; }
.window-track { display: flex; height: 34px; overflow: hidden; border-radius: 6px; background: var(--idle); }
.window-segment { flex: 0 0 min(var(--segment-share), 100%); height: 100%; background: var(--segment-color); }
.segment-scheduler { --segment-color: var(--scheduler); }
.segment-guide-astar { --segment-color: var(--guide); }
.segment-frank-wolfe { --segment-color: var(--flow); }
.segment-search-rollout { --segment-color: var(--search); }
.segment-planner-other { --segment-color: var(--planner-other); }
.segment-idle { --segment-color: var(--idle); }
.window-total { font-variant-numeric: tabular-nums; font-weight: 700; }
.window-total span { color: var(--muted); font-weight: 400; }
.cards { display: grid; grid-template-columns: repeat(auto-fit, minmax(250px, 1fr)); gap: 14px; }
.card { padding: 18px; }
.card-head { display: flex; align-items: start; justify-content: space-between; gap: 10px; }
.badge { border: 1px solid var(--border); border-radius: 999px; padding: 3px 8px; font-size: 0.7rem; }
.badge-healthy { color: var(--healthy); }
.badge-tight { color: var(--tight); }
.badge-exceeded { color: var(--danger); }
.metric { margin: 14px 0 6px; font-size: 1.7rem; font-variant-numeric: tabular-nums; }
.budget-track { height: 10px; overflow: hidden; border-radius: 999px; background: var(--surface-raised); }
.budget-fill { width: min(var(--budget-used), 100%); height: 100%; background: var(--accent); }
.budget-fill.tight { background: var(--tight); }
.budget-fill.exceeded { background: var(--danger); }
.card-foot { display: flex; justify-content: space-between; gap: 12px; margin-top: 8px; color: var(--muted); font-size: 0.78rem; }
.table-shell { overflow-x: auto; }
table { width: 100%; border-collapse: collapse; min-width: 1100px; }
th, td { padding: 11px 13px; border-bottom: 1px solid var(--border); text-align: right; white-space: nowrap; }
th { color: var(--muted); background: var(--surface-raised); font-size: 0.72rem; text-transform: uppercase; }
th:first-child, td:first-child, .text-left { text-align: left; }
tbody tr:last-child td { border-bottom: 0; }
.regime-guide-astar-bound { color: var(--guide); }
.regime-frank-wolfe-bound { color: var(--flow); }
.regime-portfolio-search-bound { color: var(--search); }
.regime-scheduler-bound { color: var(--scheduler); }
.regime-headroom { color: var(--healthy); }
.regime-mixed-bound { color: var(--tight); }
.policy-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(280px, 1fr)); gap: 14px; }
.split { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 16px; align-items: start; }
.policy-row { display: grid; grid-template-columns: 72px 1fr; gap: 8px; margin-top: 7px; }
.policy-key { color: var(--muted); text-transform: uppercase; font-size: 0.72rem; }
.note { margin-top: 18px; padding: 16px 18px; color: var(--muted); }
.risk-high { color: var(--danger); }
.risk-medium { color: var(--tight); }
.risk-low { color: var(--healthy); }
@media (max-width: 640px) {
  .page { width: min(100% - 20px, 1640px); padding-top: 24px; }
  .source { display: grid; }
  .window-row { grid-template-columns: 1fr; gap: 6px; }
  .window-name { text-align: left; }
  .split { grid-template-columns: 1fr; }
}
"""


def _text(value: Any) -> str:
    return escape("—" if value is None else str(value))


def _number(value: Any, digits: int = 1) -> str:
    if value is None:
        return "—"
    return f"{float(value):,.{digits}f}"


def _phase(instance: Mapping[str, Any], name: str) -> Mapping[str, Any]:
    phases = instance.get("phases", {})
    return phases.get(name, {}) if isinstance(phases, dict) else {}


def _source_items(source: Mapping[str, Any]) -> str:
    return "".join(
        f'<span class="source-item"><span class="source-key">{_text(key)}</span>'
        f'<span>{_text(value)}</span></span>'
        for key, value in source.items()
    )


def _map_label(local: Mapping[str, Any]) -> str:
    width = local.get("width")
    height = local.get("height")
    return f"{width}×{height}" if width is not None and height is not None else str(local["cells"])


def _window_parts(
    instance: Mapping[str, Any], window_ms: float
) -> Sequence[tuple[str, float]]:
    planner_remaining = float(_phase(instance, "planner").get("avg_ms", 0.0))
    leaves = (
        ("guide-astar", float(_phase(instance, "guide_astar").get("avg_ms", 0.0))),
        ("frank-wolfe", float(_phase(instance, "frank_wolfe").get("avg_ms", 0.0))),
        (
            "search-rollout",
            sum(
                float(_phase(instance, phase).get("avg_ms", 0.0))
                for phase in ("pibt_rollout", "restart_racing", "anneal", "refine")
            ),
        ),
    )
    parts: list[tuple[str, float]] = [
        ("scheduler", float(_phase(instance, "scheduler").get("avg_ms", 0.0)))
    ]
    for name, measured in leaves:
        accepted = min(max(measured, 0.0), planner_remaining)
        parts.append((name, accepted))
        planner_remaining -= accepted
    parts.append(("planner-other", max(planner_remaining, 0.0)))
    used_ms = sum(value for _, value in parts)
    parts.append(("idle", max(window_ms - used_ms, 0.0)))
    return tuple(parts)


def _window_segment(name: str, milliseconds: float, window_ms: float) -> str:
    share = max(0.0, 100.0 * milliseconds / window_ms)
    label = name.replace("-", " ")
    return (
        f'<span class="window-segment segment-{_text(name)}" '
        f'data-segment="{_text(name)}" style="--segment-share: {_number(share, 3)}%" '
        f'title="{_text(label)}: {_number(milliseconds)} ms"></span>'
    )


def _window_row(instance: Mapping[str, Any], window_ms: float) -> str:
    local = instance["local"]
    segments = "".join(
        _window_segment(name, milliseconds, window_ms)
        for name, milliseconds in _window_parts(instance, window_ms)
    )
    deadline = instance["deadline"]
    timeout = "" if deadline["timeouts"] == 0 else f' <span class="badge badge-exceeded">timeout ×{_text(deadline["timeouts"])}</span>'
    return f"""
      <div class="window-row">
        <div class="window-name">{_text(instance['name'])}<small>{_text(local['agents'])} agents · {_text(_map_label(local))}</small></div>
        <div class="window-track" aria-label="{_text(instance['name'])} planning window">{segments}</div>
        <div class="window-total">{_number(instance['window_used_ms'])} ms <span>= {_number(instance['window_used_pct'])}%</span>{timeout}</div>
      </div>"""


def _window_chart(instances: Sequence[Mapping[str, Any]], window_ms: float) -> str:
    legend = "".join(
        f'<span class="legend-item"><span class="legend-swatch segment-{name}"></span>{label}</span>'
        for name, label in (
            ("scheduler", "scheduler"),
            ("guide-astar", "planner: guide A*"),
            ("frank-wolfe", "planner: Frank-Wolfe"),
            ("search-rollout", "planner: SA / rollout"),
            ("planner-other", "planner: other"),
            ("idle", "idle"),
        )
    )
    rows = "".join(_window_row(instance, window_ms) for instance in instances)
    return f'<section class="window-panel" data-chart="window-breakdown"><div class="legend">{legend}</div>{rows}</section>'


def _budget_card(instance: Mapping[str, Any], window_ms: float) -> str:
    deadline = instance["deadline"]
    status = deadline["status"]
    used_pct = max(0.0, float(instance["window_used_pct"]))
    fill_class = "budget-fill" if status == "healthy" else f"budget-fill {status}"
    return f"""
    <article class="card">
      <div class="card-head">
        <div><h3>{_text(instance['name'])}</h3><span class="regime-{_text(instance['regime'])}">{_text(instance['regime'])}</span></div>
        <span class="badge badge-{_text(status)}">{_text(status)}</span>
      </div>
      <div class="metric">{_number(instance['window_used_ms'])} ms</div>
      <div class="budget-track" aria-label="{_number(used_pct)} percent of {_number(window_ms)} millisecond budget">
        <div class="{fill_class}" style="--budget-used: {_number(used_pct, 2)}%"></div>
      </div>
      <div class="card-foot"><span>{_number(used_pct)}% used</span><span>headroom {_number(deadline['headroom_ms'])} ms</span></div>
    </article>"""


def _timing_row(instance: Mapping[str, Any]) -> str:
    scheduler = _phase(instance, "scheduler")
    planner = _phase(instance, "planner")
    executor = _phase(instance, "executor")
    local = instance["local"]
    blocked = local.get("blocked_pct")
    cpu_pct = instance.get("cpu_pct")
    cpu_label = "—" if cpu_pct is None else f"{float(cpu_pct) / 100.0:.1f} core avg"
    return f"""
      <tr>
        <td>{_text(instance['name'])}</td>
        <td>{_text(local['agents'])}</td><td>{_text(_map_label(local))}</td><td>{_number(blocked)}%</td>
        <td>{_number(scheduler.get('avg_ms'))} / {_number(scheduler.get('p95_ms'))} ({_number(scheduler.get('max_ms'))})</td>
        <td>{_number(planner.get('avg_ms'))} / {_number(planner.get('p95_ms'))} ({_number(planner.get('max_ms'))})</td>
        <td>{_number(executor.get('avg_ms'))} / {_number(executor.get('p95_ms'))} ({_number(executor.get('max_ms'))})</td>
        <td>{_text(cpu_label)}</td><td>{_text(instance['deadline']['timeouts'])}</td>
        <td>{_text(instance['tasks_finished'])}</td><td>{_text(instance['schedule_errors'])}</td><td>{_text(instance['planner_errors'])}</td>
        <td>{_text(instance.get('elapsed'))}</td><td>{_number(instance['max_rss_kb'] / 1024.0, 0)} MiB</td>
      </tr>"""


def _phase_row(instance: Mapping[str, Any]) -> str:
    guide = _phase(instance, "guide_astar")
    flow = _phase(instance, "frank_wolfe")
    rollout = _phase(instance, "pibt_rollout")
    portfolio_search = _phase(instance, "restart_racing")
    anneal = _phase(instance, "anneal")
    planner = _phase(instance, "planner")
    accounted = sum(
        float(phase.get("avg_ms", 0.0))
        for phase in (guide, flow, rollout, portfolio_search, anneal)
    )
    other = max(float(planner.get("avg_ms", 0.0)) - accounted, 0.0)
    deadline = instance["deadline"]
    scaling = instance["scaling"]
    return f"""
      <tr>
        <td>{_text(instance['name'])}</td>
        <td>{_number(guide.get('avg_ms'))}</td><td>{_number(flow.get('avg_ms'))}</td><td>{_number(rollout.get('avg_ms'))}</td><td>{_number(portfolio_search.get('avg_ms'))}</td><td>{_number(anneal.get('avg_ms'))}</td><td>{_number(other)}</td>
        <td>{_number(instance.get('guide_supply_pct'), 2)}%</td>
        <td class="regime-{_text(instance['regime'])}">{_text(instance['regime'])}</td>
        <td>{_text(deadline['timeouts'])}</td><td class="risk-{_text(scaling['risk'])}">{_text(scaling['risk'])}</td>
      </tr>"""


def _policy_card(instance: Mapping[str, Any]) -> str:
    policy = instance["search_policy"]
    scaling = instance["scaling"]
    ratios = "/".join(
        _number(scaling.get(key), 2)
        for key in ("agent_ratio", "cell_ratio", "horizon_ratio")
    )
    policy_rows = "".join(
        f'<div class="policy-row"><span class="policy-key">{_text(key)}</span><span>{_text(value)}</span></div>'
        for key, value in policy.items()
    )
    return f"""
    <article class="card">
      <div class="card-head"><h3>{_text(instance['name'])}</h3><span class="risk-{_text(scaling['risk'])}">{_text(scaling['risk'])} scale risk</span></div>
      {policy_rows}
      <p class="muted">hidden/local agents · cells · horizon = {ratios}</p>
    </article>"""


def _table(headers: Sequence[str], rows: str) -> str:
    header_html = "".join(f"<th>{_text(header)}</th>" for header in headers)
    return (
        '<div class="table-shell"><table><thead><tr>'
        f"{header_html}</tr></thead><tbody>{rows}</tbody></table></div>"
    )


def render_report_html(report: Mapping[str, Any]) -> str:
    instances = report["instances"]
    window_chart = _window_chart(instances, report["window_ms"])
    cards = "".join(
        _budget_card(instance, report["window_ms"]) for instance in instances
    )
    timing_rows = "".join(_timing_row(instance) for instance in instances)
    phase_rows = "".join(_phase_row(instance) for instance in instances)
    policies = "".join(_policy_card(instance) for instance in instances)
    timing_headers = (
        "instance", "agents", "map", "blocked", "sched avg/p95 (max)",
        "planner avg/p95 (max)", "exec/tick avg/p95 (max)", "CPU", "t.o.",
        "tasks", "sched errors", "planner errors", "wall", "RSS",
    )
    phase_headers = (
        "instance", "guide A* avg", "Frank-Wolfe avg", "rollout avg", "portfolio avg",
        "anneal avg", "other avg", "guide supply", "regime", "timeouts", "scale risk",
    )
    return f"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>{_text(report['title'])}</title>
  <style>{THEME_STYLES}</style>
</head>
<body>
  <main class="page">
    <p class="eyebrow">LORR26 · dp_fork measured budget profile</p>
    <h1>{_text(report['title'])}</h1>
    <p class="muted">Scheduler + planner against a {_number(report['window_ms'], 0)} ms planning window. Executor is reported separately.</p>
    <section class="source" aria-label="Measurement provenance">{_source_items(report['source'])}</section>
    <h2>1000ms planning window breakdown</h2>
    {window_chart}
    <h2>Measured values</h2>
    {_table(timing_headers, timing_rows)}
    <h2>Planner decomposition and applicability</h2>
    <section class="split"><div>{_table(phase_headers, phase_rows)}</div><div class="policy-grid">{policies}</div></section>
    <h2>Deadline summary</h2>
    <section class="cards">{cards}</section>
    <h2>A* · flow · SA applicability</h2>
    <p class="muted">The policies above are derived from measured bottlenecks. They are budget guidance, not score claims.</p>
    <aside class="note">Scaling risk uses workload ratios and measured saturation only. It intentionally does not predict runtime by linear extrapolation; hidden-scale adoption still requires a same-binary ABBA gate.</aside>
  </main>
</body>
</html>
"""
