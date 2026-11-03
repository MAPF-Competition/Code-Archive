#!/usr/bin/env python3
"""LORR26 Benchmark Dashboard — marimo reactive notebook.

Usage:
  uv run marimo run scripts/dashboard.py
  # or: marimo run scripts/dashboard.py

Requires: duckdb, marimo
"""

import marimo

__generated_with = "0.12.8"
app = marimo.App(width="full")


@app.cell
def _(mo):
    mo.md("# LORR26 Benchmark Dashboard")
    return


@app.cell
def _():
    import marimo as mo
    import duckdb
    import os
    return duckdb, mo, os


@app.cell
def _(duckdb, mo, os):
    db_path = "results/benchmarks.duckdb"
    if not os.path.exists(db_path):
        mo.md("**No benchmark database found.** Run `make dashboard-import` first.")
        db = None
    else:
        db = duckdb.connect(db_path, read_only=True)
    return db, db_path


@app.cell
def _(db, mo):
    if db is None:
        return

    # Runs overview
    runs_df = db.sql("""
        SELECT id, timestamp, git_hash_short as git, git_branch as branch,
               suite, ticks, total_tasks as tasks, total_errors as errors,
               total_time_s as wall_s, git_dirty as dirty
        FROM runs
        ORDER BY timestamp DESC
        LIMIT 100
    """).df()

    mo.md("## Recent Runs")
    return runs_df,


@app.cell
def _(mo, runs_df):
    if runs_df is not None and len(runs_df) > 0:
        mo.ui.table(runs_df, label="Benchmark Runs")
    return


@app.cell
def _(db, mo):
    if db is None:
        return

    # Per-problem breakdown
    problems_df = db.sql("""
        SELECT r.git_hash_short as git, r.suite, r.timestamp,
               p.map_name, p.tasks_finished as tasks,
               p.throughput, p.errors, p.team_size
        FROM problems p
        JOIN runs r ON p.run_id = r.id
        ORDER BY r.timestamp DESC, p.map_name
        LIMIT 200
    """).df()

    mo.md("## Per-Problem Results")
    return problems_df,


@app.cell
def _(mo, problems_df):
    if problems_df is not None and len(problems_df) > 0:
        mo.ui.table(problems_df, label="Problem Results")
    return


@app.cell
def _(db, mo):
    if db is None:
        return

    # Throughput trend
    trend_df = db.sql("""
        SELECT r.timestamp, r.git_hash_short as git,
               p.map_name, p.tasks_finished as tasks
        FROM problems p
        JOIN runs r ON p.run_id = r.id
        WHERE r.suite IN ('quick', 'medium', 'full')
        ORDER BY r.timestamp
    """).df()

    if len(trend_df) > 0:
        mo.md("## Throughput Trend")
        import altair as alt
        chart = alt.Chart(trend_df).mark_line(point=True).encode(
            x="timestamp:T",
            y="tasks:Q",
            color="map_name:N",
            tooltip=["git", "map_name", "tasks"]
        ).properties(width=800, height=400)
        mo.ui.altair_chart(chart)
    return


@app.cell
def _(db, mo):
    if db is None:
        return

    # Summary stats
    stats = db.sql("""
        SELECT count(*) as total_runs,
               max(total_tasks) as best_tasks,
               avg(total_tasks) as avg_tasks
        FROM runs
        WHERE suite = 'quick'
    """).fetchone()

    if stats:
        mo.md(f"""
## Summary (quick suite)
- Total runs: **{stats[0]}**
- Best tasks: **{stats[1]}**
- Average tasks: **{stats[2]:.0f}** (if available)
""")
    return


if __name__ == "__main__":
    app.run()
