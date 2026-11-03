#!/usr/bin/env python3
"""Import benchmark results into DuckDB for analysis.

Sources:
  - results/runs/*/meta.json (run metadata)
  - results/runs/*/*.json (per-problem results, excluding meta/metrics)
  - results/history.csv (legacy, if exists)

Target: results/benchmarks.duckdb

Usage:
  uv run python scripts/import_to_duckdb.py                    # import all runs
  uv run python scripts/import_to_duckdb.py --run-dir results/runs/abc_123/  # single run
"""

import argparse
import json
import os
import sys

try:
    import duckdb
except ImportError:
    print("ERROR: duckdb not installed. Run: uv pip install duckdb==1.2.2",
          file=sys.stderr)
    sys.exit(1)


DB_PATH = "results/benchmarks.duckdb"


def ensure_schema(db):
    """Create tables if they don't exist."""
    db.execute("""
        CREATE TABLE IF NOT EXISTS runs (
            id TEXT PRIMARY KEY,
            timestamp TEXT,
            git_hash TEXT,
            git_hash_short TEXT,
            git_branch TEXT,
            git_message TEXT,
            git_dirty BOOLEAN,
            suite TEXT,
            ticks INTEGER,
            total_tasks INTEGER,
            total_errors INTEGER,
            compile_time_s REAL,
            total_time_s REAL,
            hostname TEXT,
            docker_image TEXT,
            description TEXT
        )
    """)
    db.execute("""
        CREATE SEQUENCE IF NOT EXISTS problems_id_seq START 1;
    """)
    db.execute("""
        CREATE TABLE IF NOT EXISTS problems (
            id INTEGER DEFAULT nextval('problems_id_seq') PRIMARY KEY,
            run_id TEXT,
            map_name TEXT,
            map_file TEXT,
            map_rows INTEGER,
            map_cols INTEGER,
            tasks_finished INTEGER,
            throughput REAL,
            errors INTEGER,
            team_size INTEGER,
            makespan INTEGER
        )
    """)


def import_run(db, run_dir: str):
    """Import a single run directory into DuckDB."""
    meta_path = os.path.join(run_dir, "meta.json")
    if not os.path.exists(meta_path):
        print(f"  SKIP {run_dir}: no meta.json", file=sys.stderr)
        return False

    try:
        meta = json.load(open(meta_path))
    except (json.JSONDecodeError, OSError) as e:
        print(f"  SKIP {run_dir}: {e}", file=sys.stderr)
        return False

    run_id = meta.get("run_id", os.path.basename(run_dir))

    # Check if already imported
    existing = db.execute("SELECT id FROM runs WHERE id = ?", [run_id]).fetchone()
    if existing:
        return False  # Already imported

    # Compute totals from problems
    total_tasks = 0
    total_errors = 0
    problems_data = meta.get("problems", [])
    if isinstance(problems_data, list):
        for p in problems_data:
            total_tasks += p.get("tasks", 0)
            total_errors += p.get("errors", 0)

    # Insert run
    db.execute("""
        INSERT INTO runs (id, timestamp, git_hash, git_hash_short, git_branch,
                         git_message, git_dirty, suite, ticks, total_tasks,
                         total_errors, compile_time_s, total_time_s, hostname,
                         docker_image, description)
        VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
    """, [
        run_id,
        meta.get("timestamp", ""),
        meta.get("git_hash", ""),
        meta.get("git_hash_short", ""),
        meta.get("git_branch", ""),
        meta.get("git_message", ""),
        meta.get("git_dirty", False),
        meta.get("suite", ""),
        meta.get("sim_ticks", 0),
        total_tasks,
        total_errors,
        meta.get("compile_time_s", 0),
        meta.get("total_time_s", 0),
        meta.get("hostname", ""),
        meta.get("docker_image", ""),
        meta.get("suite", ""),
    ])

    # Import per-problem result files
    skip_files = {"meta.json", "metrics.json", "analysis.json", "comments.json"}
    for fname in sorted(os.listdir(run_dir)):
        if not fname.endswith(".json") or fname in skip_files:
            continue
        fpath = os.path.join(run_dir, fname)
        try:
            data = json.load(open(fpath))
        except (json.JSONDecodeError, OSError):
            continue

        map_name = fname.replace(".json", "")
        tasks = data.get("numTaskFinished", 0)
        makespan = data.get("makespan", 0)
        team_size = data.get("teamSize", 0)
        errors = (data.get("numPlannerErrors", 0)
                  + data.get("numScheduleErrors", 0)
                  + data.get("numEntryTimeouts", 0))
        throughput = tasks / makespan if makespan > 0 else 0.0

        # Extract map file path from input JSON if available
        map_file = ""
        map_rows = 0
        map_cols = 0
        input_file = data.get("inputFile", "")
        if input_file:
            # Try to find the map file from the input problem JSON
            input_path = os.path.join(run_dir, input_file)
            if not os.path.exists(input_path):
                # Try relative to project root
                input_path = os.path.join(
                    os.path.dirname(os.path.dirname(run_dir)), input_file)
            if os.path.exists(input_path):
                try:
                    inp = json.load(open(input_path))
                    map_file = inp.get("mapFile", "")
                except:
                    pass
        # Fallback: infer map from problem name
        if not map_file:
            MAP_LOOKUP = {
                "random_32_32_20": "example_problems/random.domain/maps/random-32-32-20.map",
                "warehouse_small": "example_problems/warehouse.domain/maps/warehouse_small.map",
                "warehouse_large": "example_problems/warehouse.domain/maps/warehouse_large.map",
                "paris_1_256": "example_problems/city.domain/maps/Paris_1_256.map",
                "brc202d": "example_problems/game.domain/maps/brc202d.map",
                "sortation_large": "example_problems/warehouse.domain/maps/sortation_large.map",
            }
            for key, path in MAP_LOOKUP.items():
                if key in map_name:
                    map_file = path
                    break

        db.execute("""
            INSERT INTO problems (run_id, map_name, map_file, map_rows, map_cols,
                                 tasks_finished, throughput, errors, team_size, makespan)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
        """, [run_id, map_name, map_file, map_rows, map_cols,
              tasks, throughput, errors, team_size, makespan])

    return True


def import_history_csv(db, csv_path: str):
    """Import legacy history.csv entries as runs (without per-problem breakdown)."""
    if not os.path.exists(csv_path):
        return 0

    import csv
    count = 0
    with open(csv_path) as f:
        reader = csv.DictReader(f)
        for row in reader:
            run_id = f"legacy_{row.get('timestamp', 'unknown')}_{row.get('git_hash', 'unknown')}"
            existing = db.execute("SELECT id FROM runs WHERE id = ?", [run_id]).fetchone()
            if existing:
                continue

            db.execute("""
                INSERT INTO runs (id, timestamp, git_hash, git_hash_short, git_dirty,
                                 suite, ticks, total_tasks, total_errors, total_time_s,
                                 description)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
            """, [
                run_id,
                row.get("timestamp", ""),
                row.get("git_hash", ""),
                row.get("git_hash", "")[:7],
                row.get("dirty", "false").lower() == "true",
                row.get("suite", ""),
                int(row.get("ticks", 0) or 0),
                int(row.get("total_tasks", 0) or 0),
                int(row.get("total_errors", 0) or 0),
                float(row.get("wall_time_s", 0) or 0),
                row.get("description", ""),
            ])
            count += 1
    return count


def main():
    parser = argparse.ArgumentParser(description="Import benchmark results to DuckDB")
    parser.add_argument("--run-dir", help="Import a single run directory")
    parser.add_argument("--db", default=DB_PATH, help=f"Database path (default: {DB_PATH})")
    args = parser.parse_args()

    os.makedirs(os.path.dirname(args.db) or ".", exist_ok=True)
    db = duckdb.connect(args.db)
    ensure_schema(db)

    if args.run_dir:
        ok = import_run(db, args.run_dir)
        print(f"Imported: {args.run_dir}" if ok else f"Skipped: {args.run_dir}")
    else:
        # Import all run directories
        runs_dir = os.path.join(os.path.dirname(args.db), "runs")
        imported = 0
        if os.path.isdir(runs_dir):
            for d in sorted(os.listdir(runs_dir)):
                full = os.path.join(runs_dir, d)
                if os.path.isdir(full) and import_run(db, full):
                    imported += 1
        # Import legacy history.csv
        csv_path = os.path.join(os.path.dirname(args.db), "history.csv")
        legacy = import_history_csv(db, csv_path)

        total = db.execute("SELECT count(*) FROM runs").fetchone()[0]
        problems = db.execute("SELECT count(*) FROM problems").fetchone()[0]
        print(f"Imported: {imported} new runs, {legacy} legacy entries. "
              f"Total: {total} runs, {problems} problems.")

    db.close()


if __name__ == "__main__":
    main()
