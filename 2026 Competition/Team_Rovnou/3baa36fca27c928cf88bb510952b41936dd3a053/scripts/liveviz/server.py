#!/usr/bin/env python3
"""LiveViz server — static files + REST API for run history.

Serves liveviz.html and provides API endpoints:
  GET /api/runs          → list of benchmark runs
  GET /api/run/<id>/meta → meta.json for a specific run
  GET /api/run/<id>/problems → list problems with tick data
  GET /api/run/<id>/ticks[/<problem>] → stream tick dump as ndjson
  GET /api/maps          → list available .map files
  POST /api/run/<id>/comment → save comment

Usage:
  python3 scripts/liveviz/server.py [--port 8002]
"""

import argparse
import http.server
import json
import os
import sys
import urllib.parse

DB_PATH = "results/benchmarks.duckdb"
RESULTS_DIR = "results"
MAPS_DIR = "example_problems"
LIVEVIZ_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(os.path.dirname(LIVEVIZ_DIR))

COMMENTS_FILE = os.path.join(PROJECT_DIR, RESULTS_DIR, "comments.json")


def load_comments():
    if os.path.exists(COMMENTS_FILE):
        try:
            return json.load(open(COMMENTS_FILE))
        except:
            pass
    return {}


def save_comments(comments):
    os.makedirs(os.path.dirname(COMMENTS_FILE), exist_ok=True)
    with open(COMMENTS_FILE, "w") as f:
        json.dump(comments, f, indent=2)



# All tick data MUST come from native tick dump (C++ TickDump::emit).
# No RLE reconstruction — only real execution data from .log files.
# Goal annotation uses output JSON events (real simulation events) to enrich
# native tick dump with goal/task info that TickDump::emit doesn't provide.


def _build_goal_annotator(json_path):
    """Build goal annotator from output JSON events.

    Returns dict with task waypoints and sorted assignment events.
    Uses ONLY factual event data (task assignments from the actual simulation).
    """
    with open(json_path) as f:
        data = json.load(f)

    cols = 0
    # Infer cols from start positions
    starts = data.get("start", [])
    if starts:
        max_col = max(s[1] for s in starts) + 1
        # Round up to likely map width
        cols = max_col

    events = data.get("events", [])
    tasks_data = data.get("tasks", [])

    # Build task waypoint lookup: task_id → [linearized_loc, ...]
    task_wps = {}
    for td in tasks_data:
        tid = td[0]
        locs = td[2] if len(td) > 2 else []
        wps = []
        for j in range(0, len(locs) - 1, 2):
            wps.append(locs[j] * cols + locs[j + 1])
        task_wps[tid] = wps

    # Sort events by tick
    sorted_events = sorted(events, key=lambda e: (e[0], e[3]))

    return {
        "task_wps": task_wps,
        "events": sorted_events,
        "n_agents": data.get("teamSize", 0),
        "cols": cols,
        # Per-agent mutable state for tracking current goal
        "agent_state": {},  # agent_id → {task_id, wp_idx, assign_tick}
        "event_ptr": 0,
    }


def _annotate_goals(tick_data, ann):
    """Annotate a native tick dump dict with goal info from events.

    Modifies tick_data['a'] in place: sets goal/tid/dist/phase fields.
    Only uses factual event data — no position estimation.
    """
    t = tick_data["t"]
    agents = tick_data["a"]
    cols = ann["cols"]
    events = ann["events"]
    task_wps = ann["task_wps"]
    state = ann["agent_state"]

    # Process events up to this tick
    ptr = ann["event_ptr"]
    while ptr < len(events) and events[ptr][0] <= t:
        ev = events[ptr]
        t_ev, ag_id, task_id, ev_type = ev[0], ev[1], ev[2], ev[3]
        wps = task_wps.get(task_id, [])

        if ev_type == 1:
            # Task assigned
            state[ag_id] = {"tid": task_id, "wp_idx": 0, "change_t": t_ev}
        elif ev_type in (2, 3, 4):
            # Waypoint reached — advance
            if ag_id in state and state[ag_id]["tid"] == task_id:
                st = state[ag_id]
                st["wp_idx"] = st.get("wp_idx", 0) + 1
                st["change_t"] = t_ev
                if st["wp_idx"] >= len(wps):
                    del state[ag_id]  # task completed
        ptr += 1
    ann["event_ptr"] = ptr

    # Annotate each agent
    for i, a in enumerate(agents):
        if i not in state:
            continue
        st = state[i]
        wps = task_wps.get(st["tid"], [])
        wp_idx = st["wp_idx"]
        if wp_idx >= len(wps):
            continue

        goal_loc = wps[wp_idx]
        row, col_pos = a[0], a[1]
        g_row = goal_loc // cols if cols > 0 else 0
        g_col = goal_loc % cols if cols > 0 else 0
        dist = abs(row - g_row) + abs(col_pos - g_col)

        # Auto-advance: if agent is at goal and grace period passed
        if dist == 0 and (t - st.get("change_t", 0)) > 3:
            st["wp_idx"] = wp_idx + 1
            st["change_t"] = t
            wp_idx += 1
            if wp_idx < len(wps):
                goal_loc = wps[wp_idx]
                g_row = goal_loc // cols if cols > 0 else 0
                g_col = goal_loc % cols if cols > 0 else 0
                dist = abs(row - g_row) + abs(col_pos - g_col)
            else:
                del state[i]
                continue

        # Set fields: [6]=goal, [7]=tid, [8]=dist, [10]=phase
        a[6] = goal_loc
        a[7] = st["tid"]
        a[8] = dist
        a[10] = wp_idx  # 0=pickup, 1+=delivery

    # Add per-tick task waypoint list for full overlay display
    # This lets LiveViz draw ALL waypoints (pickup + deliveries) simultaneously
    if ann.get("cols", 0) > 0:
        wp_map = {}  # agent_id → [wp0, wp1, ...]
        for i in state:
            st = state[i]
            wps = task_wps.get(st["tid"], [])
            if wps:
                wp_map[i] = wps
        if wp_map:
            tick_data["wps"] = wp_map


def _parse_summary(dirpath):
    """Parse summary.txt for suite/timestamp/git metadata."""
    sp = os.path.join(dirpath, "summary.txt")
    info = {}
    if os.path.exists(sp):
        try:
            with open(sp) as f:
                for line in f:
                    line = line.strip()
                    if "=" in line:
                        k, v = line.split("=", 1)
                        info[k.strip()] = v.strip()
        except OSError:
            pass
    return info


def _scan_flat_dir(dirpath, dirname):
    """Scan a flat results directory (e.g. results/latest/) for output JSONs."""
    json_files = [f for f in os.listdir(dirpath)
                  if f.endswith(".json") and not f.startswith("comments")]
    if not json_files:
        return None

    total_tasks = 0
    max_makespan = 0
    problems = []
    mtime = 0
    for jf in json_files:
        fp = os.path.join(dirpath, jf)
        mtime = max(mtime, os.path.getmtime(fp))
        try:
            with open(fp) as fh:
                d = json.load(fh)
            total_tasks += d.get("numTaskFinished", 0)
            max_makespan = max(max_makespan, d.get("makespan", 0))
            problems.append(jf.replace(".json", ""))
        except (json.JSONDecodeError, OSError):
            pass

    if not problems:
        return None

    # Parse summary.txt for better metadata
    summary = _parse_summary(dirpath)

    # Timestamp: index.html fmtTs() expects raw format "20260422_154406"
    raw_ts = summary.get("timestamp", "")
    if len(raw_ts) >= 15:
        ts = raw_ts  # Already in expected format
    else:
        from datetime import datetime
        ts = datetime.fromtimestamp(mtime).strftime("%Y%m%d_%H%M%S")

    suite = summary.get("suite", dirname)
    git_hash = summary.get("git_hash", summary.get("commit", ""))[:7]
    branch = summary.get("branch", "")
    dirty = summary.get("dirty", "false").lower() in ("true", "1", "yes")

    return {
        "id": f"flat_{dirname}",
        "timestamp": ts,
        "git": git_hash,
        "branch": branch,
        "suite": suite,
        "ticks": int(summary.get("ticks", max_makespan)),
        "tasks": total_tasks,
        "dirty": dirty,
        "wall_s": 0,
        "dir": dirname,
        "_flat": True,
    }


def list_runs():
    base = os.path.join(PROJECT_DIR, RESULTS_DIR)
    runs = []

    # 1. Scan results/runs/ (legacy meta.json structure)
    runs_dir = os.path.join(base, "runs")
    if os.path.isdir(runs_dir):
        for name in os.listdir(runs_dir):
            meta_path = os.path.join(runs_dir, name, "meta.json")
            if os.path.exists(meta_path):
                try:
                    meta = json.load(open(meta_path))
                    total_tasks = sum(p.get("tasks", 0) for p in meta.get("problems", []))
                    runs.append({
                        "id": meta.get("run_id", name),
                        "timestamp": meta.get("timestamp", ""),
                        "git": meta.get("git_hash_short", ""),
                        "branch": meta.get("git_branch", ""),
                        "suite": meta.get("suite", ""),
                        "ticks": meta.get("sim_ticks", 0),
                        "tasks": total_tasks,
                        "dirty": meta.get("git_dirty", False),
                        "wall_s": meta.get("total_time_s", 0),
                        "dir": name,
                    })
                except (json.JSONDecodeError, OSError):
                    pass

    # 2. Scan results/ flat subdirectories (latest, baseline, etc.)
    #    Skip if runs/ already has entries (latest is a duplicate of the most recent run)
    skip_dirs = {"runs"}
    has_runs = len(runs) > 0
    if os.path.isdir(base):
        for name in os.listdir(base):
            if name in skip_dirs or name.startswith("."):
                continue
            if has_runs and name == "latest":
                continue  # latest duplicates the most recent run
            dirpath = os.path.join(base, name)
            if not os.path.isdir(dirpath):
                continue
            entry = _scan_flat_dir(dirpath, name)
            if entry:
                runs.append(entry)

    runs.sort(key=lambda r: r.get("timestamp", ""), reverse=True)
    comments = load_comments()
    for r in runs:
        r["comment"] = comments.get(r["id"], "")
    return runs


def find_run_dir(run_id):
    base = os.path.join(PROJECT_DIR, RESULTS_DIR)

    # Check results/runs/<id>
    runs_dir = os.path.join(base, "runs")
    if os.path.isdir(runs_dir):
        d = os.path.join(runs_dir, run_id)
        if os.path.isdir(d):
            return d
        for name in os.listdir(runs_dir):
            if run_id in name:
                return os.path.join(runs_dir, name)

    # Check flat dirs: results/<id> (strip flat_ prefix)
    flat_name = run_id.replace("flat_", "", 1) if run_id.startswith("flat_") else run_id
    d = os.path.join(base, flat_name)
    if os.path.isdir(d):
        return d

    return None


def list_maps():
    maps = []
    base = os.path.join(PROJECT_DIR, MAPS_DIR)
    for root, dirs, files in os.walk(base):
        for f in files:
            if f.endswith(".map"):
                rel = os.path.relpath(os.path.join(root, f), PROJECT_DIR)
                maps.append({"name": f.replace(".map", ""), "path": rel})
    for f in os.listdir(LIVEVIZ_DIR):
        if f.endswith(".map"):
            maps.append({"name": f.replace(".map", ""), "path": f"scripts/liveviz/{f}"})
    return maps


def extract_tick_json(line):
    """Extract the first valid JSON object from a line that may have interleaved text."""
    depth = 0
    for i, ch in enumerate(line):
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
        if depth == 0 and i > 0:
            return line[:i + 1]
    return None


class LiveVizHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=LIVEVIZ_DIR, **kwargs)

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_POST(self):
        path = urllib.parse.urlparse(self.path).path
        if path.startswith("/api/run/") and path.endswith("/comment"):
            run_id = path[len("/api/run/"):-len("/comment")]
            length = int(self.headers.get("Content-Length", 0))
            body = self.rfile.read(length).decode("utf-8")
            try:
                data = json.loads(body)
                comment = data.get("comment", "").strip()
                comments = load_comments()
                if comment:
                    comments[run_id] = comment
                else:
                    comments.pop(run_id, None)
                save_comments(comments)
                self._json_response({"ok": True, "comment": comment})
            except Exception as e:
                self._json_response({"error": str(e)}, 400)
        else:
            self.send_response(404)
            self.end_headers()

    def do_GET(self):
        path = urllib.parse.urlparse(self.path).path

        if path == "/api/runs":
            self._json_response(list_runs())

        elif path == "/api/maps":
            self._json_response(list_maps())

        elif path.startswith("/api/run/") and path.endswith("/meta"):
            run_id = path[len("/api/run/"):-len("/meta")]
            run_dir = find_run_dir(run_id)
            if run_dir:
                mp = os.path.join(run_dir, "meta.json")
                if os.path.exists(mp):
                    self._json_response(json.load(open(mp)))
                    return
            self._json_response({"error": "not found"}, 404)

        elif path.startswith("/api/run/") and path.endswith("/analysis"):
            run_id = path[len("/api/run/"):-len("/analysis")]
            run_dir = find_run_dir(run_id)
            if run_dir:
                ap = os.path.join(run_dir, "analysis.json")
                if os.path.exists(ap):
                    self._json_response(json.load(open(ap)))
                    return
            self._json_response({"error": "not found"}, 404)

        elif path.startswith("/api/run/") and "/problems" in path:
            run_id = path[len("/api/run/"):-len("/problems")]
            run_dir = find_run_dir(run_id)
            if run_dir:
                seen = {}
                for f in sorted(os.listdir(run_dir)):
                    if f.endswith(".log"):
                        name = f.replace(".log", "")
                        has_ticks = False
                        with open(os.path.join(run_dir, f)) as lf:
                            for line in lf:
                                if '"_td":1' in line:
                                    has_ticks = True
                                    break
                        seen[name] = has_ticks or seen.get(name, False)
                    elif f.endswith(".json") and not f.startswith("comments") and not f.startswith("meta") and not f.startswith("analysis"):
                        name = f.replace(".json", "")
                        if name not in seen:
                            seen[name] = False  # no native tick dump for this problem
                problems = [{"name": n, "has_ticks": ht} for n, ht in sorted(seen.items())]
                self._json_response(problems)
            else:
                self._json_response({"error": "not found"}, 404)

        elif path.startswith("/api/run/") and "/ticks" in path:
            parts = path[len("/api/run/"):].split("/ticks")
            run_id = parts[0]
            problem_filter = parts[1].lstrip("/") if len(parts) > 1 and parts[1].lstrip("/") else None
            run_dir = find_run_dir(run_id)
            if not run_dir:
                self._json_response({"error": "not found"}, 404)
                return

            self.send_response(200)
            self.send_header("Content-Type", "application/x-ndjson")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()

            count = 0

            # Build goal annotation from output JSON events (real event data).
            # This enriches native tick dump with goal info without any RLE reconstruction.
            goal_annotator = None
            prob_name = problem_filter or ""
            json_path = os.path.join(run_dir, f"{prob_name}.json") if prob_name else None
            if json_path and os.path.exists(json_path):
                try:
                    goal_annotator = _build_goal_annotator(json_path)
                except Exception:
                    pass

            # Stream native tick dump from .log / .ndjson files
            for f in sorted(os.listdir(run_dir)):
                if not (f.endswith(".log") or f.endswith(".ndjson")):
                    continue
                if problem_filter and not f.startswith(problem_filter):
                    continue
                try:
                    with open(os.path.join(run_dir, f)) as lf:
                        for line in lf:
                            if '"_td":1' not in line:
                                continue
                            chunk = extract_tick_json(line.strip())
                            if chunk:
                                try:
                                    td = json.loads(chunk)
                                    # Annotate with goal data from events
                                    if goal_annotator:
                                        _annotate_goals(td, goal_annotator)
                                    self.wfile.write((json.dumps(td) + "\n").encode())
                                    count += 1
                                except (json.JSONDecodeError, BrokenPipeError):
                                    pass
                except BrokenPipeError:
                    return

            if count == 0:
                self.wfile.write(b'{"error":"no native tick dump. Build with -DENABLE_TICK_DUMP=ON and re-run."}\n')

        elif path.startswith("/api/map/"):
            map_path = urllib.parse.unquote(path[len("/api/map/"):])
            full = os.path.join(PROJECT_DIR, map_path)
            if os.path.exists(full) and full.endswith(".map"):
                self.send_response(200)
                self.send_header("Content-Type", "text/plain")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                with open(full, "rb") as f:
                    self.wfile.write(f.read())
            else:
                self._json_response({"error": "map not found"}, 404)
        else:
            super().do_GET()

    def _json_response(self, data, status=200):
        body = json.dumps(data, default=str).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Content-Length", len(body))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format, *args):
        pass


def main():
    parser = argparse.ArgumentParser(description="LiveViz server")
    parser.add_argument("--port", type=int, default=8002)
    args = parser.parse_args()

    server = http.server.HTTPServer(("", args.port), LiveVizHandler)
    print(f"[LiveViz] Dashboard: http://localhost:{args.port}/index.html")
    print(f"[LiveViz] Visualizer: http://localhost:{args.port}/liveviz.html")
    print(f"[LiveViz] API: /api/runs, /api/maps, /api/run/<id>/ticks")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[LiveViz] Stopped")


if __name__ == "__main__":
    main()
