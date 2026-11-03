#!/usr/bin/env python3
"""LoRR competition API helper: token refresh, private submissions, scores.

Usage:
  python3 utils/lorr_api.py subs            # list our submissions + status
  python3 utils/lorr_api.py eval [N]       # per-instance evaluation_data of Nth-latest Succeed (default 0)
  python3 utils/lorr_api.py board          # Combined leaderboard top 10 + our per-instance scores
  python3 utils/lorr_api.py refresh        # mint fresh JWT via GitHub cookies (playwright)

Token: ~/.lorr_token.json (raw JWT, expires ~daily; auth header is
x-access-token, NOT Bearer). Cookies for refresh:
~/fun/robot_runner/submit_queue/github_cookies.json.

The evaluation_data field is how we know the FROZEN eval instance configs
(teamSize+makespan per instance — see EXPERIMENTS.md). The eval overwrites
protected files (default_planner/ incl const.h) — see AUDIT/protected memory.
"""
import json, sys, urllib.request, urllib.parse, base64, datetime, os

BASE = "https://www.leagueofrobotrunners.org"
TOKEN_PATH = os.path.expanduser("~/.lorr_token.json")
BASE_NAME = "LORR26_janwan2003"
COMP_ID = "69ddc7598fc62aa3a2f634ad"


def token():
    raw = open(TOKEN_PATH).read().strip()
    t = json.loads(raw)["accessToken"] if raw.startswith("{") else raw
    p = t.split(".")[1]; p += "=" * (-len(p) % 4)
    exp = json.loads(base64.urlsafe_b64decode(p))["exp"]
    if datetime.datetime.fromtimestamp(exp) < datetime.datetime.now():
        sys.exit("token expired — run: python3 utils/lorr_api.py refresh")
    return t


def get(path, auth=True, **params):
    url = BASE + path + ("?" + urllib.parse.urlencode(params) if params else "")
    req = urllib.request.Request(url)
    if auth:
        req.add_header("x-access-token", token())
    return json.load(urllib.request.urlopen(req, timeout=30))


def subs():
    d = get("/api/my_subs", base_name=BASE_NAME, page=0)["submissions"]
    d.sort(key=lambda s: s.get("date", ""), reverse=True)
    for s in d[:10]:
        print(s["date"][:19], s.get("evaluated_branch"), s.get("tag"), "|",
              s.get("submission_status"), "| sha:", (s.get("commit_sha") or "")[:8])


def eval_data(idx=0):
    d = get("/api/my_subs", base_name=BASE_NAME, page=0)["submissions"]
    d.sort(key=lambda s: s.get("date", ""), reverse=True)
    ok = [s for s in d if s.get("submission_status") == "Succeed"]
    s = ok[idx]
    print(s["date"][:19], s["evaluated_branch"], s["tag"], "sha:", s["commit_sha"][:8])
    e = s["evaluation_data"]
    if isinstance(e, str):
        e = json.loads(e)
    for r in sorted(e, key=lambda r: r["task"]):
        print(f"  {r['task']:10} agents={r['teamSize']:>6} ticks={r['makespan']:>6} "
              f"done={r['numTaskFinished']:>6} timeouts={r['numEntryTimeouts']} "
              f"errs={r['numScheduleErrors']+r['numPlannerErrors']}")


def board():
    d = get(f"/api/leader_board", auth=False, track="Combined", comp_id=COMP_ID)["leader_board"]
    rows = sorted(d["All"], key=lambda t: -t["final_score"])
    for i, t in enumerate(rows[:10], 1):
        print(i, t["name"], t["final_score"], t["sub_date"][:10])
    me = [t for t in rows if "Kwaterki" in t["name"]]
    if me:
        print("us:", json.dumps({k: round(v["score"], 3)
              for k, v in me[0]["score_details"].items()}))


def refresh():
    sys.path.insert(0, os.path.expanduser("~/fun/robot_runner/submit_queue"))
    import asyncio
    from refresh_token import get_new_jwt
    cookies = json.loads(open(os.path.expanduser(
        "~/fun/robot_runner/submit_queue/github_cookies.json")).read())
    jwt = asyncio.run(get_new_jwt(cookies))
    open(TOKEN_PATH, "w").write(jwt)
    print("token refreshed, saved to", TOKEN_PATH)


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "subs"
    if cmd == "subs": subs()
    elif cmd == "eval": eval_data(int(sys.argv[2]) if len(sys.argv) > 2 else 0)
    elif cmd == "board": board()
    elif cmd == "refresh": refresh()
    else: sys.exit(__doc__)
