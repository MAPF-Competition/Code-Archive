#!/usr/bin/env python3
"""Разбор out.json для валидации disabling-agents (scheduling-18).

Выводит по прогону: finished, ошибки, per-agent доля времени без задачи (-1),
число эпизодов -1 (>= min_len тиков), сводку парковки по флоту.

Usage: analyze_schedule.py out.json [--min-episode 20] [--per-agent]
"""
import argparse
import json
import sys


def parse_schedule(entry: str, horizon: int):
    """'0:-1,10:5,390:-1,420:36' -> список (tick, task)."""
    points = []
    for chunk in entry.split(","):
        tick_str, task_str = chunk.split(":")
        points.append((int(tick_str), int(task_str)))
    points.append((horizon, None))
    return points


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("out_json")
    ap.add_argument("--min-episode", type=int, default=20,
                    help="минимальная длина -1-эпизода (тиков), чтобы считать его парковкой")
    ap.add_argument("--per-agent", action="store_true")
    args = ap.parse_args()

    data = json.load(open(args.out_json))
    horizon = data.get("makespan", 0)
    finished = data.get("numTaskFinished")
    print(f"file={args.out_json}")
    print(f"makespan={horizon} finished={finished} "
          f"scheduleErrors={data.get('numScheduleErrors')} "
          f"plannerErrors={data.get('numPlannerErrors')} "
          f"entryTimeouts={data.get('numEntryTimeouts')}")

    schedules = data.get("actualSchedule", [])
    total_idle_ticks = 0
    total_ticks = 0
    fleet_episodes = 0
    per_agent = []
    for agent, entry in enumerate(schedules):
        points = parse_schedule(entry, horizon)
        idle = 0
        episodes = 0
        for (tick, task), (next_tick, _) in zip(points, points[1:]):
            span = next_tick - tick
            if task == -1:
                idle += span
                if span >= args.min_episode:
                    episodes += 1
        total_idle_ticks += idle
        total_ticks += horizon
        fleet_episodes += episodes
        per_agent.append((agent, idle, episodes))

    if total_ticks > 0:
        print(f"fleet idle(-1) share={total_idle_ticks / total_ticks:.3f} "
              f"episodes(>={args.min_episode}t)={fleet_episodes}")
    if args.per_agent:
        for agent, idle, episodes in per_agent:
            share = idle / horizon if horizon else 0.0
            print(f"  a{agent:<3} idle={idle:<6} share={share:.3f} episodes={episodes}")

    errors = data.get("errors", [])
    invalid = [e for e in errors if "wait" not in str(e[-1]).lower()]
    if invalid:
        print(f"NON-WAIT ERRORS ({len(invalid)}):")
        for e in invalid[:10]:
            print("  ", e)
    return 0


if __name__ == "__main__":
    sys.exit(main())
