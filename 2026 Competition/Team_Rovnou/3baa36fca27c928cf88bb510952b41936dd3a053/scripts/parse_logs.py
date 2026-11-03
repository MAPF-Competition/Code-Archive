#!/usr/bin/env python3
"""Parse LORR26 mixed-format log files into unified ndjson.

Three patterns:
  A: [Tag] key=value ...         → custom stderr tags
  B: [timestamp] [thread] [level] message  → Boost.Log
  C: {"_obs":1,...}              → structured obs events (pass through)

Usage:
  python3 scripts/parse_logs.py results/latest/warehouse_small_200.log > parsed.ndjson
  cat results/latest/*.log | python3 scripts/parse_logs.py - > all.ndjson
"""

import json
import re
import sys


# Pattern A: [Tag] or [Tag::SubTag] followed by message
# Examples: [CorridorRegistry] 135 corridors, 270 entry edges
#           [Entry::initialize] oracle done in 1ms landmarks=56
PAT_A = re.compile(r'^\[(\w+(?:::\w+)?)\]\s+(.*)')

# Pattern B: Boost.Log format
# [2026-04-01 11:59:13.671561] [0x00007e06e712d740] [info]    message
PAT_B = re.compile(
    r'^\[(\d{4}-\d{2}-\d{2}\s+\d{2}:\d{2}:\d{2}\.\d+)\]'
    r'\s+\[0x[0-9a-fA-F]+\]'
    r'\s+\[(\w+)\]\s+(.*)'
)

# Pattern C: Already-structured JSON obs event
PAT_C = re.compile(r'^\{.*"_obs"\s*:\s*1')

# Key-value extraction from message bodies
KV_PAT = re.compile(r'(\w+)=([^\s,]+)')


def parse_kv(msg: str) -> dict:
    """Extract key=value pairs from a message string."""
    kv = {}
    for m in KV_PAT.finditer(msg):
        key, val = m.group(1), m.group(2)
        # Try numeric conversion
        try:
            if '.' in val:
                kv[key] = float(val)
            else:
                kv[key] = int(val)
        except ValueError:
            kv[key] = val.rstrip('%')
    return kv


def parse_line(line: str) -> dict | None:
    """Parse a single log line into a dict. Returns None for unparseable lines."""
    line = line.rstrip('\n\r')
    if not line or not line.strip():
        return None

    # Pattern C: structured JSON (pass through)
    if PAT_C.match(line):
        try:
            return json.loads(line)
        except json.JSONDecodeError:
            pass

    # Pattern A: [Tag] message
    m = PAT_A.match(line)
    if m:
        component = m.group(1)
        msg = m.group(2)
        result = {
            "source": "custom",
            "component": component,
            "msg": msg,
        }
        kv = parse_kv(msg)
        if kv:
            result["kv"] = kv
        return result

    # Pattern B: Boost.Log
    m = PAT_B.match(line)
    if m:
        timestamp = m.group(1)
        level = m.group(2)
        msg = m.group(3).strip()
        result = {
            "source": "boost",
            "timestamp": timestamp,
            "level": level,
            "msg": msg,
        }
        kv = parse_kv(msg)
        if kv:
            result["kv"] = kv
        return result

    # Fallback: raw line (CUDA banner, partial output, etc.)
    return {"source": "raw", "msg": line}


def main():
    import argparse
    parser = argparse.ArgumentParser(description="Parse LORR26 logs to ndjson")
    parser.add_argument("input", nargs="?", default="-",
                        help="Log file path, or - for stdin")
    parser.add_argument("--skip-raw", action="store_true",
                        help="Skip lines that don't match any pattern")
    args = parser.parse_args()

    if args.input == "-":
        f = sys.stdin
    else:
        f = open(args.input, "r")

    try:
        for line in f:
            result = parse_line(line)
            if result is None:
                continue
            if args.skip_raw and result.get("source") == "raw":
                continue
            print(json.dumps(result, ensure_ascii=False))
    finally:
        if f is not sys.stdin:
            f.close()


if __name__ == "__main__":
    main()
