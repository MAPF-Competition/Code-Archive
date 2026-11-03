#!/usr/bin/env python3
import json
import sys


PREFIX = "[ROVNOU:CTR]"


def parse_counter_lines(text):
    rows = []
    for line in text.splitlines():
        if not line.startswith(PREFIX):
            continue
        rows.append(json.loads(line[len(PREFIX):].strip()))
    return rows


def main(argv):
    if len(argv) == 2 and argv[1] == "--self-test":
        rows = parse_counter_lines('[ROVNOU:CTR] {"supply_required":4}\n')
        assert rows == [{"supply_required": 4}]
        print("ctr_view self-test: ok")
        return 0
    if len(argv) != 2:
        print("usage: ctr_view.py <log>|--self-test", file=sys.stderr)
        return 2
    rows = parse_counter_lines(open(argv[1], errors="replace").read())
    total = {}
    for row in rows:
        for key, value in row.items():
            total[key] = total.get(key, 0) + value
    print(json.dumps(total, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
