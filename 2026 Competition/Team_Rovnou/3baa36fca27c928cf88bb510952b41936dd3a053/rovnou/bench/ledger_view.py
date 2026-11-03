#!/usr/bin/env python3
import json
import sys


PREFIX = "[ROVNOU:LEDGER]"


def parse_ledger_lines(text):
    rows = []
    for line in text.splitlines():
        if not line.startswith(PREFIX):
            continue
        rows.append(json.loads(line[len(PREFIX):].strip()))
    return rows


def supply_ratios(rows):
    out = []
    for row in rows:
        required = row.get("supply_required", 0)
        processed = row.get("supply_processed", 0)
        out.append(1.0 if required == 0 else processed / required)
    return out


def main(argv):
    if len(argv) == 2 and argv[1] == "--self-test":
        rows = parse_ledger_lines(
            '[ROVNOU:LEDGER] {"supply_required":4,"supply_processed":3}\n')
        assert supply_ratios(rows) == [0.75]
        print("ledger_view self-test: ok")
        return 0
    if len(argv) != 2:
        print("usage: ledger_view.py <log>|--self-test", file=sys.stderr)
        return 2
    rows = parse_ledger_lines(open(argv[1], errors="replace").read())
    print(json.dumps({"supply_ratio": supply_ratios(rows)}, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
