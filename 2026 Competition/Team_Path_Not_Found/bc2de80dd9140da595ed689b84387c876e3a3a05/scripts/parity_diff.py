#!/usr/bin/env python3
"""
Trace-parity diff for the LoRR 2026 executor track (gate G1).

Compares two evaluation-output JSON files (stock vs custom executor build) for
BIT-IDENTICAL executor behaviour on the fields that define executor output:

    numTaskFinished, actualPaths, plannerPaths, events

Usage:
    parity_diff.py compare STOCK.json CUSTOM.json [--label NAME]
    parity_diff.py delays  INSTANCE.json          [--label NAME]

`compare` prints per-field diffs on mismatch and exits 1; exits 0 when every
compared field is identical.
`delays` always exits 0; it prints a WARNING line when the instance injects
delays (delayConfig.pDelay > 0, or a top-level `delay`/`deltaTime` entry).

Standard library only (json, argparse, sys).
"""
import sys
import json
import argparse

# Fields whose byte-for-byte equality defines executor-behaviour parity.
COMPARE_FIELDS = ("numTaskFinished", "actualPaths", "plannerPaths", "events")

WINDOW = 25  # chars of context shown around the first differing character


def _load(path):
    with open(path, "r") as fh:
        return json.load(fh)


def _first_diff_char(a, b):
    """Index of the first differing character; len(shorter) if one is a prefix."""
    n = min(len(a), len(b))
    for i in range(n):
        if a[i] != b[i]:
            return i
    return n if len(a) != len(b) else -1


def _report_string_array(name, A, B, out):
    """Compare two arrays of per-agent strings. Return True if identical."""
    if A is None or B is None:
        if A is None and B is None:
            return True
        out.append("  [%s] present in only one output (stock=%s, custom=%s)"
                   % (name,
                      "MISSING" if A is None else "present",
                      "MISSING" if B is None else "present"))
        return False

    ok = True
    if len(A) != len(B):
        ok = False
        out.append("  [%s] agent-count differs: stock=%d custom=%d"
                   % (name, len(A), len(B)))

    diffs = [i for i in range(min(len(A), len(B))) if A[i] != B[i]]
    if diffs:
        ok = False
        out.append("  [%s] %d differing agent path(s); first %d index(es): %s"
                   % (name, len(diffs), min(5, len(diffs)), diffs[:5]))
        idx = diffs[0]
        s, c = A[idx], B[idx]
        pos = _first_diff_char(s, c)
        lo = max(0, pos - WINDOW)
        out.append("    first differing agent %d: char position %d "
                   "(stock len=%d, custom len=%d)"
                   % (idx, pos, len(s), len(c)))
        out.append("      stock : ...%s" % repr(s[lo:pos + WINDOW]))
        out.append("      custom: ...%s" % repr(c[lo:pos + WINDOW]))
    return ok


def _report_events(A, B, out):
    """Compare the events arrays (list of [timestep, agent, task, seq])."""
    if A is None or B is None:
        if A is None and B is None:
            return True
        out.append("  [events] present in only one output (stock=%s, custom=%s)"
                   % ("MISSING" if A is None else "present",
                      "MISSING" if B is None else "present"))
        return False
    if A == B:
        return True

    ok = True
    if len(A) != len(B):
        ok = False
        out.append("  [events] count differs: stock=%d custom=%d" % (len(A), len(B)))
    diffs = [i for i in range(min(len(A), len(B))) if A[i] != B[i]]
    if diffs:
        ok = False
        out.append("  [events] %d differing event(s); first %d index(es): %s"
                   % (len(diffs), min(5, len(diffs)), diffs[:5]))
        i0 = diffs[0]
        out.append("    first differing event %d: stock=%s custom=%s"
                   % (i0, A[i0], B[i0]))
    return ok


def cmd_compare(args):
    label = args.label or "%s|%s" % (args.stock, args.custom)
    try:
        a = _load(args.stock)
        b = _load(args.custom)
    except Exception as exc:  # noqa: BLE001 - report any load failure as a mismatch
        print("  [load] could not read outputs for %s: %s" % (label, exc))
        return 1

    out = []
    ok = True

    ntf_a, ntf_b = a.get("numTaskFinished"), b.get("numTaskFinished")
    if ntf_a != ntf_b:
        ok = False
        out.append("  [numTaskFinished] stock=%s custom=%s" % (ntf_a, ntf_b))

    ok = _report_string_array("actualPaths", a.get("actualPaths"),
                              b.get("actualPaths"), out) and ok
    ok = _report_string_array("plannerPaths", a.get("plannerPaths"),
                              b.get("plannerPaths"), out) and ok
    ok = _report_events(a.get("events"), b.get("events"), out) and ok

    if not ok:
        print("\n".join(out))
        return 1
    return 0


def cmd_delays(args):
    label = args.label or args.instance
    try:
        d = _load(args.instance)
    except Exception as exc:  # noqa: BLE001
        print("WARNING  %s  could not read instance for delay check: %s" % (label, exc))
        return 0

    warn = []
    dc = d.get("delayConfig")
    if isinstance(dc, dict):
        try:
            pdelay = float(dc.get("pDelay", 0) or 0)
        except (TypeError, ValueError):
            pdelay = 0.0
        if pdelay > 0:
            warn.append("delayConfig.pDelay=%s (seed=%s)"
                        % (dc.get("pDelay"), dc.get("seed")))
    for key in ("delay", "deltaTime"):
        if d.get(key):
            warn.append("%s=%s" % (key, d[key]))

    if warn:
        print("WARNING  %s  injects delays: %s" % (label, "; ".join(warn)))
        print("         -> parity still expected: the delay stream is seeded, "
              "so both builds see the identical delay sequence.")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_cmp = sub.add_parser("compare", help="compare two output JSONs")
    p_cmp.add_argument("stock")
    p_cmp.add_argument("custom")
    p_cmp.add_argument("--label", default="")
    p_cmp.set_defaults(func=cmd_compare)

    p_del = sub.add_parser("delays", help="warn if an instance injects delays")
    p_del.add_argument("instance")
    p_del.add_argument("--label", default="")
    p_del.set_defaults(func=cmd_delays)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
