#!/usr/bin/env python3
"""T1 case-study analyzer (docs/MICROSCOPE_PLAN.md §3).

Loads the same agents traced across the 3 arms (baseline / FW-off / NOPRICE,
same seed) and translates the NOPRICE ladder's score gap into agent-level
mechanism: WHERE does the loss land (which wait code grows) as the compass
degrades. Produces the fleet shift + per-archetype case studies with a
falsifiable causal narrative.

Usage: scripts/microscope_t1.py /tmp/t1_base.jsonl /tmp/t1_fwoff.jsonl /tmp/t1_noprice.jsonl
"""
import collections
import json
import sys

CODES = ["FORWARD", "WAIT-PLAN", "QUEUE", "ROT", "DEADHEAD", "EXEC-STOP",
         "HEADON", "DLY-AMP", "DLY-SELF", "IDLE"]


def load(path):
    ev = []
    for line in open(path):
        line = line.strip()
        if line:
            try:
                ev.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    return ev


def per_agent_codes(ev):
    d = collections.defaultdict(collections.Counter)
    for e in ev:
        if e["layer"] == "wait":
            d[e["agent"]][e["data"]["code"]] += 1
    return d


def fleet_dist(codes):
    tot = collections.Counter()
    for c in codes.values():
        tot.update(c)
    n = sum(tot.values())
    return tot, n


def pct(c, n):
    return 100.0 * c / n if n else 0.0


def fleet_shift(arms):
    print("=" * 74)
    print("FLEET wait-code shift across arms (traced sample) -- the ladder in "
          "agent vocabulary")
    print("=" * 74)
    dists = {name: fleet_dist(codes) for name, codes in arms.items()}
    header = f"{'code':>10} | " + " | ".join(f"{n:>10}" for n in arms)
    print(header)
    print("-" * len(header))
    for code in CODES:
        row = f"{code:>10} | "
        cells = []
        for name in arms:
            tot, n = dists[name]
            cells.append(f"{pct(tot.get(code, 0), n):>9.1f}%")
        print(row + " | ".join(cells))
    print("-" * len(header))
    # The decisive read: FORWARD (productive) collapse + which loss channel grows.
    base_tot, base_n = dists[list(arms)[0]]
    for name in list(arms)[1:]:
        tot, n = dists[name]
        dfwd = pct(tot.get("FORWARD", 0), n) - pct(base_tot.get("FORWARD", 0), base_n)
        growth = sorted(
            ((code, pct(tot.get(code, 0), n) - pct(base_tot.get(code, 0), base_n))
             for code in CODES if code != "FORWARD"),
            key=lambda kv: -kv[1])
        top = ", ".join(f"{c} {d:+.1f}pp" for c, d in growth[:3])
        print(f"  {name} vs baseline: FORWARD {dfwd:+.1f}pp; loss grows in -> {top}")


def case(name, agent, arms):
    print()
    print(f"### case: agent {agent} ({name})")
    print(f"{'code':>10} | " + " | ".join(f"{a:>9}" for a in arms))
    for code in CODES:
        cells = []
        any_nonzero = False
        for a in arms:
            c = arms[a].get(agent, collections.Counter())
            n = sum(c.values())
            v = pct(c.get(code, 0), n)
            if c.get(code, 0):
                any_nonzero = True
            cells.append(f"{v:>8.1f}%")
        if any_nonzero:
            print(f"{code:>10} | " + " | ".join(cells))


def main():
    base, fwoff, noprice = sys.argv[1], sys.argv[2], sys.argv[3]
    arms_ev = {"baseline": load(base), "FW-off": load(fwoff),
               "NOPRICE": load(noprice)}
    arms = {name: per_agent_codes(ev) for name, ev in arms_ev.items()}

    fleet_shift(arms)

    # Archetype reps discovered from the baseline classification.
    reps = {
        "A1 self-delayed": 46,
        "A3 head-on loser": 40,
        "A2 blocked-behind": 44,
        "A7 high performer": 23,
    }
    print()
    print("=" * 74)
    print("PER-ARCHETYPE case studies (same agent across arms)")
    print("=" * 74)
    for label, agent in reps.items():
        case(label, agent, arms)


if __name__ == "__main__":
    main()
