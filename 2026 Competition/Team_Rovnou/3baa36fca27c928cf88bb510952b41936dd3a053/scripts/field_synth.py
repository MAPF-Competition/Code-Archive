#!/usr/bin/env python3
"""Empirical Flow Equilibration primitive (ROOT_IMPROVEMENT_PLAN §4 F1).

Consumes measured per-edge directional flow and produces deterministic penalty
updates. This is intentionally a pure, small core: the outer loop decides which
probe runs to launch and how to line-search alpha against numTaskFinished.
"""

from __future__ import annotations

import argparse
import dataclasses
import re
import sys
from collections import defaultdict
from typing import DefaultDict, Iterable


@dataclasses.dataclass(frozen=True)
class EdgeFlow:
    a: int
    b: int
    ab: int
    ba: int

    @property
    def counterflow(self) -> int:
        return min(self.ab, self.ba)


PenaltyKey = tuple[int, int] | tuple[str, int]


def clamp(value: int, max_penalty: int) -> int:
    return max(0, min(value, max_penalty))


def synthesize_penalties(
    edges: Iterable[EdgeFlow],
    queue_cells: Iterable[int],
    *,
    counterflow_scale: int = 1,
    queue_penalty: int = 1,
    max_penalty: int = 255,
) -> dict[PenaltyKey, int]:
    penalties: DefaultDict[PenaltyKey, int] = defaultdict(int)
    for edge in edges:
        if edge.counterflow <= 0:
            continue
        if edge.ab == edge.ba:
            # Ambiguous tie: both directions are equally responsible, so keep
            # the update conservative and wait for another probe.
            continue
        minority = (edge.a, edge.b) if edge.ab < edge.ba else (edge.b, edge.a)
        penalties[minority] += edge.counterflow * counterflow_scale

    for cell in queue_cells:
        penalties[("cell", int(cell))] += queue_penalty

    return {key: clamp(value, max_penalty) for key, value in penalties.items()}


_TOP_RE = re.compile(r"\((\d+),(\d+),(\d+),(\d+)\)")


def parse_flowsum_lines(lines: Iterable[str]) -> list[EdgeFlow]:
    edges: list[EdgeFlow] = []
    for line in lines:
        if "[FLOWSUM]" not in line:
            continue
        for a, b, ab, ba in _TOP_RE.findall(line):
            edges.append(EdgeFlow(int(a), int(b), int(ab), int(ba)))
    return edges


def parse_queue_cells(text: str) -> list[int]:
    if not text:
        return []
    return [int(token) for token in re.split(r"[,\s]+", text.strip()) if token]


def format_penalties(penalties: dict[PenaltyKey, int]) -> str:
    rows = []
    for key, value in sorted(penalties.items(), key=lambda item: str(item[0])):
        if isinstance(key[0], str):
            rows.append(f"cell,{key[1]},{value}")
        else:
            rows.append(f"edge,{key[0]},{key[1]},{value}")
    return "\n".join(rows)


def self_test() -> None:
    edge = EdgeFlow(a=0, b=1, ab=9, ba=3)
    out = synthesize_penalties([edge], [5], counterflow_scale=2, queue_penalty=4)
    assert out[(1, 0)] == 6
    assert out[("cell", 5)] == 4


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("log", nargs="*", help="run logs containing [FLOWSUM] lines")
    parser.add_argument("--queue-cells", default="")
    parser.add_argument("--counterflow-scale", type=int, default=1)
    parser.add_argument("--queue-penalty", type=int, default=1)
    parser.add_argument("--max-penalty", type=int, default=255)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args(argv)

    if args.self_test:
        self_test()
        return 0

    if args.log:
        lines: list[str] = []
        for path in args.log:
            with open(path, encoding="utf-8") as fh:
                lines.extend(fh)
    else:
        lines = list(sys.stdin)
    penalties = synthesize_penalties(
        parse_flowsum_lines(lines),
        parse_queue_cells(args.queue_cells),
        counterflow_scale=args.counterflow_scale,
        queue_penalty=args.queue_penalty,
        max_penalty=args.max_penalty,
    )
    print(format_penalties(penalties))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
