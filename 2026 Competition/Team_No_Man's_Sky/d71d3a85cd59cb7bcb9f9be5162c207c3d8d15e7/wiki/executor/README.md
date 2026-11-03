# Executor Wiki

Maintained executor memory. Use this directory for execution policies, STEP and
TICK dispatch, micro/inheritance behavior, staged-action constraints, and
reservation semantics at execution time.

## Pages

- [dispatch.md](dispatch.md) - current executor notes, prefix constraints, and
  executor backlog.

## Source Backing

Executor claims often depend on simulator invariants. Prefer code evidence from
`solution/src/executor/`, `src/Simulator.cpp`, and the problem docs before using
older experiment notes.
