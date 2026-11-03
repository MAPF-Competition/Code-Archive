# Scheduler Wiki

Maintained scheduler memory. Use this directory for task assignment,
source-weight / queue-lookahead experiments, and scheduler-specific map-family
tradeoffs.

## Pages

- [assignment.md](assignment.md) - current scheduler default and historical
  scheduler evidence.

## Source Backing

Current defaults come from `kDefaults.scheduler` in
[solution/src/utils/config.hpp](../../solution/src/utils/config.hpp). Historical
claims from `solution/readme/` and `solution/research/_archive/` should be
rechecked before they drive code.
