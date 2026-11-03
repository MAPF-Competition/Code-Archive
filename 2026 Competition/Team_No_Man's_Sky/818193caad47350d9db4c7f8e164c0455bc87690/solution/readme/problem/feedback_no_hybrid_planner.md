# Feedback: No Hybrid Planner Dispatch

Status: current project rule.

Do not implement a runtime planner switch by map type or test type, such as
"planner A on warehouse, planner B on iron". Choose one flagship configuration
or make a general mechanism that is not keyed to a specific map identity.

Allowed:

- Infrastructure that naturally depends on map geometry, such as heuristic
  matrix backend choice or guidance graph generation.
- A single global default selected after benchmark evidence.
- Runtime adaptation based on general measured conditions, if it is not a
  disguised map/test dispatch and is documented.

Disallowed:

- `if (map_type == ...) use planner X`.
- Per-map env dispatch in bridge code.
- Turning off a test to route around a weak planner.
