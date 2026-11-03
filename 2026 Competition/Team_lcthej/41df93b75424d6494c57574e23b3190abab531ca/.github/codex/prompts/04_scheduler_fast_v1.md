Design a guarded scheduler candidate, but do not merge it without paired evidence.

Constraints:
- Candidate must be opt-in and have safe fallback to default scheduling.
- Preserve valid opened tasks and current assignments.
- Assign only revealed, unopened, unclosed, unassigned tasks.
- Never duplicate task assignment.
- If validation, timing, or bucket evidence is uncertain, return default behavior.
- Do not modify planner/executor protected internals.

Experiment rule:
- One PR equals one hypothesis.
- Run paired local matrix and gate before any online submission.
- Online submission may validate only this scheduler hypothesis, not additional timing or executor changes.
