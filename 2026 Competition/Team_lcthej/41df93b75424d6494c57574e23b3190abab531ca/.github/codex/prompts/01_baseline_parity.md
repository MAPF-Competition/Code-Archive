Implement a baseline-parity patch only.

Allowed changes:
- Make experimental paths opt-in only.
- Keep no-env behavior equivalent to default/baseline behavior.
- Add or update small static checks proving default-off behavior.
- Preserve all experimental code so it remains usable when explicitly enabled.

Forbidden changes:
- Do not implement new algorithms.
- Do not touch protected default planner/scheduler/executor implementation files.
- Do not add network dependencies or nonportable build flags.

Acceptance:
- `./compile.sh` succeeds when dependencies are available.
- Default/no-env behavior is baseline-parity.
- Static checks fail if an experimental path defaults enabled.
