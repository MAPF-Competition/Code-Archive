# rovnou Interfaces

The public seam is value-oriented:

- `EpisodeConfig::resolve` freezes dev env overrides once.
- `FleetState` is copied through controller decisions instead of mutated in place.
- `SupplyLedger`, `GuidePathPool`, `CommitPipeline`, and `ReservationTable` return updated values.
- `exec` reads staged actions and emits GO/STOP masks only.
- `fast` owns PIBT stepping and guide cursor movement.
