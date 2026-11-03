# MAPF/LoRR domain adapter

**Status:** stub. The MAPF/LoRR adapter starts in **Phase 4**.

Per `docs/implementation/phase1.md` §1L and §1O, MAPF/LoRR logic must
**not** appear in `kernel-core`. The closure substrate (Phase 2),
local forcing operator (Phase 3), and the warehouse-specific time-
expanded ILP (Phase 4) all live in this domain crate when they land.

## What lives here (eventually)

Per `docs/lorr/03_porting_handover_from_arc_agi3.md` §4, only the
following lifts from `arc-agi3`:

- `src/types.rs` — simulator types (`CellId`, `Orient`, `RobotAction`,
  `OngoingTask`, etc.).
- `src/parse.rs` — instance file parsers (.map / .agents / .tasks /
  .json).
- `src/engine.rs` — the bit-exact `tick` port of the C++ start-kit.
- `tests/parity_toy_100.rs` — the 100-tick bit-exact parity test.
- `tests/tick_semantics.rs` — 20 unit tests covering the five C++
  semantic gotchas in 03 §3.
- `instances/toy_100/` and `fixtures/toy_100_reference/` data.

**Anything else from `arc-agi3` is off-limits** (closure substrate,
master LP, pricing, column gen, kernel scaffolding, old anchors). Per
03 §6: "If you find yourself reading old-anchor code to 'see how
they did it', stop." Build the substrate, master LP, pricing, and
Dantzig–Wolfe iteration **fresh** against `01_problem_formulation.md`
§6.1–§6.3 and `02_engg_anchor.md` §12.

## Phase boundaries (from CLAUDE.md §6)

| Phase | What lands here |
|---|---|
| 1 | nothing (stub only — this README) |
| 2 | nothing (closure algebra is generic, in `kernel-core`) |
| 3 | nothing (local forcing operator is generic) |
| 4 | simulator port + time-expanded ILP substrate + Dantzig–Wolfe |
| 5 | ReplayPASS (against the C++ start-kit) + DualPASS (LP duals) |
| 6 | Walsh receipt residual hookup |

Until Phase 4 lands, this directory is a deliberate empty marker
documenting the boundary. Do not add files here that aren't covered
by the roadmap above.
