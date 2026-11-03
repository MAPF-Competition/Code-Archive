# Porting handover — what to lift from arc-agi3

Date: 2026-04-25
Scope: **simulator porting only.** This doc tells you (a) where the C++ LoRR start-kit lives, (b) what semantics it has, and (c) what's already been ported to Rust and is bit-exact-verified. **It does NOT tell you how to design the kernel, the substrate, or the solver — those are determined by `docs/anchors/` + `docs/lorr/01_problem_formulation.md`, period.**

---

## 1. What this is for

The LoRR competition uses a specific C++ simulator. Whatever your kernel produces (per-tick joint actions or H-tick schedules), the simulator's `tick` semantics are the ground truth: positions advance, collisions are rejected, tasks complete, the pool reveals — all according to a specific phase order and rule set.

You need three things from the old work:

1. **The simulator's exact semantics** — to declare correct primitive predicates, to write a correct `tick`, and to define `Legal` / `G` / `Score` faithfully.
2. **A working Rust port** of `parse` (instance files → in-memory structs) and `tick` (the per-step transition), verified bit-exactly against the C++ reference trace.
3. **The toy-100 fixture + a C++ reference trace** so you have a small, fast bit-exact verification gate.

All three exist in `arc-agi3` and are anchor-neutral. Lift them.

Everything else in `arc-agi3` is structural to a different (now-superseded) anchor and you should ignore it.

---

## 2. Locations

```
/Users/ravishq/code/arc-agi3
```

| What | Path under arc-agi3 |
|---|---|
| C++ start-kit (vendored, pinned upstream `72b409f`, v2.1.2) | `kernel/vendor/lorr-start-kit/` |
| Vendor README + adaptation patches (Boost 1.90 build fix) | `kernel/vendor/lorr-start-kit/VENDOR_README.md` |
| toy-100 instance | `kernel/crates/warehouse_lorr/instances/toy_100/` |
| C++ reference trace (PIBT, 100 ticks on toy-100) | `kernel/crates/warehouse_lorr/fixtures/toy_100_reference/pibt_100ticks.json` |
| Rust types | `kernel/crates/warehouse_lorr/src/types.rs` |
| Rust parsers | `kernel/crates/warehouse_lorr/src/parse.rs` |
| Rust `tick` | `kernel/crates/warehouse_lorr/src/engine.rs` |
| Bit-exact C++ parity test | `kernel/crates/warehouse_lorr/tests/parity_toy_100.rs` |
| Unit tests on tick semantics (20 tests) | `kernel/crates/warehouse_lorr/tests/tick_semantics.rs` |

---

## 3. C++ semantic contract (you MUST match these)

The C++ files define the simulator. Whatever Rust you write, these are the bit-exact semantics:

| C++ file | What it defines |
|---|---|
| `CompetitionSystem.cpp:142-190` | Per-tick sequence: `move` → `update_tasks` → `reveal_tasks` |
| `ActionModel.h:50-71` | Per-action transition (FW / CR / CCR / W → new `(pos, orient)`) |
| `ActionModel.cpp:20-70` | Joint-action validity: bounds, Manhattan ≤ 1, obstacle, vertex collision, swap collision (with reverse-edge registration) |
| `TaskManager.cpp:14-62` | Schedule validation: pool membership, no double-assignment, stickiness |
| `TaskManager.cpp:125-153` | `check_finished_tasks`: post-move position vs `wp[idx_next_loc]`, advance idx, increment completion |
| `TaskManager.cpp:180-194` | `reveal_tasks`: cyclic top-up of the visible pool from `task_stream` |
| `Simulator.cpp:21-25` | All-Wait fallback when joint validity rejects |

**Five semantic gotchas you cannot guess from reading abstracted summaries** (each has a 1-line consequence):

1. **Tick is move-then-update.** Action moves the agent FIRST, then `update_tasks` checks `pos == wp` for completion. → If an agent starts AT a pickup cell and acts FW, it leaves before pickup fires. To pick up at the very first engine-tick from a starting cell that is the pickup, the action must be Wait.
2. **Stickiness.** Once `idx_next_loc > 0`, the schedule cannot reassign that robot until task completion. `validate_schedule` rejects the entire joint schedule if any agent is reassigned mid-task.
3. **Single-bad-schedule rejection.** If validation fails on ANY agent, the WHOLE schedule is dropped (current_assignment unchanged) — not per-agent.
4. **Reveal happens AFTER `check_finished`.** The just-finished task is removed BEFORE the reveal tops up the pool. Pool size stays at `pool_target`.
5. **Joint-move all-Wait fallback.** If `is_valid_joint` rejects, ALL agents Wait. Not just the offenders.

These are properties of the C++ simulator, not of any anchor. Whatever your kernel does, your `tick` must reproduce them exactly.

The 100-tick parity test in `tests/parity_toy_100.rs` runs the C++ trace's actions through the Rust `tick` and asserts identical post-tick state for all 100 agents. **Land this test very early in your repo** — it catches semantic drift instantly.

---

## 4. What to copy verbatim

These five files are anchor-neutral. They mirror the C++ start-kit. Lift them as-is, rename modules to fit your layout:

- `kernel/crates/warehouse_lorr/src/types.rs` — `CellId`, `Orient`, `RobotAction`, `OngoingTask`, `WarehouseStatic`, `WarehouseCtx`, `ScheduleSlot`, `WarehouseInstance`, etc.
- `kernel/crates/warehouse_lorr/src/parse.rs` — `parse_map`, `parse_agents`, `parse_tasks`, `parse_config`, `build_initial_ctx`, `load_instance`.
- `kernel/crates/warehouse_lorr/src/engine.rs` — `tick(instance, ctx, actions, schedule) → ctx'`. The reference port of the C++ tick semantics.
- `kernel/crates/warehouse_lorr/tests/parity_toy_100.rs` — the bit-exact C++ parity test.
- `kernel/crates/warehouse_lorr/tests/tick_semantics.rs` — 20 unit tests covering each of the five semantic gotchas above plus standard cases.

Plus the data fixtures (binary, no anchor coupling):

- `kernel/crates/warehouse_lorr/instances/toy_100/` — the four instance files.
- `kernel/crates/warehouse_lorr/fixtures/toy_100_reference/pibt_100ticks.json` — the C++ reference trace.

---

## 5. Quick-start commands

To inspect the old repo from your new session:

```bash
# C++ source + vendor notes
ls /Users/ravishq/code/arc-agi3/kernel/vendor/lorr-start-kit/
cat /Users/ravishq/code/arc-agi3/kernel/vendor/lorr-start-kit/VENDOR_README.md

# Rust port files to lift
ls /Users/ravishq/code/arc-agi3/kernel/crates/warehouse_lorr/src/
ls /Users/ravishq/code/arc-agi3/kernel/crates/warehouse_lorr/tests/

# toy-100 fixture
ls /Users/ravishq/code/arc-agi3/kernel/crates/warehouse_lorr/instances/toy_100/
ls /Users/ravishq/code/arc-agi3/kernel/crates/warehouse_lorr/fixtures/toy_100_reference/
```

To copy in:

```bash
mkdir -p /Users/ravishq/code/opoch-singularity-lorr-2024/instances/toy_100/
cp /Users/ravishq/code/arc-agi3/kernel/crates/warehouse_lorr/instances/toy_100/* \
   /Users/ravishq/code/opoch-singularity-lorr-2024/instances/toy_100/

mkdir -p /Users/ravishq/code/opoch-singularity-lorr-2024/fixtures/toy_100_reference/
cp /Users/ravishq/code/arc-agi3/kernel/crates/warehouse_lorr/fixtures/toy_100_reference/* \
   /Users/ravishq/code/opoch-singularity-lorr-2024/fixtures/toy_100_reference/
```

To rebuild the C++ binary (only if you want to generate fresh reference traces — the existing one is sufficient for the parity test):

```bash
brew install boost cmake
cd /Users/ravishq/code/arc-agi3/kernel/vendor/lorr-start-kit/
# Apply the Boost 1.90 patch documented in VENDOR_README.md
cmake -B build && cmake --build build
./build/lifelong --inputFile <instance.json> --simulationTime <T> --planTimeLimit <ms> --output trace.json
```

---

## 6. What NOT to lift

Everything else in `arc-agi3` is built around a different (superseded) kernel architecture. It will pre-load you with mental models that conflict with `docs/anchors/` and `docs/lorr/01_problem_formulation.md`. Specifically: **don't read or port** any other Rust file from the old `warehouse_lorr` crate, any of the other `kernel_*` crates, or the old anchors / engineering plan / closure docs. Design the kernel and substrate fresh from the new anchors.

If you find yourself reading old-anchor code to "see how they did it", stop. The simulator port (§4) is the only piece that's portable; the rest is structural and will drift you.
