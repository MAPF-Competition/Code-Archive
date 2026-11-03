# lorr-adapter

OPOCH LoRR/MAPF substrate adapter and Rust ↔ C++ FFI bridge.

This crate is the **per-domain adapter** for the warehouse MAPF benchmark
(League of Robot Runners 2026). It pairs the kernel's universal compiler
(`crates/kernel-core`, see `docs/anchors/02_engg_anchor.md` §5) with one
domain implementation of `ReplayablePacket`, plus the C ABI the C++
start-kit links against.

Per `CLAUDE.md` §4 #3, **no per-domain code lives in `kernel-core`**. The
kernel must not know what a "warehouse" or "robot" or "task" is. All MAPF
specifics — packet shape, primitive predicates, simulator port, substrate
construction, Dantzig-Wolfe master/pricing — live here.

## Status

This commit closes audit-register **A3** (scaffold). The crate builds as
both `cdylib` (for C++ to link against) and `rlib` (for Rust integration
tests). Every body is `unimplemented!()` or returns
`OpochStatus::NotImplemented`. No solver logic yet.

## Phase 4 dependents

| Audit item | What it adds here |
|---|---|
| A2.1 | Simulator port from arc-agi3 (`types.rs`, `parse.rs`, `engine.rs`, toy-100 parity test, tick-semantics tests). See `docs/lorr/03_porting_handover_from_arc_agi3.md` Appendix B. |
| A2.2 | Substrate solve — Dantzig-Wolfe master + per-agent oriented pricing via HiGHS (`docs/lorr/01_problem_formulation.md` §6.3). |
| A2.3 | FFI bodies wired to the substrate solve; `src/MAPFPlanner.cpp` calls into the cdylib. |
| A4   | ReplayPASS + DualPASS receipt emission per solve. |
| B1   | Geometric square-bubble collision predicate inside the substrate. |

## FFI surface

Mirrored 1:1 in `include/opoch_planner.h` for C++ consumers.

```c
typedef struct OpochPlannerCtx OpochPlannerCtx;
typedef enum { OPOCH_OK = 0, OPOCH_NOT_IMPLEMENTED = 1, ... } OpochStatus;

OpochPlannerCtx* opoch_planner_init(const char* shared_env_json);
OpochStatus      opoch_planner_plan(OpochPlannerCtx*, int time_limit_ms,
                                    int* out_actions_buf, int* out_len);
void             opoch_planner_free(OpochPlannerCtx*);
```

The C++ side stays at the fixed `Prepare_Your_Submission.md` signatures.
This crate's cdylib provides the planning body.

## Do not implement here (yet)

Per `CLAUDE.md` §6 Phase 4 ordering: **land the simulator port and bit-exact
parity gate before writing any substrate code.** Do not add `closure_substrate.rs`,
`master_lp.rs`, or `pricing.rs` shapes here without first re-reading the
porting handover (`docs/lorr/03_porting_handover_from_arc_agi3.md` §6 — old-anchor
modules will drift you). Design those modules fresh from the new anchors.

## Build

```
cargo build -p lorr-adapter --release
# produces target/release/liblorr_adapter.{dylib,so}  +  liblorr_adapter.rlib
cargo test -p lorr-adapter
```
