//! Toy domain adapters used to validate the generic kernel.
//!
//! Per `docs/implementation/phase1.md` §1I. Phase 1 ships `CounterWorld`,
//! the smallest non-trivial `ReplayablePacket`. It exists ONLY to exercise
//! the kernel's generic semantic and replay layer end-to-end. It is not
//! the warehouse, not MAPF, not LoRR — those are Phase 4 territory and
//! must not appear in `kernel-core`.

mod counter_closure;
mod counter_residual;
mod counter_world;

pub use counter_closure::CounterClosureAdapter;
pub use counter_residual::CounterResidualProvider;
pub use counter_world::{
    CounterStep, CounterWorld, CounterWorldConfig, CounterWorldState, COUNTER_WORLD_DOMAIN,
};
