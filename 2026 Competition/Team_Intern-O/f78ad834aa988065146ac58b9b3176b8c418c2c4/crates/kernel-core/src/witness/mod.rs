//! Witness types.
//!
//! Per `docs/implementation/phase0.md` §0H. A witness is the object that a
//! later receipt replays or verifies. Phase 0 defines the shapes; specific
//! domains (Phase 4 MAPF/LoRR adapter) populate them.
//!
//! Four witness shapes correspond to the engineering anchor's solver modes:
//!
//! | Witness               | Solver mode                                  |
//! |-----------------------|----------------------------------------------|
//! | `ActionStream`        | Replay-and-isolation (engg anchor §8.1)      |
//! | `Assignment`          | Optimization-substrate (engg anchor §8.2)    |
//! | `Schedule`            | MAPF/LoRR-shaped optimization-substrate      |
//! | `ModeCoefficients`    | Walsh verification (math anchor §12)         |
//!
//! All witness types are canonical-encodable. Their hashes (computed under
//! the witness domain prefix per `crate::hash`) become `WitnessId`s carried
//! by replay and optimality receipts.

mod action_stream;
mod assignment;
mod mode_coefficients;
mod schedule;

pub use action_stream::ActionStreamWitness;
pub use assignment::AssignmentWitness;
pub use mode_coefficients::{DyadicRational, ModeCoefficientWitness, ModeSupport};
pub use schedule::ScheduleWitness;

use crate::canonical::{CValue, CanonicalEncode};

/// Top-level witness sum.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Witness {
    ActionStream(ActionStreamWitness),
    Assignment(AssignmentWitness),
    Schedule(ScheduleWitness),
    ModeCoefficients(ModeCoefficientWitness),
}

impl CanonicalEncode for Witness {
    fn canonical_value(&self) -> CValue {
        let (kind, payload) = match self {
            Self::ActionStream(w) => ("action_stream", w.canonical_value()),
            Self::Assignment(w) => ("assignment", w.canonical_value()),
            Self::Schedule(w) => ("schedule", w.canonical_value()),
            Self::ModeCoefficients(w) => ("mode_coefficients", w.canonical_value()),
        };
        CValue::Struct {
            type_name: "Witness".into(),
            fields: vec![
                ("kind".into(), CValue::Text(kind.into())),
                ("payload".into(), payload),
            ],
        }
    }
}
