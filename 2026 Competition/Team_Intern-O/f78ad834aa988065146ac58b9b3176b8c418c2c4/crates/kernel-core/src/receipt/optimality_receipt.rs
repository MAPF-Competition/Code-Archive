//! Optimality verification receipt schema.
//!
//! Per `docs/implementation/phase0.md` §0J.
//!
//! The §0J validation rule for an OPTIMAL receipt is:
//!
//! - For maximization: `primal_value == upper_bound_value` ⇒ OptimalityPass.
//! - For minimization: `primal_value == lower_bound_value` ⇒ OptimalityPass.
//!
//! For MAPF/LoRR specifically (engg anchor §15.6, LoRR formulation §10):
//! `ReplayPASS ∧ DualPASS ⇒ OptimalityPASS`.
//!
//! Phase 0 only ships the schema; the certificate-checking driver lands
//! when MAPF/LoRR's optimization-substrate solve does (Phase 4).

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{Hash256, PacketId, SubstrateId, WitnessId};
use crate::packet::ObjectiveSense;

use super::envelope::Check;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OptimalityReceipt {
    pub packet_id: PacketId,
    pub substrate_id: SubstrateId,
    pub witness_id: WitnessId,

    pub primal_value: CValue,
    pub upper_bound_value: CValue,
    pub objective_sense: ObjectiveSense,

    pub certificate_kind: CertificateKind,
    pub certificate_hash: Hash256,

    pub checks: Vec<Check>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CertificateKind {
    /// Brute-force enumeration of a finite feasible set.
    ExhaustiveFinite,
    /// Linear programming dual value attests the bound.
    DualLinearProgram,
    /// Cut-based bound (e.g. min-cut of a flow network).
    CutBound,
    /// Substrate matrix is totally unimodular ⇒ LP relax is exact.
    TotalUnimodularity,
    /// Conflict closure proves no improving extension exists.
    ConflictClosure,
    /// Domain-specific certificate (must be reproducible from the
    /// substrate; see engg anchor §15.6).
    DomainSpecific(String),
}

impl CertificateKind {
    pub fn as_str(&self) -> &str {
        match self {
            Self::ExhaustiveFinite => "exhaustive_finite",
            Self::DualLinearProgram => "dual_linear_program",
            Self::CutBound => "cut_bound",
            Self::TotalUnimodularity => "total_unimodularity",
            Self::ConflictClosure => "conflict_closure",
            Self::DomainSpecific(s) => s.as_str(),
        }
    }
}

impl CanonicalEncode for CertificateKind {
    fn canonical_value(&self) -> CValue {
        CValue::Text(self.as_str().to_string())
    }
}

impl CanonicalEncode for OptimalityReceipt {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "OptimalityReceipt".into(),
            fields: vec![
                (
                    "certificate_hash".into(),
                    self.certificate_hash.canonical_value(),
                ),
                (
                    "certificate_kind".into(),
                    self.certificate_kind.canonical_value(),
                ),
                (
                    "checks".into(),
                    CValue::List(self.checks.iter().map(|c| c.canonical_value()).collect()),
                ),
                (
                    "objective_sense".into(),
                    self.objective_sense.canonical_value(),
                ),
                ("packet_id".into(), self.packet_id.canonical_value()),
                ("primal_value".into(), self.primal_value.clone()),
                ("substrate_id".into(), self.substrate_id.canonical_value()),
                ("upper_bound_value".into(), self.upper_bound_value.clone()),
                ("witness_id".into(), self.witness_id.canonical_value()),
            ],
        }
    }
}
