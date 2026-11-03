//! Mode-coefficient witness (Walsh verification).
//!
//! Per `docs/implementation/phase0.md` §0H. Phase 0 only defines the schema;
//! the actual finite Walsh verifier with Hadamard residual = 0 lands in
//! commit 5 per §0K and `docs/anchors/00_math_anchor.md` §5, §12.
//!
//! Coefficients are exact dyadic rationals (`numerator / 2^denom_log2`)
//! because finite Walsh expansions of finite Boolean observables have
//! coefficients in `2^{-n} \mathbb Z` — see math anchor §12. Floats are
//! forbidden (engg anchor §15.1; phase0.md §0Q).

use crate::canonical::{CValue, CanonicalEncode};

/// Active Walsh support entry: a finite subset `A ⊆ {0, ..., depth-1}`
/// represented as a sorted list of indices.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModeSupport {
    /// Sorted, unique indices (validated at the `WalshDecoder` layer).
    pub indices: Vec<u32>,
}

impl CanonicalEncode for ModeSupport {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ModeSupport".into(),
            fields: vec![(
                "indices".into(),
                CValue::List(
                    self.indices
                        .iter()
                        .map(|i| CValue::U64(*i as u64))
                        .collect(),
                ),
            )],
        }
    }
}

/// Exact dyadic-rational coefficient `numerator / 2^denom_log2`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DyadicRational {
    pub numerator: i64,
    pub denom_log2: u32,
}

impl CanonicalEncode for DyadicRational {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "DyadicRational".into(),
            fields: vec![
                ("denom_log2".into(), CValue::U64(self.denom_log2 as u64)),
                ("numerator".into(), CValue::I64(self.numerator)),
            ],
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModeCoefficientWitness {
    pub finite_depth: u64,
    pub support: Vec<ModeSupport>,
    pub coefficients: Vec<DyadicRational>,
}

impl CanonicalEncode for ModeCoefficientWitness {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ModeCoefficientWitness".into(),
            fields: vec![
                (
                    "coefficients".into(),
                    CValue::List(
                        self.coefficients
                            .iter()
                            .map(|c| c.canonical_value())
                            .collect(),
                    ),
                ),
                ("finite_depth".into(), CValue::U64(self.finite_depth)),
                (
                    "support".into(),
                    CValue::List(self.support.iter().map(|s| s.canonical_value()).collect()),
                ),
            ],
        }
    }
}
