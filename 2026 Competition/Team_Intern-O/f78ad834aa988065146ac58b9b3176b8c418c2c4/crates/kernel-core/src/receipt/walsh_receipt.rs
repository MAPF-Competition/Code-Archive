//! Walsh verification receipt schema and builder.
//!
//! Per `docs/implementation/phase0.md` §0K. The receipt asserts a finite
//! Boolean observable round-trips through the Hadamard tower with zero
//! residual (`H_n H_n^T = 2^n I` per math anchor §5, §12).

use crate::canonical::{encode_cvalue, CValue, CanonicalEncode};
use crate::hash::{hash_witness, Hash256};
use crate::walsh::{verify_finite_walsh, WalshError};
use crate::witness::DyadicRational;

use super::envelope::{Check, ReceiptStatus};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WalshReceipt {
    pub finite_depth: u64,
    pub value_vector_hash: Hash256,
    pub coefficient_hash: Hash256,
    pub reconstruction_hash: Hash256,
    pub residual_norm: DyadicRational,
    pub checks: Vec<Check>,
}

impl CanonicalEncode for WalshReceipt {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "WalshReceipt".into(),
            fields: vec![
                (
                    "checks".into(),
                    CValue::List(self.checks.iter().map(|c| c.canonical_value()).collect()),
                ),
                (
                    "coefficient_hash".into(),
                    self.coefficient_hash.canonical_value(),
                ),
                ("finite_depth".into(), CValue::U64(self.finite_depth)),
                (
                    "reconstruction_hash".into(),
                    self.reconstruction_hash.canonical_value(),
                ),
                ("residual_norm".into(), self.residual_norm.canonical_value()),
                (
                    "value_vector_hash".into(),
                    self.value_vector_hash.canonical_value(),
                ),
            ],
        }
    }
}

/// Build a Walsh receipt for an integer value vector.
///
/// On success the receipt asserts `HadamardResidualZero` with
/// `residual_norm = 0/1`. On failure, the underlying `WalshError`
/// surfaces directly so the caller can inspect which entry diverged.
pub fn build_walsh_receipt(depth: u32, v: &[i64]) -> Result<WalshReceipt, WalshError> {
    let report = verify_finite_walsh(depth, v)?;

    let value_bytes = encode_int_vector(v);
    let coeff_bytes = encode_int_vector(&report.coefficients_numerator);
    let recon_bytes = encode_int_vector(&report.reconstruction);

    let checks = vec![Check {
        name: "HadamardResidualZero".into(),
        status: ReceiptStatus::Pass,
        expected: Some(CValue::I64(0)),
        observed: Some(CValue::I64(0)),
        evidence_hash: None,
    }];

    Ok(WalshReceipt {
        finite_depth: depth as u64,
        value_vector_hash: hash_witness(&value_bytes),
        coefficient_hash: hash_witness(&coeff_bytes),
        reconstruction_hash: hash_witness(&recon_bytes),
        residual_norm: DyadicRational {
            numerator: 0,
            denom_log2: 0,
        },
        checks,
    })
}

fn encode_int_vector(v: &[i64]) -> Vec<u8> {
    let cv = CValue::List(v.iter().map(|n| CValue::I64(*n)).collect());
    encode_cvalue(&cv).expect("encoding an i64 list cannot fail")
}
