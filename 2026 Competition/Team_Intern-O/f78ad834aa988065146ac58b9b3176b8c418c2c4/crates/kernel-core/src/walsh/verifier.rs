//! Finite Walsh verifier driver.
//!
//! Per `docs/implementation/phase0.md` §0K. The driver enforces the Phase 0
//! depth cap (`MAX_PHASE0_DEPTH`), validates input shape, and asserts the
//! Hadamard residual is identically zero.

use std::fmt;

use super::hadamard::{walsh_forward, walsh_inverse};

/// Maximum Walsh depth permitted by Phase 0 (`2^8 = 256` value-vector
/// entries). Larger depths require overflow analysis and arrive in
/// Phase 6 alongside the MAPF/LoRR Walsh integration.
pub const MAX_PHASE0_DEPTH: u32 = 8;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WalshError {
    DepthExceedsLimit { depth: u32, limit: u32 },
    WrongValueVectorLength { expected: usize, got: usize },
    NonZeroResidual { index: usize, residual: i64 },
}

impl fmt::Display for WalshError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::DepthExceedsLimit { depth, limit } => {
                write!(f, "Walsh depth {depth} exceeds Phase 0 limit {limit}")
            }
            Self::WrongValueVectorLength { expected, got } => write!(
                f,
                "Walsh value vector has length {got}, expected {expected}"
            ),
            Self::NonZeroResidual { index, residual } => write!(
                f,
                "Hadamard residual at index {index} is {residual}, expected 0"
            ),
        }
    }
}

impl std::error::Error for WalshError {}

/// Output of a successful finite Walsh verification.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WalshReport {
    pub depth: u32,
    /// `2^n × f̂` — exact integer numerators of the Walsh coefficients.
    pub coefficients_numerator: Vec<i64>,
    /// `v_recon = (H_n × coefficients_numerator) / 2^n`. Equals input `v`
    /// when `Ok`.
    pub reconstruction: Vec<i64>,
}

/// Verify the Hadamard round-trip identity for an integer value vector.
///
/// Computes `f_num = H_n v`, then `v_recon = (H_n f_num) / 2^n`, and
/// asserts `v - v_recon == 0` per math anchor §12.
pub fn verify_finite_walsh(depth: u32, v: &[i64]) -> Result<WalshReport, WalshError> {
    if depth > MAX_PHASE0_DEPTH {
        return Err(WalshError::DepthExceedsLimit {
            depth,
            limit: MAX_PHASE0_DEPTH,
        });
    }
    let expected_len: usize = 1 << depth;
    if v.len() != expected_len {
        return Err(WalshError::WrongValueVectorLength {
            expected: expected_len,
            got: v.len(),
        });
    }
    let coefficients_numerator = walsh_forward(depth, v);
    let reconstruction = walsh_inverse(depth, &coefficients_numerator);
    for (i, (a, b)) in v.iter().zip(&reconstruction).enumerate() {
        if a != b {
            return Err(WalshError::NonZeroResidual {
                index: i,
                residual: a - b,
            });
        }
    }
    Ok(WalshReport {
        depth,
        coefficients_numerator,
        reconstruction,
    })
}
