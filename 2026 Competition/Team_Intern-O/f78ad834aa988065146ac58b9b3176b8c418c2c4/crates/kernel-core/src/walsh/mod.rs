//! Finite Walsh / Hadamard verification.
//!
//! Per `docs/implementation/phase0.md` §0K and `docs/anchors/00_math_anchor.md`
//! §5, §12. Phase 0 ships a tiny verifier that:
//!
//! 1. Applies `H_n` to an integer value vector `v` (the "fast Walsh-Hadamard
//!    transform").
//! 2. Computes `f_num = H_n v`, the numerator of the Walsh coefficients
//!    (denominator is `2^n` implicitly).
//! 3. Reconstructs `v_recon = (H_n f_num) / 2^n`.
//! 4. Asserts the residual `v - v_recon == 0` (math anchor §12 / engg anchor
//!    §15.7).
//!
//! For finite Boolean observables the round-trip is exact because
//! `H_n H_n^T = 2^n I` and integer inputs produce an integer numerator
//! divisible by `2^n` after the second multiplication.
//!
//! Phase 0 caps `depth ≤ 8` (vectors up to 256 entries); larger depths
//! are not needed for the §0O XOR fixture and would require overflow
//! analysis we defer until the Walsh integration with MAPF/LoRR (Phase 6).

mod hadamard;
mod verifier;

pub use hadamard::{hadamard_apply, hadamard_residual, walsh_forward, walsh_inverse};
pub use verifier::{verify_finite_walsh, WalshError, WalshReport, MAX_PHASE0_DEPTH};
