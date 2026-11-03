//! Finite information-matrix view — sparse engineering form of `I_n^∗`.
//!
//! Per `docs/anchors/05_canonical_math_anchor.md` §6 and
//! `docs/anchors/02_engg_anchor.md` §6.5. The actual present at degree `n`
//! is the rank-one projector `Π_n^∗ = 2^{-n} s_n s_n^⊤` over a closed mode
//! support `S_Π^△`. Engineering form: store the closed support, the
//! actuality row `s_∗|_{S_Π^△}`, the (sparse) Walsh coefficients, and the
//! pair indices that need the relation-consistency check
//! `s(A)·s(B) = s(A △ B)`. Never materialize the full `2^n × 2^n` matrix
//! for real packets.
//!
//! Phase 2E ships:
//!
//! - `ModeSupport` / `SupportStatus` — `DependencyOnly` /
//!   `ExactWalshTiny` / `ExactWalshFull` tags so adapters never claim
//!   exact Walsh support without computing it (Phase 6 strengthens
//!   `DependencyOnly` to `ExactWalshFull`).
//! - `FiniteInfoMatrixView` — `closed_support`, `coefficients`,
//!   `actuality_row`, `relation_pairs_to_check`, plus content hashes
//!   for the support and actuality row. Builders enforce shape
//!   invariants (length agreement, sign-row values).
//! - `RelationSupport` and `ensure_relation_pair` — lazy symmetric-
//!   difference closure: `(A, B) → A △ B` is registered only when the
//!   adapter requests the relation-consistency law.
//! - Tiny fixtures (`single_bit_view`, `xor2_view`, `xor4_view`,
//!   `verify_projector_idempotence`) that exercise the rank-one /
//!   pairwise-product law on closed supports of size `≤ 4` — they
//!   de-risk Phase 6 receipts before MAPF/LoRR scale.

pub mod errors;
pub mod finite_view;
pub mod mode_support;
pub mod relation;
pub mod tiny_fixtures;

pub use errors::InfoMatrixError;
pub use finite_view::FiniteInfoMatrixView;
pub use mode_support::{xor_walsh_subsets, ModeSupport, SupportStatus};
pub use relation::{ensure_relation_pair, RelationSupport};
pub use tiny_fixtures::{
    single_bit_view, tiny_walsh, verify_projector_idempotence, xor2_view, xor4_view,
};
