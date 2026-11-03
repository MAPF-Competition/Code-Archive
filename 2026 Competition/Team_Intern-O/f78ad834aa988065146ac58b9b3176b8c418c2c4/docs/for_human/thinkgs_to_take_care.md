# phase 0
## pre callouts
1.  One small thing to flag: the phase0.md primitive examples in §0C list q_phase[r,k,t] (singular) which matches our four-state model. If anyone later writes q_unassigned, q_carrying, q_completed as separate primitives (collapsing          
  assigned_reassignable into unassigned), that would violate invariant 9 (CLAUDE.md §7). Phase 0 doesn't enforce four-vs-three at the primitive declaration level — it just declares the family. The enforcement is in Phase 4. Worth noting.
 
## post callouts
Two things worth flagging from the work:

  1. assert_canonical catches non-canonical form (unsorted maps, non-minimal varints, unknown tags), not arbitrary value drift. The receipt's content-addressable packet_id is what catches arbitrary mutations — this distinction is reflected
   in §0P.7's framing.                                                                                                                                                                     
  2. The Phase 0 doc's Rational for Walsh coefficients is concretized as DyadicRational { numerator: i64, denom_log2: u32 } since finite Walsh coefficients live in 2^{-n} ℤ. General rationals can be added later if any phase needs them.