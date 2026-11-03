//! `ClosureCompiler` — the bounded-iteration backward closure
//! `B_0 → B_1 → … → μT_G`.
//!
//! Per `docs/implementation/phase2.md` §7 and `docs/anchors/02_engg_anchor.md`
//! §3. The compiler builds the least goal-closed transition algebra of
//! the packet by:
//!
//! 1. Seeding `B_0` from the caller's primitives, goal, and decomposed
//!    score components (each becomes a `ClosedPredicate` with the
//!    appropriate `PredicateOrigin`).
//! 2. Adding one `Legal(·, a)` predicate per action schema that the
//!    `PullbackProvider` exposes.
//! 3. Iterating up to `max_depth` rounds of "snapshot the current
//!    predicates, pull each one backward through every action schema,
//!    deduplicate by canonical hash, add only new predicates" — exactly
//!    the math of `B_{k+1} = Alg(B_k ∪ {f∘F_a} ∪ {Legal(·,a)})`.
//! 4. Stopping early on `FixedPoint` (no new predicates added in the
//!    last round) or `Bounded` (`max_depth` reached with predicates
//!    still arriving).
//! 5. Computing the substrate hash over the canonical body view.
//!
//! ## Determinism
//!
//! The compiler imposes a deterministic iteration order so that the same
//! `(input, pullback_provider)` always produces byte-identical
//! `substrate_hash` regardless of how the adapter implements
//! `action_schemas()` ordering or how Rust hashes `PredicateId`:
//!
//! - Action schemas are sorted by canonical bytes once and reused.
//! - At each generation, predicates are snapshotted then sorted by their
//!   canonical hash before the pullback loop.
//! - New predicates are inserted into `predicates` in iteration order;
//!   the canonical body view sorts them again at hash time, so storage
//!   order does not affect identity.
//!
//! ## Pullback failure handling
//!
//! - `PullbackError::UnsupportedPrimitive` — the adapter is signalling
//!   "this primitive cannot be pulled through this action; that's
//!   expected, no edge generated". Recovered: the compiler skips the
//!   edge and moves on.
//! - Any other `PullbackError` (`UnknownActionSchema`, `MissingParameter`,
//!   `Custom`, `PrimitiveNotIntercepted`) is treated as a genuine
//!   adapter bug: closure aborts with `ClosureError::PullbackFailed`.

use crate::canonical::CanonicalEncode;
use crate::hash::{PacketId, SemanticsId, SubstrateId};
use crate::semantics::{BoolExpr, IntExpr};

use super::dependency_graph::{DependencyEdge, DependencyGraph};
use super::errors::ClosureError;
use super::generation::ClosureGeneration;
use super::normalize::enc_bytes;
use super::predicate::{ClosedExpr, ClosedPredicate, ClosedValueKind, PredicateOrigin};
use super::pullback::{ActionSchema, PullbackError, PullbackProvider};
use super::substrate::{ClosureStatus, ClosureSubstrate, SUBSTRATE_VERSION_V0};

// ---------------------------------------------------------------------------
// PrimitiveSeed / ClosureInput
// ---------------------------------------------------------------------------

/// Caller-supplied primitive seed: the primitive's expression form plus
/// its declared value kind. The compiler tags it with
/// `PredicateOrigin::Primitive` and adds it to `B_0`.
#[derive(Debug, Clone)]
pub struct PrimitiveSeed {
    pub expr: ClosedExpr,
    pub value_kind: ClosedValueKind,
}

/// Input bundle for `ClosureCompiler::compile`.
///
/// `goal` is a single Boolean predicate; if the packet has no useful
/// goal, pass `BoolExpr::Const(true)` (the math is degenerate but
/// well-typed). `score_components` is the decomposed score per
/// phase2.md §8 — each is an `IntExpr` tagged
/// `ClosedValueKind::ScoreComponent`. `max_depth` must be ≥ 1.
#[derive(Debug, Clone)]
pub struct ClosureInput {
    pub packet_id: PacketId,
    pub semantics_id: SemanticsId,
    pub primitives: Vec<PrimitiveSeed>,
    pub goal: BoolExpr,
    pub score_components: Vec<IntExpr>,
    pub max_depth: u64,
}

// ---------------------------------------------------------------------------
// ClosureCompiler
// ---------------------------------------------------------------------------

/// Zero-sized type implementing the bounded-iteration backward closure.
pub struct ClosureCompiler;

impl ClosureCompiler {
    /// Compile `Σ_Π = μT_G` from `input` using `pullback_provider` for
    /// the per-action symbolic preimages. See module docs for
    /// determinism and error-handling guarantees.
    pub fn compile<P: PullbackProvider>(
        input: ClosureInput,
        pullback_provider: &P,
    ) -> Result<ClosureSubstrate, ClosureError> {
        if input.max_depth == 0 {
            return Err(ClosureError::MaxDepthZero);
        }

        let mut substrate = empty_substrate(input.packet_id, input.semantics_id);

        // ---- B_0 seeds: primitives + goal + score components --------
        let mut gen0_added: Vec<_> = Vec::new();

        for seed in &input.primitives {
            let p = ClosedPredicate::build(
                seed.expr.clone(),
                seed.value_kind.clone(),
                PredicateOrigin::Primitive,
                0,
                vec![],
            )?;
            if try_add_predicate(&mut substrate, &p) {
                gen0_added.push(p.id);
                substrate.dependency_graph.add_node(p.id);
                substrate
                    .dependency_graph
                    .add_edge(DependencyEdge::primitive_seed(p.id));
            }
        }

        let goal_pred = ClosedPredicate::build(
            ClosedExpr::Bool(input.goal.clone()),
            ClosedValueKind::Bool,
            PredicateOrigin::Goal,
            0,
            vec![],
        )?;
        if try_add_predicate(&mut substrate, &goal_pred) {
            gen0_added.push(goal_pred.id);
            substrate.dependency_graph.add_node(goal_pred.id);
            substrate
                .dependency_graph
                .add_edge(DependencyEdge::goal_seed(goal_pred.id));
        }

        for score in &input.score_components {
            let p = ClosedPredicate::build(
                ClosedExpr::Int(score.clone()),
                ClosedValueKind::ScoreComponent,
                PredicateOrigin::Score,
                0,
                vec![],
            )?;
            if try_add_predicate(&mut substrate, &p) {
                gen0_added.push(p.id);
                substrate.dependency_graph.add_node(p.id);
                substrate
                    .dependency_graph
                    .add_edge(DependencyEdge::score_seed(p.id));
            }
        }

        // ---- Sorted action schemas (deterministic iteration order) --
        let mut schemas = pullback_provider.action_schemas();
        schemas.sort_by_cached_key(enc_bytes);

        // ---- B_0 seeds (cont.): Legal predicates --------------------
        for schema in &schemas {
            let legal_expr = pullback_provider
                .legal_expr(schema)
                .map_err(ClosureError::PullbackFailed)?;
            let p = ClosedPredicate::build(
                ClosedExpr::Bool(legal_expr),
                ClosedValueKind::Bool,
                PredicateOrigin::Legal {
                    action_schema_id: schema.id.clone(),
                },
                0,
                vec![],
            )?;
            if try_add_predicate(&mut substrate, &p) {
                gen0_added.push(p.id);
                substrate.dependency_graph.add_node(p.id);
                substrate
                    .dependency_graph
                    .add_edge(DependencyEdge::legal_seed(p.id, schema.id.clone()));
            }
        }

        let total_after_gen0 = substrate.predicates.len() as u64;
        substrate
            .generations
            .push(ClosureGeneration::new(0, gen0_added, total_after_gen0));

        // ---- Iteration B_k → B_{k+1} ---------------------------------
        let mut last_max_depth = 0;
        for depth in 0..input.max_depth {
            let next_depth = depth + 1;
            let mut new_added: Vec<_> = Vec::new();

            // Snapshot + canonical-sort the predicates we will pull this
            // round. Sorting by canonical hash bytes makes the iteration
            // order deterministic across rebuilds.
            let mut snapshot: Vec<ClosedPredicate> = substrate.predicates.clone();
            snapshot.sort_by_cached_key(|p| p.canonical_hash.as_bytes().to_vec());

            for source in &snapshot {
                for schema in &schemas {
                    let pulled = match pull_predicate(source, schema, pullback_provider) {
                        PullResult::Pulled(p) => p,
                        PullResult::Skipped => continue,
                        PullResult::Failed(e) => return Err(e),
                    };

                    let new_pred = ClosedPredicate::build(
                        pulled,
                        source.value_kind.clone(),
                        PredicateOrigin::Pullback {
                            source_predicate: source.id,
                            action_schema_id: schema.id.clone(),
                            source_depth: source.depth,
                        },
                        next_depth,
                        vec![source.id],
                    )?;

                    if try_add_predicate(&mut substrate, &new_pred) {
                        new_added.push(new_pred.id);
                        substrate.dependency_graph.add_node(new_pred.id);
                        substrate.dependency_graph.add_edge(DependencyEdge::pullback(
                            source.id,
                            new_pred.id,
                            schema.id.clone(),
                        ));
                    } else {
                        // The predicate already existed (pulled into a
                        // node we have); record the pullback edge so the
                        // dep graph captures the relation even when the
                        // node was seeded earlier.
                        substrate.dependency_graph.add_edge(DependencyEdge::pullback(
                            source.id,
                            new_pred.id,
                            schema.id.clone(),
                        ));
                    }
                }
            }

            let total = substrate.predicates.len() as u64;
            let no_new = new_added.is_empty();
            substrate
                .generations
                .push(ClosureGeneration::new(next_depth, new_added, total));

            last_max_depth = next_depth;
            if no_new {
                substrate.status = ClosureStatus::FixedPoint;
                substrate.reached_fixed_point = true;
                break;
            }
        }

        substrate.max_depth = last_max_depth;
        if !substrate.reached_fixed_point {
            substrate.status = ClosureStatus::Bounded;
        }

        // ---- Substrate hash -----------------------------------------
        let body_bytes = enc_bytes(&CanonicalBodyView(&substrate));
        substrate.substrate_hash = SubstrateId::from_canonical_bytes(&body_bytes);

        Ok(substrate)
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn empty_substrate(packet_id: PacketId, semantics_id: SemanticsId) -> ClosureSubstrate {
    ClosureSubstrate {
        packet_id,
        semantics_id,
        substrate_version: SUBSTRATE_VERSION_V0.into(),
        status: ClosureStatus::FixedPoint, // overwritten before return
        max_depth: 0,
        reached_fixed_point: false,
        predicates: vec![],
        generations: vec![],
        dependency_graph: DependencyGraph::new(),
        finite_info_view: None,
        substrate_hash: SubstrateId::from_canonical_bytes(&[]), // overwritten
    }
}

/// Append `pred` to `substrate.predicates` if a predicate with the same
/// `canonical_hash` is not already present. Returns `true` iff appended.
fn try_add_predicate(substrate: &mut ClosureSubstrate, pred: &ClosedPredicate) -> bool {
    if substrate
        .predicates
        .iter()
        .any(|p| p.canonical_hash == pred.canonical_hash)
    {
        false
    } else {
        substrate.predicates.push(pred.clone());
        true
    }
}

enum PullResult {
    Pulled(ClosedExpr),
    Skipped,
    Failed(ClosureError),
}

fn pull_predicate<P: PullbackProvider>(
    source: &ClosedPredicate,
    schema: &ActionSchema,
    provider: &P,
) -> PullResult {
    let result = match &source.expr {
        ClosedExpr::Bool(b) => provider.pullback_bool(b, schema).map(ClosedExpr::Bool),
        ClosedExpr::Int(i) => provider.pullback_int(i, schema).map(ClosedExpr::Int),
        ClosedExpr::Enum(e) => provider.pullback_enum(e, schema).map(ClosedExpr::Enum),
        ClosedExpr::Score(_) => {
            // Score aggregates are decomposed into IntExpr components
            // before closure (per phase2.md §8); a residual `Score`
            // expression in the closure is structurally inert. Skip.
            return PullResult::Skipped;
        }
    };
    match result {
        Ok(expr) => PullResult::Pulled(expr),
        Err(PullbackError::UnsupportedPrimitive { .. }) => PullResult::Skipped,
        Err(other) => PullResult::Failed(ClosureError::PullbackFailed(other)),
    }
}

/// Adapter that exposes only the body (no `substrate_hash` field) for
/// canonical encoding while computing the hash. Mirrors the helper in
/// `closure/substrate.rs` but lives here to avoid making it part of the
/// substrate's public API.
struct CanonicalBodyView<'a>(&'a ClosureSubstrate);

impl CanonicalEncode for CanonicalBodyView<'_> {
    fn canonical_value(&self) -> crate::canonical::CValue {
        self.0.canonical_body_value()
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::closure::action_schema_id::ActionSchemaId;
    use crate::closure::dependency_graph::DependencyKind;
    use crate::hash::Hash256;
    use crate::semantics::{BoolExpr, DomainArg, EnumExpr, IntExpr, PrimitiveId, PrimitiveRef};

    fn pkt() -> PacketId {
        PacketId::new(Hash256::new([1u8; 32]))
    }
    fn sem() -> SemanticsId {
        SemanticsId::new(Hash256::new([2u8; 32]))
    }

    /// CounterWorld-shaped test adapter: primitive `counter_eq[k]`
    /// (Bool), single action schema `Inc` with pullback
    /// `pullback(counter_eq[k], Inc) = counter_eq[k-1]`, bounded by
    /// k >= 0 (UnsupportedPrimitive returned at k=0 to terminate
    /// closure cleanly without artificial errors).
    struct IncWorld;

    fn inc_schema() -> ActionSchema {
        ActionSchema::nullary(ActionSchemaId::new("Inc").unwrap())
    }

    fn counter_eq(k: i64) -> BoolExpr {
        BoolExpr::Primitive(PrimitiveRef {
            id: PrimitiveId::new("counter_eq").unwrap(),
            args: vec![DomainArg::Int(k)],
        })
    }

    fn counter_int() -> IntExpr {
        IntExpr::PrimitiveInt(PrimitiveRef {
            id: PrimitiveId::new("counter").unwrap(),
            args: vec![],
        })
    }

    impl PullbackProvider for IncWorld {
        fn action_schemas(&self) -> Vec<ActionSchema> {
            vec![inc_schema()]
        }
        fn legal_expr(&self, _action: &ActionSchema) -> Result<BoolExpr, PullbackError> {
            Ok(BoolExpr::Const(true))
        }
        fn pullback_bool(
            &self,
            expr: &BoolExpr,
            action: &ActionSchema,
        ) -> Result<BoolExpr, PullbackError> {
            if let BoolExpr::Primitive(r) = expr {
                if r.id.as_str() == "counter_eq" {
                    if let Some(DomainArg::Int(k)) = r.args.first() {
                        if *k <= 0 {
                            return Err(PullbackError::UnsupportedPrimitive {
                                primitive: r.id.as_str().into(),
                                action_schema: action.id.as_str().into(),
                            });
                        }
                        return Ok(BoolExpr::Primitive(PrimitiveRef {
                            id: r.id.clone(),
                            args: vec![DomainArg::Int(k - 1)],
                        }));
                    }
                }
                return Err(PullbackError::UnsupportedPrimitive {
                    primitive: r.id.as_str().into(),
                    action_schema: action.id.as_str().into(),
                });
            }
            super::super::pullback::distribute_pullback_bool(self, expr, action)
        }
        fn pullback_int(
            &self,
            expr: &IntExpr,
            action: &ActionSchema,
        ) -> Result<IntExpr, PullbackError> {
            if let IntExpr::PrimitiveInt(r) = expr {
                if r.id.as_str() == "counter" {
                    // `counter` after Inc is `counter + 1`, so its
                    // backward pullback is `counter - 1`. Express as
                    // Sub(counter, Const(1)) — keeps the closure finite.
                    return Ok(IntExpr::Sub(
                        Box::new(IntExpr::PrimitiveInt(r.clone())),
                        Box::new(IntExpr::Const(1)),
                    ));
                }
                return Err(PullbackError::UnsupportedPrimitive {
                    primitive: r.id.as_str().into(),
                    action_schema: action.id.as_str().into(),
                });
            }
            super::super::pullback::distribute_pullback_int(self, expr, action)
        }
        fn pullback_enum(
            &self,
            expr: &EnumExpr,
            _action: &ActionSchema,
        ) -> Result<EnumExpr, PullbackError> {
            match expr {
                EnumExpr::Primitive(_) => Err(PullbackError::UnsupportedPrimitive {
                    primitive: "enum".into(),
                    action_schema: "Inc".into(),
                }),
            }
        }
    }

    // -- Basic invariants ---------------------------------------------

    #[test]
    fn rejects_max_depth_zero() {
        let input = ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![],
            goal: BoolExpr::Const(true),
            score_components: vec![],
            max_depth: 0,
        };
        let res = ClosureCompiler::compile(input, &IncWorld);
        assert_eq!(res.unwrap_err(), ClosureError::MaxDepthZero);
    }

    #[test]
    fn empty_input_yields_only_goal_and_legal_seeds() {
        let input = ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![],
            goal: BoolExpr::Const(true),
            score_components: vec![],
            max_depth: 1,
        };
        let s = ClosureCompiler::compile(input, &IncWorld).unwrap();
        // B_0 = { Const(true) goal, Const(true) legal-Inc } — but those
        // canonical-hash to the same expression, so dedup leaves one
        // predicate. Origin is whichever entered first (Goal here).
        assert_eq!(s.predicates.len(), 1);
        assert!(matches!(s.predicates[0].origin, PredicateOrigin::Goal));
        assert_eq!(s.status, ClosureStatus::FixedPoint);
        assert!(s.reached_fixed_point);
    }

    // -- Bounded closure ---------------------------------------------

    #[test]
    fn inc_closure_terminates_on_underflow() {
        // Goal counter_eq(3); pullback chain extends from the goal
        // backward as 3 → 2 → 1 → 0, then pullback of counter_eq(0)
        // returns UnsupportedPrimitive (k <= 0 in the adapter), so no
        // counter_eq(-1) is added and the closure reaches FixedPoint.
        let input = ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![],
            goal: counter_eq(3),
            score_components: vec![],
            max_depth: 10,
        };
        let s = ClosureCompiler::compile(input, &IncWorld).unwrap();
        assert_eq!(s.status, ClosureStatus::FixedPoint);
        assert!(s.reached_fixed_point);
        for k in 0..=3 {
            assert!(
                s.predicates.iter().any(|p| matches!(
                    &p.expr,
                    ClosedExpr::Bool(BoolExpr::Primitive(r))
                        if r.id.as_str() == "counter_eq" && r.args == vec![DomainArg::Int(k)]
                )),
                "missing counter_eq({k})"
            );
        }
        // counter_eq(-1) is NOT added: pullback of counter_eq(0) is
        // UnsupportedPrimitive in the adapter, so the chain terminates.
        assert!(!s.predicates.iter().any(|p| matches!(
            &p.expr,
            ClosedExpr::Bool(BoolExpr::Primitive(r))
                if r.id.as_str() == "counter_eq" && r.args == vec![DomainArg::Int(-1)]
        )));
    }

    #[test]
    fn inc_closure_bounded_when_max_depth_too_small() {
        let input = ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![],
            goal: counter_eq(10),
            score_components: vec![],
            max_depth: 2, // not enough layers to drain to 0
        };
        let s = ClosureCompiler::compile(input, &IncWorld).unwrap();
        assert_eq!(s.status, ClosureStatus::Bounded);
        assert!(!s.reached_fixed_point);
        assert_eq!(s.max_depth, 2);
        assert!(s.predicates.iter().any(|p| matches!(
            &p.expr,
            ClosedExpr::Bool(BoolExpr::Primitive(r))
                if r.id.as_str() == "counter_eq" && r.args == vec![DomainArg::Int(8)]
        )));
        // counter_eq(7) would require depth 3 — not reached.
        assert!(!s.predicates.iter().any(|p| matches!(
            &p.expr,
            ClosedExpr::Bool(BoolExpr::Primitive(r))
                if r.id.as_str() == "counter_eq" && r.args == vec![DomainArg::Int(7)]
        )));
    }

    // -- Substrate hash determinism ------------------------------------

    #[test]
    fn substrate_hash_is_deterministic_across_rebuilds() {
        let mk_input = || ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![PrimitiveSeed {
                expr: ClosedExpr::Int(counter_int()),
                value_kind: ClosedValueKind::Int,
            }],
            goal: counter_eq(3),
            score_components: vec![counter_int()],
            max_depth: 5,
        };
        let s1 = ClosureCompiler::compile(mk_input(), &IncWorld).unwrap();
        let s2 = ClosureCompiler::compile(mk_input(), &IncWorld).unwrap();
        assert_eq!(s1.substrate_hash, s2.substrate_hash);
        assert!(s1.verify_substrate_hash());
        assert!(s2.verify_substrate_hash());
    }

    #[test]
    fn substrate_hash_changes_with_goal() {
        let mk = |goal: BoolExpr| ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![],
            goal,
            score_components: vec![],
            max_depth: 5,
        };
        let s_a = ClosureCompiler::compile(mk(counter_eq(3)), &IncWorld).unwrap();
        let s_b = ClosureCompiler::compile(mk(counter_eq(4)), &IncWorld).unwrap();
        assert_ne!(s_a.substrate_hash, s_b.substrate_hash);
    }

    // -- Origin and dep-graph wiring ----------------------------------

    #[test]
    fn pullback_predicates_carry_source_predicate() {
        let input = ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![],
            goal: counter_eq(3),
            score_components: vec![],
            max_depth: 5,
        };
        let s = ClosureCompiler::compile(input, &IncWorld).unwrap();
        let goal_id = s
            .predicates
            .iter()
            .find(|p| matches!(p.origin, PredicateOrigin::Goal))
            .unwrap()
            .id;
        let pulled_2 = s
            .predicates
            .iter()
            .find(|p| matches!(
                &p.expr,
                ClosedExpr::Bool(BoolExpr::Primitive(r))
                    if r.id.as_str() == "counter_eq" && r.args == vec![DomainArg::Int(2)]
            ))
            .unwrap();
        match &pulled_2.origin {
            PredicateOrigin::Pullback {
                source_predicate,
                action_schema_id,
                source_depth,
            } => {
                assert_eq!(*source_predicate, goal_id);
                assert_eq!(action_schema_id.as_str(), "Inc");
                assert_eq!(*source_depth, 0);
            }
            other => panic!("expected Pullback origin, got {other:?}"),
        }
    }

    #[test]
    fn dep_graph_has_pullback_edge_per_step() {
        let input = ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![],
            goal: counter_eq(3),
            score_components: vec![],
            max_depth: 5,
        };
        let s = ClosureCompiler::compile(input, &IncWorld).unwrap();
        let pullback_edges: Vec<_> = s
            .dependency_graph
            .edges
            .iter()
            .filter(|e| matches!(e.kind, DependencyKind::Pullback { .. }))
            .collect();
        // 3→2, 2→1, 1→0-skip, plus pullback of legal-Const(true) (which
        // pulls to itself / returns Const(true) — that's a self-edge that
        // collapses by canonical_hash). At minimum we expect 2 proper
        // pullback edges (3→2 and 2→1).
        assert!(pullback_edges.len() >= 2);
    }

    #[test]
    fn dep_graph_has_seed_self_edges_for_each_kind() {
        let input = ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![PrimitiveSeed {
                expr: ClosedExpr::Int(counter_int()),
                value_kind: ClosedValueKind::Int,
            }],
            goal: counter_eq(3),
            score_components: vec![counter_int()],
            max_depth: 1,
        };
        let s = ClosureCompiler::compile(input, &IncWorld).unwrap();
        // primitives + goal + score + legal — each should have a seed
        // self-edge tagged with the corresponding DependencyKind. The
        // primitive `counter` and the score component `counter` collapse
        // to one ClosedPredicate (same canonical bytes); whichever
        // entered first wins the origin slot, but the dep graph records
        // a single seed kind for that node.
        let kinds: Vec<&DependencyKind> = s
            .dependency_graph
            .edges
            .iter()
            .filter(|e| e.from == e.to)
            .map(|e| &e.kind)
            .collect();
        assert!(kinds.iter().any(|k| matches!(k, DependencyKind::PrimitiveSeed | DependencyKind::ScoreSeed)));
        assert!(kinds.iter().any(|k| matches!(k, DependencyKind::GoalSeed)));
        assert!(kinds.iter().any(|k| matches!(k, DependencyKind::Legal { .. })));
    }

    // -- Generations record -------------------------------------------

    #[test]
    fn generations_are_recorded_per_depth() {
        let input = ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![],
            goal: counter_eq(3),
            score_components: vec![],
            max_depth: 5,
        };
        let s = ClosureCompiler::compile(input, &IncWorld).unwrap();
        // Generation 0: the seeds.
        assert_eq!(s.generations[0].depth, 0);
        // At least one subsequent generation for the pullback chain.
        assert!(s.generations.len() >= 2);
        // The final generation must have empty added_predicates if
        // FixedPoint was reached.
        let last = s.generations.last().unwrap();
        assert!(last.added_predicates.is_empty());
    }
}
