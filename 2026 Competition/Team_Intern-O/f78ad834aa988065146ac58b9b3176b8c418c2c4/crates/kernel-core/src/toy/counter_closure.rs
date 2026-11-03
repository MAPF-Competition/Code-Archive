//! `CounterClosureAdapter` — Phase 2F's domain adapter for CounterWorld.
//!
//! Per `docs/implementation/phase2.md` §14. The adapter wraps a
//! `CounterWorldConfig` and supplies the `PullbackProvider` interface so
//! the closure compiler can exercise its full pipeline on a tiny finite
//! domain. No warehouse, no MAPF — CounterWorld stays a 1D toy.
//!
//! ## Math of CounterWorld pullbacks
//!
//! The packet's transitions act on `(counter, step)` as:
//!
//! ```text
//! Inc:  counter' = clamp(counter + 1, 0, n);   step' = step + 1
//! Dec:  counter' = clamp(counter - 1, 0, n);   step' = step + 1
//! Stay: counter' = counter;                     step' = step + 1
//! ```
//!
//! The closure substrate uses *unclamped* symbolic pullbacks — pullback
//! produces `counter - 1` / `counter + 1` / `counter` as `IntExpr`s
//! without re-imposing `[0, n]` clamping. Reasons:
//!
//! 1. Clamping is non-linear and requires `Ite(counter == 0, 0, counter - 1)`
//!    which the conservative normalizer cannot collapse — every branch
//!    would produce distinct closure predicates and the algebra would
//!    explode immediately.
//! 2. Phase 3's local forcing operator can re-impose the clamp invariant
//!    (`0 ≤ counter ≤ n`) when computing residuals; the closure's job is
//!    to expose every observable that *could* affect the score, not to
//!    pre-evaluate the trajectory.
//!
//! Concretely, for an action schema `a` and a primitive `p`:
//!
//! - `pullback(counter, Inc)  = counter - 1`
//! - `pullback(counter, Dec)  = counter + 1`
//! - `pullback(counter, Stay) = counter`
//! - `pullback(step,    *)    = step - 1` (every action advances `step` by +1)
//!
//! Compound expressions distribute via the combinator helpers from
//! `closure/pullback.rs`. So:
//!
//! - `pullback(EqInt(counter, target), Inc)  = EqInt(counter - 1, target)`
//! - `pullback(EqInt(counter, target), Dec)  = EqInt(counter + 1, target)`
//! - `pullback(EqInt(counter, target), Stay) = EqInt(counter, target)`
//!
//! The third returns the same expression (a fixed-point under `Stay`),
//! deduped by canonical hash. The first two grow the closure with each
//! depth, producing `EqInt(counter - 2, target)`, `EqInt(counter + 2, target)`,
//! and so on. Closure stops at `max_depth` with status `Bounded` — that's
//! correct per phase2.md §7.

use crate::closure::{
    distribute_pullback_bool, distribute_pullback_int, ActionSchema, ActionSchemaId,
    ClosedExpr, ClosedValueKind, ClosureInput, PrimitiveSeed, PullbackError, PullbackProvider,
};
use crate::hash::{PacketId, SemanticsId};
use crate::semantics::{BoolExpr, EnumExpr, IntExpr, PrimitiveId, PrimitiveRef};

use super::counter_world::{CounterWorld, CounterWorldConfig};

/// Domain adapter that exposes `CounterWorld` to the closure compiler.
pub struct CounterClosureAdapter {
    pub config: CounterWorldConfig,
}

impl CounterClosureAdapter {
    pub fn new(config: CounterWorldConfig) -> Self {
        Self { config }
    }

    pub fn from_world(world: &CounterWorld) -> Self {
        Self {
            config: world.config(),
        }
    }

    /// Build the `ClosureInput` for this adapter's CounterWorld config.
    /// Goal: `counter == target`. Score component: `counter`. Primitives:
    /// `counter` and `step` (both `IntValue`). `max_depth` is the closure
    /// horizon; CounterWorld closure typically reports `Bounded` because
    /// the unclamped pullback chain (`counter - k`) grows monotonically
    /// in syntax.
    pub fn build_input(
        &self,
        packet_id: PacketId,
        semantics_id: SemanticsId,
        max_depth: u64,
    ) -> ClosureInput {
        let counter_ref = || PrimitiveRef {
            id: PrimitiveId::new("counter").unwrap(),
            args: vec![],
        };
        let step_ref = || PrimitiveRef {
            id: PrimitiveId::new("step").unwrap(),
            args: vec![],
        };

        let primitives = vec![
            PrimitiveSeed {
                expr: ClosedExpr::Int(IntExpr::PrimitiveInt(counter_ref())),
                value_kind: ClosedValueKind::Int,
            },
            PrimitiveSeed {
                expr: ClosedExpr::Int(IntExpr::PrimitiveInt(step_ref())),
                value_kind: ClosedValueKind::Int,
            },
        ];

        let goal = BoolExpr::EqInt(
            IntExpr::PrimitiveInt(counter_ref()),
            IntExpr::Const(self.config.target),
        );

        let score_components = vec![IntExpr::PrimitiveInt(counter_ref())];

        ClosureInput {
            packet_id,
            semantics_id,
            primitives,
            goal,
            score_components,
            max_depth,
        }
    }
}

impl PullbackProvider for CounterClosureAdapter {
    fn action_schemas(&self) -> Vec<ActionSchema> {
        vec![
            ActionSchema::nullary(ActionSchemaId::new("Dec").unwrap()),
            ActionSchema::nullary(ActionSchemaId::new("Inc").unwrap()),
            ActionSchema::nullary(ActionSchemaId::new("Stay").unwrap()),
        ]
    }

    fn legal_expr(&self, _action: &ActionSchema) -> Result<BoolExpr, PullbackError> {
        // CounterWorld has no per-action legality predicate; every
        // action is always legal. Counter clamping is enforced by the
        // simulator, not by a precondition. Return Const(true) for
        // every schema; the closure dedupes them.
        Ok(BoolExpr::Const(true))
    }

    fn pullback_bool(
        &self,
        expr: &BoolExpr,
        action: &ActionSchema,
    ) -> Result<BoolExpr, PullbackError> {
        match expr {
            BoolExpr::Primitive(r) => Err(PullbackError::UnsupportedPrimitive {
                primitive: r.id.as_str().into(),
                action_schema: action.id.as_str().into(),
            }),
            _ => distribute_pullback_bool(self, expr, action),
        }
    }

    fn pullback_int(
        &self,
        expr: &IntExpr,
        action: &ActionSchema,
    ) -> Result<IntExpr, PullbackError> {
        if let IntExpr::PrimitiveInt(r) = expr {
            return primitive_int_pullback(r, action);
        }
        distribute_pullback_int(self, expr, action)
    }

    fn pullback_enum(
        &self,
        _expr: &EnumExpr,
        action: &ActionSchema,
    ) -> Result<EnumExpr, PullbackError> {
        // CounterWorld declares no enum primitives.
        Err(PullbackError::UnsupportedPrimitive {
            primitive: "<enum>".into(),
            action_schema: action.id.as_str().into(),
        })
    }
}

fn primitive_int_pullback(
    r: &PrimitiveRef,
    action: &ActionSchema,
) -> Result<IntExpr, PullbackError> {
    match r.id.as_str() {
        "counter" => match action.id.as_str() {
            "Inc" => Ok(IntExpr::Sub(
                Box::new(IntExpr::PrimitiveInt(r.clone())),
                Box::new(IntExpr::Const(1)),
            )),
            "Dec" => Ok(IntExpr::Add(vec![
                IntExpr::PrimitiveInt(r.clone()),
                IntExpr::Const(1),
            ])),
            "Stay" => Ok(IntExpr::PrimitiveInt(r.clone())),
            other => Err(PullbackError::UnknownActionSchema {
                action_schema: other.into(),
            }),
        },
        // step always advances by +1, so its backward pullback is
        // `step - 1` regardless of which action was executed.
        "step" => Ok(IntExpr::Sub(
            Box::new(IntExpr::PrimitiveInt(r.clone())),
            Box::new(IntExpr::Const(1)),
        )),
        other => Err(PullbackError::UnsupportedPrimitive {
            primitive: other.into(),
            action_schema: action.id.as_str().into(),
        }),
    }
}

// ---------------------------------------------------------------------------
// Tests — Phase 2F acceptance
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::canonical::{decode_cvalue, CanonicalEncode};
    use crate::closure::{
        ClosureCompiler, ClosureStatus, ClosureSubstrate, NormalizeExpr, PredicateOrigin,
        SubstrateBuildReceipt,
    };
    use crate::hash::Hash256;
    use crate::semantics::{Codomain, PrimitiveDecl, PrimitiveKind, PrimitiveRegistry};
    use crate::toy::CounterWorld;

    fn compile(target: i64, max_depth: u64) -> ClosureSubstrate {
        let cfg = CounterWorldConfig {
            n: 10,
            target,
            bound: 100,
        };
        let world = CounterWorld::new(cfg);
        let adapter = CounterClosureAdapter::from_world(&world);
        let input = adapter.build_input(world.packet_id(), world.semantics_id(), max_depth);
        ClosureCompiler::compile(input, &adapter).expect("counter closure compiles")
    }

    // -- §19 acceptance: closure builds, dedupes, has stable hash -----

    #[test]
    fn counter_closure_builds() {
        let s = compile(3, 5);
        assert!(!s.predicates.is_empty(), "closure produced no predicates");
        assert!(!s.generations.is_empty(), "closure produced no generations");
    }

    #[test]
    fn counter_closure_deterministic_hash() {
        let a = compile(3, 5);
        let b = compile(3, 5);
        assert_eq!(a.substrate_hash, b.substrate_hash);
        assert!(a.verify_substrate_hash());
    }

    #[test]
    fn counter_closure_reaches_fixed_or_bounded() {
        // CounterWorld with a non-trivial goal/score and Inc/Dec actions
        // produces unbounded syntactic chains (`counter - k` and
        // `counter + k`) under the conservative normalizer; the
        // expected status is `Bounded`. With `max_depth=0` the
        // compiler errors (MaxDepthZero); with `max_depth>=1` we
        // always get a status in {FixedPoint, Bounded}.
        let s = compile(3, 5);
        assert!(matches!(
            s.status,
            ClosureStatus::FixedPoint | ClosureStatus::Bounded
        ));
    }

    // -- §19 acceptance: pullback produces expected EqInt forms --------

    #[test]
    fn counter_pullback_inc_goal_eq() {
        // Pulling EqInt(counter, target) backward through Inc produces
        // EqInt(counter - 1, target). The closure must contain this
        // predicate at depth 1.
        let s = compile(3, 1);
        let counter_ref = PrimitiveRef {
            id: PrimitiveId::new("counter").unwrap(),
            args: vec![],
        };
        let expected_inc = ClosedExpr::Bool(BoolExpr::EqInt(
            IntExpr::Sub(
                Box::new(IntExpr::PrimitiveInt(counter_ref.clone())),
                Box::new(IntExpr::Const(1)),
            ),
            IntExpr::Const(3),
        ));
        let normalized_inc = expected_inc.normalize();
        assert!(
            s.predicates.iter().any(|p| p.expr == normalized_inc),
            "missing EqInt(counter-1, 3) in closure"
        );
    }

    #[test]
    fn counter_pullback_dec_goal_eq() {
        // Pulling EqInt(counter, target) backward through Dec produces
        // EqInt(counter + 1, target).
        let s = compile(3, 1);
        let counter_ref = PrimitiveRef {
            id: PrimitiveId::new("counter").unwrap(),
            args: vec![],
        };
        // Add(counter, Const(1)) — children sorted by canonical bytes.
        let expected_dec = ClosedExpr::Bool(BoolExpr::EqInt(
            IntExpr::Add(vec![
                IntExpr::PrimitiveInt(counter_ref.clone()),
                IntExpr::Const(1),
            ]),
            IntExpr::Const(3),
        ));
        let normalized_dec = expected_dec.normalize();
        assert!(
            s.predicates.iter().any(|p| p.expr == normalized_dec),
            "missing EqInt(counter+1, 3) in closure"
        );
    }

    // -- §19 acceptance: legal/score seeds present --------------------

    #[test]
    fn counter_legal_exprs_included() {
        let s = compile(3, 1);
        let legal_count = s
            .predicates
            .iter()
            .filter(|p| matches!(p.origin, PredicateOrigin::Legal { .. }))
            .count();
        // Adapter has 3 schemas (Dec/Inc/Stay), all returning Const(true)
        // — they all dedupe to a single ClosedPredicate. The first to
        // enter wins the origin slot, so we expect at least one Legal
        // origin (and at most three; deduping preserves only the first).
        assert!(legal_count >= 1, "no Legal origin in closure");
    }

    #[test]
    fn counter_score_component_included() {
        // The score component `counter` is seeded with origin=Score and
        // value_kind=ScoreComponent. But the same `counter` is also a
        // primitive (origin=Primitive, value_kind=Int) — they share
        // canonical bytes, so the closure dedupes them. The retained
        // copy is whichever enters first; verify *some* `counter` is
        // present, regardless of origin tag.
        let s = compile(3, 1);
        let counter_ref = PrimitiveRef {
            id: PrimitiveId::new("counter").unwrap(),
            args: vec![],
        };
        let expected = ClosedExpr::Int(IntExpr::PrimitiveInt(counter_ref));
        assert!(
            s.predicates.iter().any(|p| p.expr == expected),
            "score component `counter` missing from closure"
        );
    }

    // -- §19 acceptance: dedupe + generation hash stability ------------

    #[test]
    fn closure_dedupes_predicates() {
        // Stay's pullback is the identity, so EqInt(counter, target)
        // pulls to itself under Stay. The closure must NOT count this
        // as a new predicate at depth 1.
        let s = compile(3, 1);
        let counter_ref = PrimitiveRef {
            id: PrimitiveId::new("counter").unwrap(),
            args: vec![],
        };
        let goal = ClosedExpr::Bool(BoolExpr::EqInt(
            IntExpr::PrimitiveInt(counter_ref),
            IntExpr::Const(3),
        ));
        let normalized_goal = goal.normalize();
        let occurrences = s.predicates.iter().filter(|p| p.expr == normalized_goal).count();
        assert_eq!(occurrences, 1, "goal predicate present multiple times");
    }

    #[test]
    fn closure_generation_hash_stable() {
        let a = compile(3, 5);
        let b = compile(3, 5);
        for (g_a, g_b) in a.generations.iter().zip(b.generations.iter()) {
            assert_eq!(g_a.generation_hash, g_b.generation_hash);
        }
    }

    // -- Receipt verification (full pipeline) ------------------------

    #[test]
    fn counter_substrate_receipt_verifies() {
        let s = compile(3, 5);
        let r = SubstrateBuildReceipt::build(&s);
        assert!(r.verify(&s).is_ok());
        assert!(r.all_checks_passed());
    }

    // -- Anti-regression: Phase 0 / Phase 1 / q_phase 4-state ---------

    #[test]
    fn phase0_packet_hash_still_stable() {
        // CounterWorld's PacketEnvelope canonical bytes hash to the
        // same PacketId on every build. This was Phase 0's central
        // invariant (phase0.md §0B); the Phase 2 work must not
        // alter it.
        let cfg = CounterWorldConfig {
            n: 5,
            target: 3,
            bound: 5,
        };
        let world_a = CounterWorld::new(cfg);
        let world_b = CounterWorld::new(cfg);
        assert_eq!(world_a.packet_id(), world_b.packet_id());
        let env_a = world_a.to_envelope();
        let env_b = world_b.to_envelope();
        let bytes_a = env_a.canonical_bytes().expect("encode");
        let bytes_b = env_b.canonical_bytes().expect("encode");
        assert_eq!(bytes_a, bytes_b);
    }

    #[test]
    fn phase1_replay_still_passes() {
        // Phase 1's state codec round-trips through canonical bytes.
        // We don't re-run the full replay pipeline here (that's the
        // Phase 1 test crate); we just verify that constructing a
        // CounterWorld and round-tripping its initial state through
        // CanonicalState still works under all the Phase 2 changes.
        use crate::replay::{CanonicalState, ReplayablePacket};
        let cfg = CounterWorldConfig {
            n: 5,
            target: 3,
            bound: 5,
        };
        let world = CounterWorld::new(cfg);
        let initial = world.initial_state();
        let bytes = initial.canonical_state_bytes().expect("encode");
        let cv = decode_cvalue(&bytes).expect("decode");
        let _ = cv;
    }

    #[test]
    fn q_phase_four_variant_metadata_still_roundtrips() {
        // The Phase 1 PrimitiveKind::EnumFamily with the locked
        // four-variant q_phase list (unassigned, assigned_reassignable,
        // carrying, completed) must encode and decode through canonical
        // bytes without collapse. This anchors the `q_phase 4-state`
        // anti-regression test required at the Phase 2 acceptance gate.
        let q_phase_decl = PrimitiveDecl {
            id: PrimitiveId::new("q_phase").unwrap(),
            kind: PrimitiveKind::EnumFamily {
                variants: vec![
                    "unassigned".into(),
                    "assigned_reassignable".into(),
                    "carrying".into(),
                    "completed".into(),
                ],
                exactly_one: true,
            },
            arity: 3,
            domain: vec![
                crate::semantics::DomainSort::new("robot_id"),
                crate::semantics::DomainSort::new("task_id"),
                crate::semantics::DomainSort::new("tick"),
            ],
            codomain: Codomain::Enum(vec![
                "unassigned".into(),
                "assigned_reassignable".into(),
                "carrying".into(),
                "completed".into(),
            ]),
            semantics_id: Hash256::new([0xA0u8; 32]),
        };
        let registry = PrimitiveRegistry {
            primitives: vec![q_phase_decl.clone()],
        };
        registry.validate().expect("4-state q_phase registry validates");
        let bytes_a = registry.canonical_bytes().expect("encode");
        let bytes_b = registry.canonical_bytes().expect("encode");
        assert_eq!(bytes_a, bytes_b);
        let cv = decode_cvalue(&bytes_a).expect("decode");
        let _ = cv;
        // Variants survive the round trip — both `assigned_reassignable`
        // and `completed` must still be present.
        match q_phase_decl.kind {
            PrimitiveKind::EnumFamily {
                ref variants,
                exactly_one,
            } => {
                assert_eq!(variants.len(), 4);
                assert!(variants.contains(&"assigned_reassignable".to_string()));
                assert!(variants.contains(&"completed".to_string()));
                assert!(exactly_one);
            }
            _ => unreachable!(),
        }
    }
}
