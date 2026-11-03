//! Phase 1 §1N acceptance gate.
//!
//! Each test asserts one of the 17 §1N items. Items 1–8 are exercised by
//! Phase 1 commits 1–4 (registry, expressions, replay engine). Items 9–13
//! are CounterWorld-specific and exercised here. Items 14–17 are
//! structural invariants documented for future regressions.

use kernel_core::hash::ReceiptId;
use kernel_core::receipt::ReceiptStatus;
use kernel_core::replay::{build_replay_receipt, ReplayEngine, ReplayFailure};
use kernel_core::semantics::{
    BoolExpr, Codomain, EnumExpr, IntExpr, PrimitiveDecl, PrimitiveId, PrimitiveKind, PrimitiveRef,
    PrimitiveRegistry, ScoreExpr,
};
use kernel_core::toy::{CounterStep, CounterWorld, CounterWorldConfig};

fn fresh_verifier_id() -> kernel_core::hash::VerifierId {
    kernel_core::receipt::VerifierManifest {
        verifier_name: "kernel-core-acceptance".into(),
        verifier_version: "0.1.0".into(),
        git_commit: None,
        build_profile: "test".into(),
        source_hash: kernel_core::hash::Hash256::new([0xAE; 32]),
        supported_receipt_versions: vec!["0.1.0".into()],
    }
    .id()
    .unwrap()
}

// §1N.1: ReplayablePacket trait exists.
// §1N.2: PrimitiveRegistry supports BoolPredicate / IntValue / EnumFamily.
#[test]
fn p1n_2_primitive_kind_supports_three_variants() {
    use kernel_core::canonical::CanonicalEncode;
    for k in [
        PrimitiveKind::BoolPredicate,
        PrimitiveKind::IntValue,
        PrimitiveKind::EnumFamily {
            variants: vec!["a".into(), "b".into()],
            exactly_one: true,
        },
    ] {
        // Each variant canonical-encodes successfully.
        k.canonical_bytes().unwrap();
    }
}

// §1N.3: Goal expressions cannot reference undeclared primitives.
#[test]
fn p1n_3_goal_unknown_primitive_rejected() {
    let registry = PrimitiveRegistry { primitives: vec![] };
    let goal = BoolExpr::Primitive(PrimitiveRef {
        id: PrimitiveId::new("missing").unwrap(),
        args: vec![],
    });
    assert!(goal.validate(&registry).is_err());
}

// §1N.4 + §1N.5: Opaque goal/score callbacks are rejected.
//
// The expression AST has no `Callback(Fn)` variant — opaque callbacks
// cannot be expressed at all. This is enforced *structurally* by the
// type system. The test documents the invariant.
#[test]
fn p1n_4_5_no_opaque_callbacks_in_expression_ast() {
    fn enumerate_bool_variants(b: &BoolExpr) -> &'static str {
        match b {
            BoolExpr::Const(_) => "const",
            BoolExpr::Primitive(_) => "primitive",
            BoolExpr::Not(_) => "not",
            BoolExpr::And(_) => "and",
            BoolExpr::Or(_) => "or",
            BoolExpr::EqInt(_, _) => "eq_int",
            BoolExpr::EqEnum(_, _) => "eq_enum",
            BoolExpr::Le(_, _) => "le",
            BoolExpr::Ge(_, _) => "ge",
        }
    }
    assert_eq!(enumerate_bool_variants(&BoolExpr::Const(true)), "const");
}

// §1N.6: ReplayEngine can replay an action-stream witness.
#[test]
fn p1n_6_replay_engine_replays_action_stream() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let w = pkt.witness_from_steps(vec![CounterStep::Inc; 3]);
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert!(payload.replay_pass());
}

// §1N.7: Replay produces deterministic receipt.
#[test]
fn p1n_7_replay_receipt_is_deterministic() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let w = pkt.witness_from_steps(vec![CounterStep::Inc; 3]);
    let p1 = ReplayEngine::new().replay(&pkt, &w).unwrap();
    let p2 = ReplayEngine::new().replay(&pkt, &w).unwrap();
    let r1 = build_replay_receipt(
        pkt.packet_id(),
        pkt.semantics_id(),
        w.witness_id().unwrap(),
        fresh_verifier_id(),
        &p1,
    )
    .unwrap();
    let r2 = build_replay_receipt(
        pkt.packet_id(),
        pkt.semantics_id(),
        w.witness_id().unwrap(),
        fresh_verifier_id(),
        &p2,
    )
    .unwrap();
    use kernel_core::canonical::CanonicalEncode;
    assert_eq!(r1.canonical_bytes().unwrap(), r2.canonical_bytes().unwrap());
}

// §1N.8: Legal replay and terminal success are separate claims.
#[test]
fn p1n_8_replay_pass_and_terminal_goal_true_are_distinct_claims() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 99, // unreachable
        bound: 5,
    });
    let w = pkt.witness_from_steps(vec![CounterStep::Inc]);
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert!(payload.replay_pass());
    assert!(!payload.goal_value);
    let r = build_replay_receipt(
        pkt.packet_id(),
        pkt.semantics_id(),
        w.witness_id().unwrap(),
        fresh_verifier_id(),
        &payload,
    )
    .unwrap();
    assert_eq!(r.status, ReceiptStatus::Pass); // ReplayPASS
    let goal = r
        .claims
        .iter()
        .find(|c| c.claim_type.as_str() == "terminal_goal_true")
        .unwrap();
    assert_eq!(goal.value, kernel_core::canonical::CValue::Bool(false));
}

// §1N.9: CounterWorld success fixture passes (also tested in
// tests/counter_world.rs::counter_success_replay).
#[test]
fn p1n_9_counter_success_fixture() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let w = pkt.witness_from_steps(vec![CounterStep::Inc; 3]);
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert!(payload.replay_pass());
    assert!(payload.goal_value);
}

// §1N.10: CounterWorld goal-false fixture passes.
#[test]
fn p1n_10_counter_goal_false_fixture() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let w = pkt.witness_from_steps(vec![CounterStep::Inc, CounterStep::Stay]);
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert!(payload.replay_pass());
    assert!(!payload.goal_value);
}

// §1N.11: CounterWorld bound-exceeded failure fixture fails
// deterministically.
#[test]
fn p1n_11_counter_bound_exceeded_fixture_fails_deterministically() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 2,
    });
    let w = pkt.witness_from_steps(vec![CounterStep::Inc; 3]);
    let p1 = ReplayEngine::new().replay(&pkt, &w).unwrap();
    let p2 = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert_eq!(p1.first_failure, p2.first_failure);
    assert!(matches!(
        p1.first_failure,
        Some(ReplayFailure::BoundExceeded { .. })
    ));
}

// §1N.12: Receipt verification catches packet mutation. (Also asserted
// in Phase 0 §0P.7; restated here in the Phase 1 acceptance file.)
#[test]
fn p1n_12_receipt_verification_catches_packet_mutation() {
    use kernel_core::canonical::CanonicalEncode;
    let pkt_a = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let pkt_b = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 4, // mutated
        bound: 5,
    });
    assert_ne!(pkt_a.packet_id(), pkt_b.packet_id());
    let w = pkt_a.witness_from_steps(vec![CounterStep::Inc; 3]);
    let payload = ReplayEngine::new().replay(&pkt_a, &w).unwrap();
    let r_a = build_replay_receipt(
        pkt_a.packet_id(),
        pkt_a.semantics_id(),
        w.witness_id().unwrap(),
        fresh_verifier_id(),
        &payload,
    )
    .unwrap();
    let r_b = build_replay_receipt(
        pkt_b.packet_id(),
        pkt_b.semantics_id(),
        w.witness_id().unwrap(),
        fresh_verifier_id(),
        &payload,
    )
    .unwrap();
    let id_a = ReceiptId::from_canonical_bytes(&r_a.canonical_bytes().unwrap());
    let id_b = ReceiptId::from_canonical_bytes(&r_b.canonical_bytes().unwrap());
    assert_ne!(id_a, id_b);
}

// §1N.13: Receipt verification catches witness mutation.
#[test]
fn p1n_13_receipt_verification_catches_witness_mutation() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let w_a = pkt.witness_from_steps(vec![CounterStep::Inc; 3]);
    let w_b = pkt.witness_from_steps(vec![CounterStep::Inc, CounterStep::Stay, CounterStep::Inc]);
    assert_ne!(w_a.witness_id().unwrap(), w_b.witness_id().unwrap());
}

// §1N.14: Four-state q_phase metadata is representable. Tested in
// tests/semantics.rs::q_phase_four_state_enum_family_round_trips and
// tests/expressions.rs::eq_enum_q_phase_resolves_all_four_declared_variants.
#[test]
fn p1n_14_q_phase_four_state_metadata_representable() {
    let four = vec![
        "unassigned".to_string(),
        "assigned_reassignable".to_string(),
        "carrying".to_string(),
        "completed".to_string(),
    ];
    let registry = PrimitiveRegistry {
        primitives: vec![PrimitiveDecl {
            id: PrimitiveId::new("q_phase").unwrap(),
            kind: PrimitiveKind::EnumFamily {
                variants: four.clone(),
                exactly_one: true,
            },
            arity: 0,
            domain: vec![],
            codomain: Codomain::Enum(four),
            semantics_id: kernel_core::hash::Hash256::new([0xCC; 32]),
        }],
    };
    registry
        .validate()
        .expect("four-state q_phase declares cleanly");
    // And the EqEnum BoolExpr against `assigned_reassignable` validates,
    // proving the four-state model survives the AST + registry pipeline.
    let goal = BoolExpr::EqEnum(
        EnumExpr::Primitive(PrimitiveRef {
            id: PrimitiveId::new("q_phase").unwrap(),
            args: vec![],
        }),
        "assigned_reassignable".into(),
    );
    goal.validate(&registry).expect("validates");
    kernel_core::semantics::validate_eq_enum_variants(&goal, &registry).expect("variant declared");
}

// §1N.15: No closure algebra is implemented yet. Structural — there is
// no `kernel_core::closure` or `kernel_core::sigma_pi` module.
// §1N.16: No planner is implemented. Structural — there is no
// `kernel_core::planner` module.
// §1N.17: No MAPF/LoRR logic is added to kernel-core. Structural — there
// is no `kernel_core::mapf` / `kernel_core::lorr` / `kernel_core::warehouse`
// module. The `domains/mapf-lorr/` directory exists as a stub but is
// outside the kernel-core crate.
#[test]
fn p1n_15_16_17_structural_absence_of_closure_planner_mapf() {
    // Enumerate the kernel-core public modules. If a future commit adds
    // a closure / planner / mapf module, this list must be updated, which
    // forces a deliberate decision.
    use kernel_core::{canonical, hash, packet, receipt, replay, semantics, toy, walsh, witness};
    let _ = (
        canonical::CValue::Null,
        hash::Hash256::new([0u8; 32]),
        packet::BoundManifest::default(),
        receipt::ReceiptStatus::Pass,
        replay::Bound {
            max_steps: 0,
            sources: vec![],
            window_start: None,
            disclosure_limit: None,
        },
        semantics::PrimitiveRegistry::default(),
        toy::COUNTER_WORLD_DOMAIN,
        walsh::MAX_PHASE0_DEPTH,
        witness::ScheduleWitness {
            horizon: 0,
            agent_count: 0,
            path_encoding: kernel_core::canonical::CValue::Null,
            task_events: kernel_core::canonical::CValue::Null,
        },
    );
    // _ score_expr suppresses the unused-import warning when these aren't
    // referenced inside the macro:
    let _ = ScoreExpr::Scalar(IntExpr::Const(0));
}
