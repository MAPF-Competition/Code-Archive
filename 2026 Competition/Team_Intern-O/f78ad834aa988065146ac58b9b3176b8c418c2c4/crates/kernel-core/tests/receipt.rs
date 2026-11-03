//! Receipt envelope + per-kind receipt integration tests.
//!
//! Mirrors §0E, §0F, §0G, §0L of `docs/implementation/phase0.md`. §0I/§0J
//! schemas are exercised structurally; their builders depend on
//! domain-specific solving (Phase 4).

use kernel_core::canonical::{CValue, CanonicalEncode};
use kernel_core::hash::{Hash256, PacketId, VerifierId};
use kernel_core::packet::{
    BoundManifest, CanonicalizationPolicy, GoalManifest, ObjectiveSense, PacketEnvelope,
    ScoreManifest, SemanticsManifest, SourceManifest, TieBreakPolicy,
};
use kernel_core::receipt::{
    build_packet_receipt, build_semantics_receipt, CertificateKind, ClaimType, OptimalityReceipt,
    ReceiptKind, ReceiptStatus, VerifierManifest,
};
use kernel_core::replay::ReplayVerificationPayload;
use kernel_core::semantics::ScoreValue;
use kernel_core::semantics::{
    Codomain, PrimitiveDecl, PrimitiveId, PrimitiveKind, PrimitiveRegistry,
};
use kernel_core::witness::{ScheduleWitness, Witness};

fn h(byte: u8) -> Hash256 {
    Hash256::new([byte; 32])
}

fn minimal_envelope() -> PacketEnvelope {
    PacketEnvelope {
        schema_version: "0.1.0".into(),
        domain: "toy".into(),
        instance_id: "minimal".into(),
        source_manifest: SourceManifest::default(),
        semantics_manifest: SemanticsManifest {
            state_schema_hash: h(0x01),
            action_schema_hash: h(0x02),
            transition_semantics_hash: h(0x03),
            legality_semantics_hash: h(0x04),
            goal_semantics_hash: h(0x05),
            score_semantics_hash: h(0x06),
            replay_semantics_hash: h(0x07),
        },
        primitive_manifest: PrimitiveRegistry {
            primitives: vec![PrimitiveDecl {
                id: PrimitiveId::new("p1").unwrap(),
                kind: PrimitiveKind::BoolPredicate,
                arity: 0,
                domain: vec![],
                codomain: Codomain::Bool,
                semantics_id: h(0xAA),
            }],
        },
        goal_manifest: GoalManifest {
            goal_id: "reach".into(),
            primitive_refs: vec!["p1".into()],
            expression_hash: h(0x10),
        },
        score_manifest: ScoreManifest {
            score_id: "completed".into(),
            primitive_refs: vec!["p1".into()],
            objective_sense: ObjectiveSense::Maximize,
            expression_hash: h(0x11),
            tie_break_policy: TieBreakPolicy::lex_min(),
        },
        bound_manifest: BoundManifest {
            horizon: Some(50),
            ..Default::default()
        },
        domain_payload: CValue::Null,
        canonicalization_policy: CanonicalizationPolicy::defaults(),
    }
}

fn fresh_verifier_id() -> VerifierId {
    let m = VerifierManifest {
        verifier_name: "kernel-core".into(),
        verifier_version: "0.1.0".into(),
        git_commit: None,
        build_profile: "test".into(),
        source_hash: h(0xEE),
        supported_receipt_versions: vec!["0.1.0".into()],
    };
    m.id().expect("verifier id")
}

// ---------------------------------------------------------------------------
// VerifierManifest
// ---------------------------------------------------------------------------

#[test]
fn verifier_id_is_stable_and_deterministic() {
    let m = VerifierManifest {
        verifier_name: "kernel-core".into(),
        verifier_version: "0.1.0".into(),
        git_commit: Some("deadbeef".into()),
        build_profile: "release".into(),
        source_hash: h(0xEE),
        supported_receipt_versions: vec!["0.1.0".into()],
    };
    let id1 = m.id().unwrap();
    let id2 = m.id().unwrap();
    assert_eq!(id1, id2);
}

#[test]
fn changing_verifier_name_changes_id() {
    let mut m = VerifierManifest {
        verifier_name: "kernel-core".into(),
        verifier_version: "0.1.0".into(),
        git_commit: None,
        build_profile: "test".into(),
        source_hash: h(0xEE),
        supported_receipt_versions: vec!["0.1.0".into()],
    };
    let id1 = m.id().unwrap();
    m.verifier_name = "other".into();
    let id2 = m.id().unwrap();
    assert_ne!(id1, id2);
}

// ---------------------------------------------------------------------------
// build_packet_receipt — success path
// ---------------------------------------------------------------------------

#[test]
fn packet_receipt_pass_emits_five_claims() {
    let env = minimal_envelope();
    let r = build_packet_receipt(&env, fresh_verifier_id()).unwrap();
    assert_eq!(r.status, ReceiptStatus::Pass);
    assert_eq!(r.receipt_kind, ReceiptKind::PacketCanonicalization);
    assert_eq!(r.claims.len(), 5);
    let kinds: Vec<_> = r.claims.iter().map(|c| c.claim_type.as_str()).collect();
    assert!(kinds.contains(&"packet_canonical"));
    assert!(kinds.contains(&"goal_in_primitive_language"));
    assert!(kinds.contains(&"score_in_primitive_language"));
    assert!(kinds.contains(&"bounded_packet"));
    assert!(kinds.contains(&"no_nondeterministic_metadata"));
    assert!(r.checks.is_empty());
}

#[test]
fn packet_receipt_pass_packet_id_matches_envelope() {
    let env = minimal_envelope();
    let bytes = env.canonical_bytes().unwrap();
    let expected = PacketId::from_canonical_bytes(&bytes);
    let r = build_packet_receipt(&env, fresh_verifier_id()).unwrap();
    assert_eq!(r.packet_id, expected);
}

#[test]
fn packet_receipt_canonical_round_trips() {
    let env = minimal_envelope();
    let r = build_packet_receipt(&env, fresh_verifier_id()).unwrap();
    let bytes = r.canonical_bytes().unwrap();
    use kernel_core::canonical::decode_cvalue;
    let decoded = decode_cvalue(&bytes).unwrap();
    assert_eq!(decoded, r.canonical_value());
}

#[test]
fn packet_receipt_id_changes_when_envelope_changes() {
    let env_a = minimal_envelope();
    let mut env_b = minimal_envelope();
    env_b.instance_id = "different".into();

    let v = fresh_verifier_id();
    let r_a = build_packet_receipt(&env_a, v).unwrap();
    let r_b = build_packet_receipt(&env_b, v).unwrap();
    assert_ne!(r_a.receipt_id().unwrap(), r_b.receipt_id().unwrap());
}

// ---------------------------------------------------------------------------
// build_packet_receipt — failure paths
// ---------------------------------------------------------------------------

#[test]
fn packet_receipt_fail_on_unbounded_packet() {
    let mut env = minimal_envelope();
    env.bound_manifest = BoundManifest::default();
    let r = build_packet_receipt(&env, fresh_verifier_id()).unwrap();
    assert_eq!(r.status, ReceiptStatus::Fail);
    assert!(r
        .checks
        .iter()
        .any(|c| c.name == "UnboundedPacket" && c.status == ReceiptStatus::Fail));
    assert!(r.claims.is_empty());
}

#[test]
fn packet_receipt_fail_on_unknown_goal_ref() {
    let mut env = minimal_envelope();
    env.goal_manifest.primitive_refs = vec!["does_not_exist".into()];
    let r = build_packet_receipt(&env, fresh_verifier_id()).unwrap();
    assert_eq!(r.status, ReceiptStatus::Fail);
    assert!(r.checks.iter().any(|c| c.name == "UnknownGoalPrimitiveRef"));
}

#[test]
fn packet_receipt_collects_multiple_failures() {
    let mut env = minimal_envelope();
    env.bound_manifest = BoundManifest::default();
    env.goal_manifest.primitive_refs = vec!["missing".into()];
    let r = build_packet_receipt(&env, fresh_verifier_id()).unwrap();
    assert_eq!(r.status, ReceiptStatus::Fail);
    assert!(r.checks.len() >= 2, "got: {:?}", r.checks);
}

// ---------------------------------------------------------------------------
// build_semantics_receipt
// ---------------------------------------------------------------------------

#[test]
fn semantics_receipt_emits_six_claims() {
    let env = minimal_envelope();
    let bytes = env.canonical_bytes().unwrap();
    let pid = PacketId::from_canonical_bytes(&bytes);
    let r = build_semantics_receipt(&env.semantics_manifest, pid, fresh_verifier_id()).unwrap();
    assert_eq!(r.status, ReceiptStatus::Pass);
    assert_eq!(r.receipt_kind, ReceiptKind::SemanticsManifest);
    assert_eq!(r.claims.len(), 6);
    for ct in [
        ClaimType::SemanticsManifestComplete,
        ClaimType::TransitionSemanticsHashed,
        ClaimType::LegalitySemanticsHashed,
        ClaimType::GoalSemanticsHashed,
        ClaimType::ScoreSemanticsHashed,
        ClaimType::ReplaySemanticsHashed,
    ] {
        assert!(
            r.claims.iter().any(|c| c.claim_type == ct),
            "missing claim {ct:?}"
        );
    }
}

// ---------------------------------------------------------------------------
// ReplayVerificationPayload schema (Phase 1 §1H replaces Phase 0's
// placeholder ReplayReceipt). Engine-driven replay is exercised in
// tests/replay.rs.
// ---------------------------------------------------------------------------

#[test]
fn replay_verification_payload_round_trips() {
    use kernel_core::canonical::decode_cvalue;
    let r = ReplayVerificationPayload {
        step_count: 3,
        initial_state_hash: h(0x40),
        final_state_hash: h(0x50),
        trace_hash: h(0x60),
        goal_value: true,
        score_value: ScoreValue::Scalar(42),
        first_failure: None,
    };
    let bytes = r.canonical_bytes().unwrap();
    let decoded = decode_cvalue(&bytes).unwrap();
    assert_eq!(decoded, r.canonical_value());
}

// ---------------------------------------------------------------------------
// OptimalityReceipt schema
// ---------------------------------------------------------------------------

#[test]
fn optimality_receipt_canonical_round_trips() {
    use kernel_core::canonical::decode_cvalue;
    use kernel_core::hash::{SubstrateId, WitnessId};
    let r = OptimalityReceipt {
        packet_id: PacketId::new(h(0x10)),
        substrate_id: SubstrateId::new(h(0x20)),
        witness_id: WitnessId::new(h(0x30)),
        primal_value: CValue::U64(51),
        upper_bound_value: CValue::U64(51),
        objective_sense: ObjectiveSense::Maximize,
        certificate_kind: CertificateKind::DualLinearProgram,
        certificate_hash: h(0x70),
        checks: vec![],
    };
    let bytes = r.canonical_bytes().unwrap();
    let decoded = decode_cvalue(&bytes).unwrap();
    assert_eq!(decoded, r.canonical_value());
}

#[test]
fn optimality_certificate_kinds_canonical_strings() {
    let kinds = [
        CertificateKind::ExhaustiveFinite,
        CertificateKind::DualLinearProgram,
        CertificateKind::CutBound,
        CertificateKind::TotalUnimodularity,
        CertificateKind::ConflictClosure,
        CertificateKind::DomainSpecific("mapf_lorr_dual".into()),
    ];
    let strs: Vec<_> = kinds.iter().map(|k| k.as_str().to_string()).collect();
    // No two distinct kinds canonicalize to the same string here.
    let mut sorted = strs.clone();
    sorted.sort();
    sorted.dedup();
    assert_eq!(sorted.len(), strs.len());
}

// ---------------------------------------------------------------------------
// ReceiptEnvelope canonical encoding sanity
// ---------------------------------------------------------------------------

#[test]
fn receipt_envelope_with_witness_id_round_trips() {
    use kernel_core::hash::WitnessId;
    let env = minimal_envelope();
    let bytes = env.canonical_bytes().unwrap();
    let pid = PacketId::from_canonical_bytes(&bytes);
    let v = fresh_verifier_id();

    // Take a Schedule witness ID for plausibility.
    let w_bytes = Witness::Schedule(ScheduleWitness {
        horizon: 1,
        agent_count: 1,
        path_encoding: CValue::Null,
        task_events: CValue::Null,
    })
    .canonical_bytes()
    .unwrap();
    let wid = WitnessId::from_canonical_bytes(&w_bytes);

    let mut envelope = build_packet_receipt(&env, v).unwrap();
    envelope.witness_id = Some(wid);
    let re = envelope.canonical_bytes().unwrap();
    use kernel_core::canonical::decode_cvalue;
    decode_cvalue(&re).unwrap();
    assert_eq!(envelope.packet_id, pid);
}
