//! Packet envelope + validation integration tests.
//!
//! Mirrors §0O "Packet validation tests" of `docs/implementation/phase0.md`
//! plus the §0F failure cases.

use kernel_core::canonical::{CValue, CanonicalEncode};
use kernel_core::hash::{hash_packet, Hash256, PacketId};
use kernel_core::packet::{
    validate_packet, BoundManifest, CanonicalizationPolicy, GoalManifest, ObjectiveSense,
    PacketEnvelope, PacketError, ScoreManifest, SemanticsManifest, SourceFile, SourceManifest,
    TieBreakPolicy,
};
use kernel_core::semantics::{
    Codomain, PrimitiveDecl, PrimitiveId, PrimitiveKind, PrimitiveRegistry,
};

fn h(byte: u8) -> Hash256 {
    Hash256::new([byte; 32])
}

fn minimal_primitive(id: &str) -> PrimitiveDecl {
    PrimitiveDecl {
        id: PrimitiveId::new(id).expect("valid id"),
        kind: PrimitiveKind::BoolPredicate,
        arity: 0,
        domain: vec![],
        codomain: Codomain::Bool,
        semantics_id: h(0xAA),
    }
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
            primitives: vec![minimal_primitive("p1")],
        },
        goal_manifest: GoalManifest {
            goal_id: "reach_terminal".into(),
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

// ---------------------------------------------------------------------------
// Validation passes for a minimal valid envelope
// ---------------------------------------------------------------------------

#[test]
fn minimal_envelope_validates() {
    let env = minimal_envelope();
    validate_packet(&env).expect("minimal envelope must validate");
}

#[test]
fn minimal_envelope_canonical_round_trips() {
    let env = minimal_envelope();
    let bytes = env.canonical_bytes().expect("encode");
    use kernel_core::canonical::decode_cvalue;
    let decoded = decode_cvalue(&bytes).expect("decode");
    let v = env.canonical_value();
    assert_eq!(decoded, v);
}

// ---------------------------------------------------------------------------
// §0F rejection cases
// ---------------------------------------------------------------------------

#[test]
fn unbounded_packet_rejected() {
    let mut env = minimal_envelope();
    env.bound_manifest = BoundManifest::default();
    let errs = validate_packet(&env).unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, PacketError::UnboundedPacket)));
}

#[test]
fn window_start_alone_does_not_bound() {
    let mut env = minimal_envelope();
    env.bound_manifest = BoundManifest {
        window_start: Some(0),
        ..Default::default()
    };
    let errs = validate_packet(&env).unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, PacketError::UnboundedPacket)));
}

#[test]
fn each_size_bound_alone_suffices() {
    for set in [
        BoundManifest {
            horizon: Some(1),
            ..Default::default()
        },
        BoundManifest {
            max_steps: Some(1),
            ..Default::default()
        },
        BoundManifest {
            window_len: Some(1),
            ..Default::default()
        },
        BoundManifest {
            disclosure_limit: Some(1),
            ..Default::default()
        },
    ] {
        let mut env = minimal_envelope();
        env.bound_manifest = set;
        validate_packet(&env).expect("each individual bound suffices");
    }
}

#[test]
fn duplicate_primitive_id_rejected() {
    let mut env = minimal_envelope();
    env.primitive_manifest
        .primitives
        .push(minimal_primitive("p1"));
    let errs = validate_packet(&env).unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, PacketError::DuplicatePrimitiveId(id) if id == "p1")));
}

#[test]
fn unknown_goal_primitive_ref_rejected() {
    let mut env = minimal_envelope();
    env.goal_manifest.primitive_refs = vec!["does_not_exist".into()];
    let errs = validate_packet(&env).unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, PacketError::UnknownGoalPrimitiveRef(id) if id == "does_not_exist")));
}

#[test]
fn unknown_score_primitive_ref_rejected() {
    let mut env = minimal_envelope();
    env.score_manifest.primitive_refs = vec!["nope".into()];
    let errs = validate_packet(&env).unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, PacketError::UnknownScorePrimitiveRef(id) if id == "nope")));
}

#[test]
fn empty_primitive_refs_pass() {
    let mut env = minimal_envelope();
    env.goal_manifest.primitive_refs = vec![];
    env.score_manifest.primitive_refs = vec![];
    validate_packet(&env).expect("empty refs OK");
}

#[test]
fn unsorted_source_manifest_rejected() {
    let mut env = minimal_envelope();
    env.source_manifest.files = vec![
        SourceFile {
            logical_path: "z.map".into(),
            content_hash: h(0xBB),
            byte_len: 10,
        },
        SourceFile {
            logical_path: "a.map".into(),
            content_hash: h(0xCC),
            byte_len: 20,
        },
    ];
    let errs = validate_packet(&env).unwrap_err();
    assert!(errs.iter().any(|e| matches!(
        e,
        PacketError::UnsortedSourceManifest { offending_path, .. } if offending_path == "a.map"
    )));
}

#[test]
fn duplicate_source_manifest_path_rejected() {
    let mut env = minimal_envelope();
    env.source_manifest.files = vec![
        SourceFile {
            logical_path: "map".into(),
            content_hash: h(0xBB),
            byte_len: 10,
        },
        SourceFile {
            logical_path: "map".into(),
            content_hash: h(0xCC),
            byte_len: 20,
        },
    ];
    let errs = validate_packet(&env).unwrap_err();
    assert!(errs.iter().any(|e| matches!(
        e,
        PacketError::DuplicateSourceManifestPath { path, .. } if path == "map"
    )));
}

#[test]
fn errors_are_collected_not_short_circuited() {
    let mut env = minimal_envelope();
    env.bound_manifest = BoundManifest::default(); // unbounded
    env.goal_manifest.primitive_refs = vec!["missing_a".into(), "missing_b".into()];
    env.primitive_manifest
        .primitives
        .push(minimal_primitive("p1")); // duplicate
    let errs = validate_packet(&env).unwrap_err();
    // Expect: 1 unbounded + 2 unknown_goal_ref + 1 duplicate_id = 4 errors
    assert_eq!(errs.len(), 4, "got: {errs:?}");
}

// ---------------------------------------------------------------------------
// Hash stability + PacketId
// ---------------------------------------------------------------------------

#[test]
fn same_envelope_same_packet_id() {
    let env1 = minimal_envelope();
    let env2 = minimal_envelope();
    let bytes1 = env1.canonical_bytes().unwrap();
    let bytes2 = env2.canonical_bytes().unwrap();
    assert_eq!(bytes1, bytes2);
    let p1 = PacketId::from_canonical_bytes(&bytes1);
    let p2 = PacketId::from_canonical_bytes(&bytes2);
    assert_eq!(p1, p2);
}

#[test]
fn changing_one_field_changes_packet_id() {
    let env_a = minimal_envelope();
    let mut env_b = minimal_envelope();
    env_b.instance_id = "different".into();

    let pa = PacketId::from_canonical_bytes(&env_a.canonical_bytes().unwrap());
    let pb = PacketId::from_canonical_bytes(&env_b.canonical_bytes().unwrap());
    assert_ne!(pa, pb);
}

#[test]
fn packet_hash_matches_explicit_helper() {
    let env = minimal_envelope();
    let bytes = env.canonical_bytes().unwrap();
    let direct = hash_packet(&bytes);
    let via_id = PacketId::from_canonical_bytes(&bytes);
    assert_eq!(via_id.as_hash(), &direct);
}

#[test]
fn changing_bound_manifest_changes_packet_id() {
    let env_a = minimal_envelope();
    let mut env_b = minimal_envelope();
    env_b.bound_manifest = BoundManifest {
        horizon: Some(51),
        ..Default::default()
    };
    let pa = PacketId::from_canonical_bytes(&env_a.canonical_bytes().unwrap());
    let pb = PacketId::from_canonical_bytes(&env_b.canonical_bytes().unwrap());
    assert_ne!(pa, pb);
}
