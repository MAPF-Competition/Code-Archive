//! Semantic primitive registry integration tests (`docs/implementation/
//! phase1.md` §1A + §1J).
//!
//! Covers:
//! - PrimitiveId ASCII validation,
//! - DomainSort / DomainArg / Codomain canonical round-trips,
//! - PrimitiveKind canonical round-trips for all three variants
//!   (BoolPredicate / IntValue / EnumFamily),
//! - PrimitiveRegistry validation rules (uniqueness, kind/codomain
//!   coherence, arity vs domain length, EnumFamily variants),
//! - the §1J marquee: q_phase[r,k,t] declared as a four-variant
//!   EnumFamily round-trips through canonical bytes without losing
//!   the assigned-but-reassignable phase.

use kernel_core::canonical::{decode_cvalue, CValue, CanonicalEncode};
use kernel_core::hash::Hash256;
use kernel_core::semantics::{
    Codomain, DomainArg, DomainSort, PrimitiveDecl, PrimitiveId, PrimitiveIdError, PrimitiveKind,
    PrimitiveRegistry, PrimitiveRegistryError,
};

fn h(byte: u8) -> Hash256 {
    Hash256::new([byte; 32])
}

// ---------------------------------------------------------------------------
// PrimitiveId
// ---------------------------------------------------------------------------

#[test]
fn primitive_id_accepts_canonical_ascii() {
    for id in [
        "x",
        "q_phase",
        "score_completed_tasks",
        "agent.r0",
        "lorr/v0",
        "ns:scope/x",
        "a-b_c.d/e:f",
        "X9",
    ] {
        PrimitiveId::new(id).unwrap_or_else(|e| panic!("expected `{id}` valid: {e}"));
    }
}

#[test]
fn primitive_id_rejects_empty() {
    assert_eq!(PrimitiveId::new(""), Err(PrimitiveIdError::Empty));
}

#[test]
fn primitive_id_rejects_whitespace() {
    let err = PrimitiveId::new("hello world").unwrap_err();
    assert!(matches!(
        err,
        PrimitiveIdError::InvalidChar { byte: b' ', .. }
    ));
}

#[test]
fn primitive_id_rejects_non_ascii() {
    let err = PrimitiveId::new("héllo").unwrap_err();
    assert!(matches!(err, PrimitiveIdError::InvalidChar { .. }));
}

#[test]
fn primitive_id_rejects_brackets_and_commas() {
    // Indices live in PrimitiveRef.args, not in the id itself, per the
    // Phase 1 locked decision.
    assert!(matches!(
        PrimitiveId::new("x[r,v,t]").unwrap_err(),
        PrimitiveIdError::InvalidChar { byte: b'[', .. }
    ));
}

#[test]
fn primitive_id_canonical_encodes_as_text() {
    let id = PrimitiveId::new("q_phase").unwrap();
    let bytes = id.canonical_bytes().unwrap();
    let decoded = decode_cvalue(&bytes).unwrap();
    assert_eq!(decoded, CValue::Text("q_phase".into()));
}

// ---------------------------------------------------------------------------
// DomainSort + DomainArg
// ---------------------------------------------------------------------------

#[test]
fn domain_sort_round_trips() {
    let s = DomainSort::new("robot_id");
    let bytes = s.canonical_bytes().unwrap();
    assert_eq!(
        decode_cvalue(&bytes).unwrap(),
        CValue::Text("robot_id".into())
    );
}

#[test]
fn domain_arg_int_round_trips() {
    let arg = DomainArg::Int(42);
    let bytes = arg.canonical_bytes().unwrap();
    decode_cvalue(&bytes).unwrap();
}

#[test]
fn domain_arg_symbol_round_trips() {
    let arg = DomainArg::Symbol("agent_5".into());
    let bytes = arg.canonical_bytes().unwrap();
    decode_cvalue(&bytes).unwrap();
}

#[test]
fn domain_arg_int_and_symbol_distinguish_canonically() {
    // Int(5) and Symbol("5") must hash differently — semantic types are
    // not collapsible across the kind boundary.
    let int_bytes = DomainArg::Int(5).canonical_bytes().unwrap();
    let sym_bytes = DomainArg::Symbol("5".into()).canonical_bytes().unwrap();
    assert_ne!(int_bytes, sym_bytes);
}

// ---------------------------------------------------------------------------
// Codomain
// ---------------------------------------------------------------------------

#[test]
fn codomain_round_trips_all_variants() {
    for c in [
        Codomain::Bool,
        Codomain::Int,
        Codomain::Enum(vec!["a".into(), "b".into(), "c".into()]),
    ] {
        let bytes = c.canonical_bytes().unwrap();
        decode_cvalue(&bytes).unwrap();
    }
}

// ---------------------------------------------------------------------------
// PrimitiveKind canonical encoding
// ---------------------------------------------------------------------------

#[test]
fn primitive_kind_round_trips_all_variants() {
    for k in [
        PrimitiveKind::BoolPredicate,
        PrimitiveKind::IntValue,
        PrimitiveKind::EnumFamily {
            variants: vec!["a".into(), "b".into()],
            exactly_one: true,
        },
    ] {
        let bytes = k.canonical_bytes().unwrap();
        decode_cvalue(&bytes).unwrap();
    }
}

#[test]
fn primitive_kind_exactly_one_changes_canonical_bytes() {
    // exactly_one is part of the canonical identity of an EnumFamily kind.
    let k_one = PrimitiveKind::EnumFamily {
        variants: vec!["a".into(), "b".into()],
        exactly_one: true,
    };
    let k_many = PrimitiveKind::EnumFamily {
        variants: vec!["a".into(), "b".into()],
        exactly_one: false,
    };
    assert_ne!(
        k_one.canonical_bytes().unwrap(),
        k_many.canonical_bytes().unwrap()
    );
}

// ---------------------------------------------------------------------------
// PrimitiveRegistry validation
// ---------------------------------------------------------------------------

fn bool_pred(id: &str) -> PrimitiveDecl {
    PrimitiveDecl {
        id: PrimitiveId::new(id).unwrap(),
        kind: PrimitiveKind::BoolPredicate,
        arity: 0,
        domain: vec![],
        codomain: Codomain::Bool,
        semantics_id: h(0x11),
    }
}

#[test]
fn registry_validate_passes_on_minimal() {
    let r = PrimitiveRegistry {
        primitives: vec![bool_pred("p1")],
    };
    r.validate().expect("valid");
}

#[test]
fn registry_rejects_duplicate_ids() {
    let r = PrimitiveRegistry {
        primitives: vec![bool_pred("p1"), bool_pred("p1")],
    };
    let errs = r.validate().unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, PrimitiveRegistryError::DuplicateId(id) if id == "p1")));
}

#[test]
fn registry_rejects_bool_predicate_with_int_codomain() {
    let p = PrimitiveDecl {
        id: PrimitiveId::new("p").unwrap(),
        kind: PrimitiveKind::BoolPredicate,
        arity: 0,
        domain: vec![],
        codomain: Codomain::Int,
        semantics_id: h(0x11),
    };
    let r = PrimitiveRegistry {
        primitives: vec![p],
    };
    let errs = r.validate().unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, PrimitiveRegistryError::KindCodomainMismatch { .. })));
}

#[test]
fn registry_rejects_int_value_with_bool_codomain() {
    let p = PrimitiveDecl {
        id: PrimitiveId::new("p").unwrap(),
        kind: PrimitiveKind::IntValue,
        arity: 0,
        domain: vec![],
        codomain: Codomain::Bool,
        semantics_id: h(0x11),
    };
    let r = PrimitiveRegistry {
        primitives: vec![p],
    };
    let errs = r.validate().unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, PrimitiveRegistryError::KindCodomainMismatch { .. })));
}

#[test]
fn registry_rejects_enum_family_with_empty_variants() {
    let p = PrimitiveDecl {
        id: PrimitiveId::new("p").unwrap(),
        kind: PrimitiveKind::EnumFamily {
            variants: vec![],
            exactly_one: true,
        },
        arity: 0,
        domain: vec![],
        codomain: Codomain::Enum(vec![]),
        semantics_id: h(0x11),
    };
    let r = PrimitiveRegistry {
        primitives: vec![p],
    };
    let errs = r.validate().unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, PrimitiveRegistryError::EmptyEnumVariants(_))));
}

#[test]
fn registry_rejects_enum_family_with_duplicate_variants() {
    let p = PrimitiveDecl {
        id: PrimitiveId::new("p").unwrap(),
        kind: PrimitiveKind::EnumFamily {
            variants: vec!["a".into(), "a".into()],
            exactly_one: true,
        },
        arity: 0,
        domain: vec![],
        codomain: Codomain::Enum(vec!["a".into(), "a".into()]),
        semantics_id: h(0x11),
    };
    let r = PrimitiveRegistry {
        primitives: vec![p],
    };
    let errs = r.validate().unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, PrimitiveRegistryError::DuplicateEnumVariant { .. })));
}

#[test]
fn registry_rejects_enum_family_kind_codomain_variant_mismatch() {
    let p = PrimitiveDecl {
        id: PrimitiveId::new("p").unwrap(),
        kind: PrimitiveKind::EnumFamily {
            variants: vec!["a".into(), "b".into()],
            exactly_one: true,
        },
        arity: 0,
        domain: vec![],
        codomain: Codomain::Enum(vec!["a".into(), "c".into()]), // diverges
        semantics_id: h(0x11),
    };
    let r = PrimitiveRegistry {
        primitives: vec![p],
    };
    let errs = r.validate().unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, PrimitiveRegistryError::KindCodomainMismatch { .. })));
}

#[test]
fn registry_rejects_arity_domain_length_mismatch() {
    let p = PrimitiveDecl {
        id: PrimitiveId::new("at").unwrap(),
        kind: PrimitiveKind::BoolPredicate,
        arity: 3,
        domain: vec![DomainSort::new("robot_id")], // only 1 sort, but arity=3
        codomain: Codomain::Bool,
        semantics_id: h(0x11),
    };
    let r = PrimitiveRegistry {
        primitives: vec![p],
    };
    let errs = r.validate().unwrap_err();
    assert!(errs.iter().any(|e| matches!(
        e,
        PrimitiveRegistryError::ArityMismatch {
            declared: 3,
            actual: 1,
            ..
        }
    )));
}

#[test]
fn registry_collects_all_errors_in_one_pass() {
    let r = PrimitiveRegistry {
        primitives: vec![
            bool_pred("p1"),
            bool_pred("p1"), // duplicate
            PrimitiveDecl {
                id: PrimitiveId::new("p2").unwrap(),
                kind: PrimitiveKind::IntValue,
                arity: 0,
                domain: vec![],
                codomain: Codomain::Bool, // mismatch
                semantics_id: h(0x22),
            },
        ],
    };
    let errs = r.validate().unwrap_err();
    assert!(errs.len() >= 2, "got: {errs:?}");
}

// ---------------------------------------------------------------------------
// Lookup helpers
// ---------------------------------------------------------------------------

#[test]
fn registry_get_returns_decl_by_id() {
    let r = PrimitiveRegistry {
        primitives: vec![bool_pred("a"), bool_pred("b"), bool_pred("c")],
    };
    let d = r.get("b").expect("found");
    assert_eq!(d.id.as_str(), "b");
    assert!(r.get("nonexistent").is_none());
}

#[test]
fn registry_ids_returns_all_ids() {
    let r = PrimitiveRegistry {
        primitives: vec![bool_pred("a"), bool_pred("b")],
    };
    let ids = r.ids();
    assert!(ids.contains("a"));
    assert!(ids.contains("b"));
    assert_eq!(ids.len(), 2);
}

// ---------------------------------------------------------------------------
// PrimitiveDecl + PrimitiveRegistry canonical round-trip
// ---------------------------------------------------------------------------

#[test]
fn primitive_decl_canonical_round_trips() {
    let p = PrimitiveDecl {
        id: PrimitiveId::new("at").unwrap(),
        kind: PrimitiveKind::BoolPredicate,
        arity: 3,
        domain: vec![
            DomainSort::new("robot_id"),
            DomainSort::new("vertex_id"),
            DomainSort::new("tick"),
        ],
        codomain: Codomain::Bool,
        semantics_id: h(0xAA),
    };
    let bytes = p.canonical_bytes().unwrap();
    decode_cvalue(&bytes).unwrap();
}

#[test]
fn primitive_registry_canonical_round_trips() {
    let r = PrimitiveRegistry {
        primitives: vec![bool_pred("p1"), bool_pred("p2")],
    };
    let bytes = r.canonical_bytes().unwrap();
    decode_cvalue(&bytes).unwrap();
}

// ---------------------------------------------------------------------------
// §1J marquee: q_phase[r,k,t] four-variant EnumFamily round-trip
// ---------------------------------------------------------------------------

#[test]
fn q_phase_four_state_enum_family_round_trips() {
    // Per docs/lorr/01_problem_formulation.md §6.1 (the four-state task
    // phase model) and CLAUDE.md §7 invariant 9 (no three-state collapse).
    //
    // Phase 1 must REPRESENT this declaration; enforcement of legal phase
    // transitions is Phase 4 (see `Phase 1O`: anti-drift rules).
    let variants = vec![
        "unassigned".to_string(),
        "assigned_reassignable".to_string(),
        "carrying".to_string(),
        "completed".to_string(),
    ];

    let q_phase = PrimitiveDecl {
        id: PrimitiveId::new("q_phase").unwrap(),
        kind: PrimitiveKind::EnumFamily {
            variants: variants.clone(),
            exactly_one: true,
        },
        arity: 3,
        domain: vec![
            DomainSort::new("robot_id"),
            DomainSort::new("task_id"),
            DomainSort::new("tick"),
        ],
        codomain: Codomain::Enum(variants.clone()),
        semantics_id: h(0xCC),
    };

    let registry = PrimitiveRegistry {
        primitives: vec![q_phase.clone()],
    };

    // 1. The registry validates.
    registry.validate().expect("q_phase registry must validate");

    // 2. Canonical bytes round-trip exactly.
    let bytes = registry.canonical_bytes().unwrap();
    let decoded = decode_cvalue(&bytes).unwrap();
    assert_eq!(decoded, registry.canonical_value());

    // 3. The four-state model is preserved verbatim — no silent collapse.
    let decl = registry.get("q_phase").unwrap();
    match &decl.kind {
        PrimitiveKind::EnumFamily {
            variants: v,
            exactly_one,
        } => {
            assert_eq!(v.len(), 4, "four-state model must not collapse to three");
            assert!(v.contains(&"unassigned".to_string()));
            assert!(v.contains(&"assigned_reassignable".to_string()));
            assert!(v.contains(&"carrying".to_string()));
            assert!(v.contains(&"completed".to_string()));
            assert!(*exactly_one, "task phases are exclusive at any (r,k,t)");
        }
        other => panic!("expected EnumFamily, got {other:?}"),
    }

    // 4. The codomain agrees with the kind variants.
    assert_eq!(decl.codomain, Codomain::Enum(variants));
}

#[test]
fn q_phase_three_state_collapse_is_a_distinct_object() {
    // Anti-regression: a three-state q_phase produces *different* canonical
    // bytes than the four-state model. If a future commit silently
    // collapses `assigned_reassignable` into `unassigned`, hashes of any
    // packet referencing q_phase will diverge — receipts pinning the prior
    // packet_id would be invalidated, surfacing the regression.
    let four = PrimitiveKind::EnumFamily {
        variants: vec![
            "unassigned".into(),
            "assigned_reassignable".into(),
            "carrying".into(),
            "completed".into(),
        ],
        exactly_one: true,
    };
    let three = PrimitiveKind::EnumFamily {
        variants: vec!["unassigned".into(), "carrying".into(), "completed".into()],
        exactly_one: true,
    };
    assert_ne!(
        four.canonical_bytes().unwrap(),
        three.canonical_bytes().unwrap(),
        "four-state and three-state q_phase must differ canonically"
    );
}
