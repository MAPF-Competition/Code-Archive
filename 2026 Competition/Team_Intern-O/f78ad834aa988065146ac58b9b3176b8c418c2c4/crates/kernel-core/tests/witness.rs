//! Witness integration tests (`docs/implementation/phase0.md` §0H).

use kernel_core::canonical::{decode_cvalue, CValue, CanonicalEncode};
use kernel_core::hash::Hash256;
use kernel_core::witness::{
    ActionStreamWitness, AssignmentWitness, DyadicRational, ModeCoefficientWitness, ModeSupport,
    ScheduleWitness, Witness,
};

fn h(byte: u8) -> Hash256 {
    Hash256::new([byte; 32])
}

#[test]
fn action_stream_round_trips() {
    let w = ActionStreamWitness {
        action_symbols: vec!["FW".into(), "CR".into(), "FW".into(), "W".into()],
        encoded_bits: vec![0xA5, 0x5A, 0xFF],
        action_schema_hash: h(0x01),
    };
    let bytes = w.canonical_bytes().expect("encode");
    let decoded = decode_cvalue(&bytes).expect("decode");
    assert_eq!(decoded, w.canonical_value());
}

#[test]
fn assignment_witness_uses_canonical_map_invariants() {
    // Sorted by key, unique keys.
    let w = AssignmentWitness {
        variables_schema_hash: h(0x10),
        assignments: vec![
            ("x[0,1,0]".into(), CValue::U64(1)),
            ("x[0,2,0]".into(), CValue::U64(0)),
            ("x[0,3,0]".into(), CValue::U64(0)),
        ],
    };
    let bytes = w.canonical_bytes().expect("encode");
    decode_cvalue(&bytes).expect("decode");
}

#[test]
fn assignment_witness_rejects_unsorted_assignments() {
    let w = AssignmentWitness {
        variables_schema_hash: h(0x10),
        assignments: vec![
            // Out of order — encoder's Map validator rejects.
            ("z".into(), CValue::U64(2)),
            ("a".into(), CValue::U64(1)),
        ],
    };
    let result = w.canonical_bytes();
    assert!(
        result.is_err(),
        "expected encode rejection on unsorted assignments"
    );
}

#[test]
fn schedule_witness_round_trips() {
    let w = ScheduleWitness {
        horizon: 50,
        agent_count: 100,
        path_encoding: CValue::List(vec![CValue::U64(0), CValue::U64(1)]),
        task_events: CValue::List(vec![]),
    };
    let bytes = w.canonical_bytes().expect("encode");
    let decoded = decode_cvalue(&bytes).expect("decode");
    assert_eq!(decoded, w.canonical_value());
}

#[test]
fn mode_coefficient_witness_round_trips() {
    let w = ModeCoefficientWitness {
        finite_depth: 4,
        support: vec![
            ModeSupport {
                indices: vec![0, 1],
            },
            ModeSupport {
                indices: vec![0, 2, 3],
            },
        ],
        coefficients: vec![
            DyadicRational {
                numerator: 1,
                denom_log2: 4,
            },
            DyadicRational {
                numerator: -1,
                denom_log2: 4,
            },
        ],
    };
    let bytes = w.canonical_bytes().expect("encode");
    let decoded = decode_cvalue(&bytes).expect("decode");
    assert_eq!(decoded, w.canonical_value());
}

#[test]
fn dyadic_rational_negative_round_trips() {
    let r = DyadicRational {
        numerator: i64::MIN,
        denom_log2: 16,
    };
    let bytes = r.canonical_bytes().expect("encode");
    decode_cvalue(&bytes).expect("decode");
}

#[test]
fn witness_kind_tag_distinguishes_variants() {
    let action = Witness::ActionStream(ActionStreamWitness {
        action_symbols: vec![],
        encoded_bits: vec![],
        action_schema_hash: h(0x00),
    });
    let assign = Witness::Assignment(AssignmentWitness {
        variables_schema_hash: h(0x00),
        assignments: vec![],
    });
    let a_bytes = action.canonical_bytes().unwrap();
    let s_bytes = assign.canonical_bytes().unwrap();
    assert_ne!(
        a_bytes, s_bytes,
        "witness variants must produce distinct canonical bytes"
    );
}
