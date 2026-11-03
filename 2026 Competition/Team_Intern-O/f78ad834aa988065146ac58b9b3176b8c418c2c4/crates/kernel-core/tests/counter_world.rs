//! CounterWorld toy integration tests (`docs/implementation/phase1.md`
//! §1I + §1M).

use kernel_core::canonical::{decode_cvalue, CanonicalEncode};
use kernel_core::hash::PacketId;
use kernel_core::receipt::ReceiptStatus;
use kernel_core::replay::{build_replay_receipt, ReplayEngine, ReplayFailure};
use kernel_core::semantics::ScoreValue;
use kernel_core::toy::{CounterStep, CounterWorld, CounterWorldConfig, COUNTER_WORLD_DOMAIN};

fn fresh_verifier_id() -> kernel_core::hash::VerifierId {
    kernel_core::receipt::VerifierManifest {
        verifier_name: "kernel-core-test".into(),
        verifier_version: "0.1.0".into(),
        git_commit: None,
        build_profile: "test".into(),
        source_hash: kernel_core::hash::Hash256::new([0xEE; 32]),
        supported_receipt_versions: vec!["0.1.0".into()],
    }
    .id()
    .unwrap()
}

// ---------------------------------------------------------------------------
// Envelope shape
// ---------------------------------------------------------------------------

#[test]
fn counter_world_envelope_has_correct_domain_and_payload() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let env = pkt.to_envelope();
    assert_eq!(env.domain, COUNTER_WORLD_DOMAIN);
    // domain_payload encodes n / target / bound — recover them.
    let cfg = CounterWorldConfig::from_cvalue(&env.domain_payload).unwrap();
    assert_eq!(cfg.n, 5);
    assert_eq!(cfg.target, 3);
    assert_eq!(cfg.bound, 5);
}

#[test]
fn counter_world_packet_id_is_content_addressable() {
    let pkt_a = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let pkt_b = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    assert_eq!(pkt_a.packet_id(), pkt_b.packet_id());
    let pkt_c = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 4, // different target
        bound: 5,
    });
    assert_ne!(pkt_a.packet_id(), pkt_c.packet_id());
}

#[test]
fn counter_world_envelope_round_trips_canonically() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let env = pkt.to_envelope();
    let bytes = env.canonical_bytes().unwrap();
    let pid = PacketId::from_canonical_bytes(&bytes);
    assert_eq!(pid, pkt.packet_id());
    let decoded = decode_cvalue(&bytes).unwrap();
    assert_eq!(decoded, env.canonical_value());
}

#[test]
fn counter_world_round_trips_via_envelope() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let env = pkt.to_envelope();
    let pkt2 = CounterWorld::from_envelope(&env).expect("reconstruct");
    assert_eq!(pkt.packet_id(), pkt2.packet_id());
    assert_eq!(pkt.config().n, pkt2.config().n);
    assert_eq!(pkt.config().target, pkt2.config().target);
    assert_eq!(pkt.config().bound, pkt2.config().bound);
}

#[test]
fn from_envelope_rejects_wrong_domain() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let mut env = pkt.to_envelope();
    env.domain = "not_counter_world".into();
    assert!(CounterWorld::from_envelope(&env).is_none());
}

// ---------------------------------------------------------------------------
// §1N item 9: success fixture passes
// ---------------------------------------------------------------------------

#[test]
fn counter_success_replay() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let witness =
        pkt.witness_from_steps(vec![CounterStep::Inc, CounterStep::Inc, CounterStep::Inc]);
    let payload = ReplayEngine::new().replay(&pkt, &witness).unwrap();
    assert!(payload.replay_pass());
    assert!(payload.goal_value, "counter==3 == target==3 ⇒ goal true");
    assert_eq!(payload.score_value, ScoreValue::Scalar(3));
    assert_eq!(payload.step_count, 3);
}

// ---------------------------------------------------------------------------
// §1N item 10: goal-false fixture passes
// ---------------------------------------------------------------------------

#[test]
fn counter_goal_false_replay() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let witness = pkt.witness_from_steps(vec![CounterStep::Inc, CounterStep::Stay]);
    let payload = ReplayEngine::new().replay(&pkt, &witness).unwrap();
    assert!(payload.replay_pass(), "legal replay");
    assert!(
        !payload.goal_value,
        "counter ends at 1, target=3 ⇒ goal false"
    );
    assert_eq!(payload.score_value, ScoreValue::Scalar(1));
}

#[test]
fn counter_goal_false_receipt_pass_with_terminal_goal_false_claim() {
    // Phase 1 §1H: ReplayPASS != TerminalGoalTrue. The receipt is Pass
    // because replay was legal; the TerminalGoalTrue claim records false.
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 99,
        bound: 5,
    });
    let witness = pkt.witness_from_steps(vec![CounterStep::Inc]);
    let payload = ReplayEngine::new().replay(&pkt, &witness).unwrap();
    let receipt = build_replay_receipt(
        pkt.packet_id(),
        pkt.semantics_id(),
        witness.witness_id().unwrap(),
        fresh_verifier_id(),
        &payload,
    )
    .unwrap();
    assert_eq!(receipt.status, ReceiptStatus::Pass);
    let goal_claim = receipt
        .claims
        .iter()
        .find(|c| c.claim_type.as_str() == "terminal_goal_true")
        .unwrap();
    assert_eq!(
        goal_claim.value,
        kernel_core::canonical::CValue::Bool(false)
    );
}

// ---------------------------------------------------------------------------
// §1N item 11: bound-exceeded fixture fails deterministically
// ---------------------------------------------------------------------------

#[test]
fn counter_bound_exceeded_fail() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 2, // tight bound
    });
    // 3 actions > bound=2
    let witness =
        pkt.witness_from_steps(vec![CounterStep::Inc, CounterStep::Inc, CounterStep::Inc]);
    let payload = ReplayEngine::new().replay(&pkt, &witness).unwrap();
    assert!(!payload.replay_pass());
    assert!(matches!(
        payload.first_failure,
        Some(ReplayFailure::BoundExceeded { .. })
    ));
}

// ---------------------------------------------------------------------------
// CounterWorld counter clamps to [0, n] (saturating arithmetic)
// ---------------------------------------------------------------------------

#[test]
fn counter_clamps_to_n_on_overflow() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 2,
        target: 2,
        bound: 5,
    });
    // 4 Inc on n=2: counter goes 1, 2, 2, 2. Final = 2.
    let witness = pkt.witness_from_steps(vec![
        CounterStep::Inc,
        CounterStep::Inc,
        CounterStep::Inc,
        CounterStep::Inc,
    ]);
    let payload = ReplayEngine::new().replay(&pkt, &witness).unwrap();
    assert!(payload.replay_pass());
    assert_eq!(payload.score_value, ScoreValue::Scalar(2));
    assert!(payload.goal_value);
}

#[test]
fn counter_clamps_to_zero_on_underflow() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 0,
        bound: 5,
    });
    // Dec from 0 stays at 0 (saturating_sub).
    let witness = pkt.witness_from_steps(vec![CounterStep::Dec, CounterStep::Dec]);
    let payload = ReplayEngine::new().replay(&pkt, &witness).unwrap();
    assert!(payload.replay_pass());
    assert!(payload.goal_value, "counter=0=target");
    assert_eq!(payload.score_value, ScoreValue::Scalar(0));
}

// ---------------------------------------------------------------------------
// Determinism
// ---------------------------------------------------------------------------

#[test]
fn counter_world_replay_is_deterministic_across_calls() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let witness = pkt.witness_from_steps(vec![CounterStep::Inc, CounterStep::Inc]);
    let p1 = ReplayEngine::new().replay(&pkt, &witness).unwrap();
    let p2 = ReplayEngine::new().replay(&pkt, &witness).unwrap();
    assert_eq!(p1.canonical_bytes().unwrap(), p2.canonical_bytes().unwrap());
}

// ---------------------------------------------------------------------------
// §1N item 13: receipt verification catches witness mutation.
// ---------------------------------------------------------------------------

#[test]
fn witness_mutation_changes_witness_id_and_invalidates_receipt() {
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 5,
        target: 3,
        bound: 5,
    });
    let w1 = pkt.witness_from_steps(vec![CounterStep::Inc, CounterStep::Inc]);
    let w2 = pkt.witness_from_steps(vec![CounterStep::Inc, CounterStep::Stay]);

    let id1 = w1.witness_id().unwrap();
    let id2 = w2.witness_id().unwrap();
    assert_ne!(
        id1, id2,
        "different witness contents must yield different ids"
    );

    let p1 = ReplayEngine::new().replay(&pkt, &w1).unwrap();
    let r1 = build_replay_receipt(
        pkt.packet_id(),
        pkt.semantics_id(),
        id1,
        fresh_verifier_id(),
        &p1,
    )
    .unwrap();

    // The receipt records witness_id=id1. If we ran the engine with w2
    // and tried to claim it produced this receipt, the witness_id wouldn't
    // match — surface that explicitly.
    assert_eq!(r1.witness_id, Some(id1));
    let p2 = ReplayEngine::new().replay(&pkt, &w2).unwrap();
    let r2 = build_replay_receipt(
        pkt.packet_id(),
        pkt.semantics_id(),
        id2,
        fresh_verifier_id(),
        &p2,
    )
    .unwrap();
    let r1_bytes = r1.canonical_bytes().unwrap();
    let r2_bytes = r2.canonical_bytes().unwrap();
    assert_ne!(
        r1_bytes, r2_bytes,
        "different witness ⇒ different receipt canonical bytes"
    );
}
