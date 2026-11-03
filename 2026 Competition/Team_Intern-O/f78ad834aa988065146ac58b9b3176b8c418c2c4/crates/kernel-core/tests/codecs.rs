//! State / action canonical codec tests (`docs/implementation/phase1.md`
//! §1C).
//!
//! Covers:
//! - implementing `CanonicalState` / `CanonicalAction` for toy types,
//! - `state_id` / `action_id` are deterministic for equal canonical values,
//! - distinct values produce distinct IDs,
//! - schema_id is metadata: it does not affect state_id (per the §1C spec
//!   default impl that hashes the value alone),
//! - new state / action / trace hash domains live under the §1C-pinned
//!   prefixes (cross-checked via the corresponding hash_* helpers).

use kernel_core::canonical::CValue;
use kernel_core::hash::{hash_action, hash_state, ActionId, Hash256, StateId};
use kernel_core::replay::{CanonicalAction, CanonicalState};

// ---------------------------------------------------------------------------
// Toy state implementing CanonicalState
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
struct Counter {
    value: u64,
    step: u64,
}

const COUNTER_STATE_SCHEMA: Hash256 = Hash256::new([0x10; 32]);
const SHADOW_COUNTER_SCHEMA: Hash256 = Hash256::new([0x99; 32]);

impl CanonicalState for Counter {
    fn state_schema_id(&self) -> Hash256 {
        COUNTER_STATE_SCHEMA
    }

    fn canonical_state_value(&self) -> CValue {
        CValue::Struct {
            type_name: "Counter".into(),
            fields: vec![
                ("step".into(), CValue::U64(self.step)),
                ("value".into(), CValue::U64(self.value)),
            ],
        }
    }
}

#[derive(Debug, Clone)]
struct ShadowCounter {
    value: u64,
    step: u64,
}

impl CanonicalState for ShadowCounter {
    fn state_schema_id(&self) -> Hash256 {
        SHADOW_COUNTER_SCHEMA
    }

    fn canonical_state_value(&self) -> CValue {
        // Same canonical bytes as Counter (intentionally) so we can verify
        // that state_id is determined by the value alone — schema_id is
        // metadata and does NOT enter the hash per the §1C default impl.
        CValue::Struct {
            type_name: "Counter".into(),
            fields: vec![
                ("step".into(), CValue::U64(self.step)),
                ("value".into(), CValue::U64(self.value)),
            ],
        }
    }
}

#[test]
fn state_id_is_deterministic_for_equal_values() {
    let a = Counter { value: 7, step: 3 };
    let b = Counter { value: 7, step: 3 };
    assert_eq!(a.state_id().unwrap(), b.state_id().unwrap());
}

#[test]
fn state_id_changes_with_value() {
    let a = Counter { value: 7, step: 3 };
    let b = Counter { value: 8, step: 3 };
    assert_ne!(a.state_id().unwrap(), b.state_id().unwrap());

    let c = Counter { value: 7, step: 4 };
    assert_ne!(a.state_id().unwrap(), c.state_id().unwrap());
}

#[test]
fn state_id_matches_explicit_hash_state() {
    let a = Counter { value: 7, step: 3 };
    let bytes = a.canonical_state_bytes().unwrap();
    let direct = hash_state(&bytes);
    let via = a.state_id().unwrap();
    assert_eq!(via.as_hash(), &direct);
}

#[test]
fn state_id_independent_of_schema_per_phase1_spec() {
    // §1C default impl hashes only canonical_state_value, not the schema.
    // This documents that contract: identical canonical values produce
    // identical state_ids even when schema_ids differ.
    let counter = Counter { value: 7, step: 3 };
    let shadow = ShadowCounter { value: 7, step: 3 };
    assert_eq!(
        counter.state_id().unwrap(),
        shadow.state_id().unwrap(),
        "state_id collapses across schemas with identical canonical values"
    );
    // But the schema_id field itself differs — it remains available as
    // metadata for receipts to record which type was meant.
    assert_ne!(counter.state_schema_id(), shadow.state_schema_id());
}

// ---------------------------------------------------------------------------
// Toy action implementing CanonicalAction
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    Inc,
    Dec,
    Stay,
}

const STEP_SCHEMA: Hash256 = Hash256::new([0x20; 32]);

impl CanonicalAction for Step {
    fn action_schema_id(&self) -> Hash256 {
        STEP_SCHEMA
    }

    fn canonical_action_value(&self) -> CValue {
        let kind = match self {
            Step::Inc => "inc",
            Step::Dec => "dec",
            Step::Stay => "stay",
        };
        CValue::Struct {
            type_name: "Step".into(),
            fields: vec![("kind".into(), CValue::Text(kind.into()))],
        }
    }
}

#[test]
fn action_id_is_deterministic() {
    assert_eq!(
        Step::Inc.action_id().unwrap(),
        Step::Inc.action_id().unwrap()
    );
    assert_eq!(
        Step::Stay.action_id().unwrap(),
        Step::Stay.action_id().unwrap()
    );
}

#[test]
fn action_id_distinguishes_variants() {
    let inc = Step::Inc.action_id().unwrap();
    let dec = Step::Dec.action_id().unwrap();
    let stay = Step::Stay.action_id().unwrap();
    assert_ne!(inc, dec);
    assert_ne!(dec, stay);
    assert_ne!(inc, stay);
}

#[test]
fn action_id_matches_explicit_hash_action() {
    let bytes = Step::Inc.canonical_action_bytes().unwrap();
    let direct = hash_action(&bytes);
    let via = Step::Inc.action_id().unwrap();
    assert_eq!(via.as_hash(), &direct);
}

// ---------------------------------------------------------------------------
// State and action IDs live in different domains: an action with the same
// canonical bytes as a state cannot collide with that state's id.
// ---------------------------------------------------------------------------

#[test]
fn state_action_domain_separation() {
    // Build a Counter and a Step whose canonical encodings might be
    // similar in shape; their ids must still differ because the domain
    // prefix differs.
    let s = Counter { value: 1, step: 0 };
    let a = Step::Stay;

    let s_bytes = s.canonical_state_bytes().unwrap();
    let a_bytes = a.canonical_action_bytes().unwrap();

    // The canonical bytes themselves differ (different Struct shapes), so
    // we additionally cross-check by deliberately hashing the action's
    // bytes under the state domain to prove the domain prefix moves the
    // hash:
    let same_bytes_under_state_domain = StateId::from_canonical_bytes(&a_bytes);
    let same_bytes_under_action_domain = ActionId::from_canonical_bytes(&a_bytes);
    assert_ne!(
        same_bytes_under_state_domain.as_hash(),
        same_bytes_under_action_domain.as_hash(),
        "domain prefix must distinguish state vs action even on identical bytes"
    );

    // Sanity: each id matches its own domain hash.
    assert_eq!(s.state_id().unwrap().as_hash(), &hash_state(&s_bytes));
    assert_eq!(a.action_id().unwrap().as_hash(), &hash_action(&a_bytes));
}
