//! Primitive registry, primitive declarations, IDs, sorts, and codomains.
//!
//! Per `docs/implementation/phase1.md` §1A.
//!
//! A *primitive* is not a raw memory field; it is a binary or finite-domain
//! distinction with declared meaning. The registry is the packet's declared
//! vocabulary — every reference in `GoalExpr` / `ScoreExpr` (Phase 1B) must
//! resolve to a primitive declared here.
//!
//! `PrimitiveKind` says what the primitive *returns*:
//! `BoolPredicate` / `IntValue` / `EnumFamily { variants, exactly_one }`.
//! Score participation is *not* a primitive kind — it is carried by
//! `ScoreExpr` and `ScoreManifest.primitive_refs`. Per the locked decision:
//! `PrimitiveKind` says what the value type is; `ScoreExpr` says how the
//! score is computed.

use std::collections::{HashMap, HashSet};
use std::fmt;

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::Hash256;

use super::errors::{PrimitiveIdError, PrimitiveRegistryError};

// ---------------------------------------------------------------------------
// PrimitiveId
// ---------------------------------------------------------------------------

/// Canonical primitive identifier. Validated to ASCII per phase1.md §1A:
/// `[A-Za-z0-9_\-./:]+`, non-empty, no whitespace.
///
/// IDs do not encode tuple indices. `x[r,v,t]` is represented as
/// `(PrimitiveId("x"), arity = 3, domain = [DomainSort("r"), …])` and
/// referenced at expression sites via `PrimitiveRef { id, args }`.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PrimitiveId(String);

impl PrimitiveId {
    pub fn new(s: impl Into<String>) -> Result<Self, PrimitiveIdError> {
        let s: String = s.into();
        if s.is_empty() {
            return Err(PrimitiveIdError::Empty);
        }
        for (i, b) in s.bytes().enumerate() {
            let ok = matches!(
                b,
                b'A'..=b'Z' | b'a'..=b'z' | b'0'..=b'9' | b'_' | b'-' | b'.' | b'/' | b':'
            );
            if !ok {
                return Err(PrimitiveIdError::InvalidChar {
                    byte: b,
                    position: i,
                });
            }
        }
        Ok(Self(s))
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl fmt::Display for PrimitiveId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl CanonicalEncode for PrimitiveId {
    fn canonical_value(&self) -> CValue {
        CValue::Text(self.0.clone())
    }
}

// ---------------------------------------------------------------------------
// DomainSort
// ---------------------------------------------------------------------------

/// Type name of an indexing argument (e.g. `"robot_id"`, `"vertex_id"`,
/// `"tick"`). Phase 1 stores these as opaque strings; strong sort checking
/// is a Phase 4+ adapter concern.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct DomainSort(pub String);

impl DomainSort {
    pub fn new(s: impl Into<String>) -> Self {
        Self(s.into())
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl CanonicalEncode for DomainSort {
    fn canonical_value(&self) -> CValue {
        CValue::Text(self.0.clone())
    }
}

// ---------------------------------------------------------------------------
// DomainArg
// ---------------------------------------------------------------------------

/// Concrete value supplied to a primitive's index slot at a reference site.
///
/// `Symbol` (rather than `Text`) signals that these are *semantic IDs*
/// (e.g. `"agent_5"`, `"goal_a"`), not arbitrary prose — per the locked
/// decision in the Phase 1 pre-flight.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub enum DomainArg {
    Int(i64),
    Symbol(String),
}

impl CanonicalEncode for DomainArg {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Int(n) => CValue::Struct {
                type_name: "DomainArg".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("int".into())),
                    ("value".into(), CValue::I64(*n)),
                ],
            },
            Self::Symbol(s) => CValue::Struct {
                type_name: "DomainArg".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("symbol".into())),
                    ("value".into(), CValue::Text(s.clone())),
                ],
            },
        }
    }
}

// ---------------------------------------------------------------------------
// Codomain
// ---------------------------------------------------------------------------

/// The value space a primitive returns.
///
/// Coheres with `PrimitiveKind`: `BoolPredicate ⇔ Codomain::Bool`,
/// `IntValue ⇔ Codomain::Int`, `EnumFamily { variants } ⇔
/// Codomain::Enum(variants)`. The registry validator enforces this
/// coherence (`PrimitiveRegistryError::KindCodomainMismatch`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Codomain {
    Bool,
    Int,
    Enum(Vec<String>),
}

impl CanonicalEncode for Codomain {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Bool => CValue::Struct {
                type_name: "Codomain".into(),
                fields: vec![("kind".into(), CValue::Text("bool".into()))],
            },
            Self::Int => CValue::Struct {
                type_name: "Codomain".into(),
                fields: vec![("kind".into(), CValue::Text("int".into()))],
            },
            Self::Enum(variants) => CValue::Struct {
                type_name: "Codomain".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("enum".into())),
                    (
                        "variants".into(),
                        CValue::List(variants.iter().map(|v| CValue::Text(v.clone())).collect()),
                    ),
                ],
            },
        }
    }
}

// ---------------------------------------------------------------------------
// PrimitiveKind
// ---------------------------------------------------------------------------

/// What kind of value a primitive returns.
///
/// Per the Phase 1 locked taxonomy:
///
/// - `BoolPredicate` — Boolean-valued primitive (e.g. `at[r,v,t]`,
///   `legal[r,a,t]`, `collision[v,t]`).
/// - `IntValue` — integer-valued (e.g. `completed_count[t]`).
/// - `EnumFamily { variants, exactly_one }` — finite-domain enum-valued.
///   With `exactly_one = true`, exactly one variant holds at a time
///   (e.g. `q_phase[r,k,t]` over `{unassigned, assigned_reassignable,
///   carrying, completed}`). The `exactly_one` semantics are *declared*
///   here; *enforcement* (legal phase transitions for MAPF/LoRR) lands in
///   Phase 4.
///
/// `Score` is **not** a kind — it is an expression over primitives,
/// carried by `ScoreExpr` (Phase 1B) and `ScoreManifest.primitive_refs`
/// (Phase 0).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PrimitiveKind {
    BoolPredicate,
    IntValue,
    EnumFamily {
        variants: Vec<String>,
        exactly_one: bool,
    },
}

impl PrimitiveKind {
    pub fn as_kind_str(&self) -> &'static str {
        match self {
            Self::BoolPredicate => "bool_predicate",
            Self::IntValue => "int_value",
            Self::EnumFamily { .. } => "enum_family",
        }
    }
}

impl CanonicalEncode for PrimitiveKind {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::BoolPredicate => CValue::Struct {
                type_name: "PrimitiveKind".into(),
                fields: vec![("kind".into(), CValue::Text("bool_predicate".into()))],
            },
            Self::IntValue => CValue::Struct {
                type_name: "PrimitiveKind".into(),
                fields: vec![("kind".into(), CValue::Text("int_value".into()))],
            },
            Self::EnumFamily {
                variants,
                exactly_one,
            } => CValue::Struct {
                type_name: "PrimitiveKind".into(),
                fields: vec![
                    ("exactly_one".into(), CValue::Bool(*exactly_one)),
                    ("kind".into(), CValue::Text("enum_family".into())),
                    (
                        "variants".into(),
                        CValue::List(variants.iter().map(|v| CValue::Text(v.clone())).collect()),
                    ),
                ],
            },
        }
    }
}

// ---------------------------------------------------------------------------
// PrimitiveDecl
// ---------------------------------------------------------------------------

/// Declaration of a single primitive in the registry.
///
/// `id`, `kind`, and `codomain` together specify the primitive's *interface*.
/// `arity` and `domain` specify the *index signature* (matched against
/// `PrimitiveRef.args.len()` at expression sites). `semantics_id` content-
/// addresses the code-ready semantics of the primitive — any change to the
/// underlying semantics produces a different `semantics_id` and invalidates
/// receipts that referenced the prior version.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PrimitiveDecl {
    pub id: PrimitiveId,
    pub kind: PrimitiveKind,
    pub arity: u32,
    pub domain: Vec<DomainSort>,
    pub codomain: Codomain,
    pub semantics_id: Hash256,
}

impl CanonicalEncode for PrimitiveDecl {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "PrimitiveDecl".into(),
            fields: vec![
                ("arity".into(), CValue::U64(self.arity as u64)),
                ("codomain".into(), self.codomain.canonical_value()),
                (
                    "domain".into(),
                    CValue::List(self.domain.iter().map(|d| d.canonical_value()).collect()),
                ),
                ("id".into(), self.id.canonical_value()),
                ("kind".into(), self.kind.canonical_value()),
                ("semantics_id".into(), self.semantics_id.canonical_value()),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// PrimitiveRegistry
// ---------------------------------------------------------------------------

/// The packet's declared primitive vocabulary.
///
/// Field name `primitive_manifest` is preserved on `PacketEnvelope` per the
/// Phase 1 locked decision: keep envelope naming stable across the Phase 0 →
/// Phase 1 schema migration, while Phase 1 internal code uses the more
/// accurate `PrimitiveRegistry` type name.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PrimitiveRegistry {
    pub primitives: Vec<PrimitiveDecl>,
}

impl PrimitiveRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    /// Lookup by id. `O(n)`; sufficient for Phase 1 (registries are small).
    pub fn get(&self, id: &str) -> Option<&PrimitiveDecl> {
        self.primitives.iter().find(|p| p.id.as_str() == id)
    }

    /// All declared primitive ids as a borrow set.
    pub fn ids(&self) -> HashSet<&str> {
        self.primitives.iter().map(|p| p.id.as_str()).collect()
    }

    /// Validate the registry against the §1A invariants and the kind /
    /// codomain coherence rule. Errors are *collected* — the caller sees
    /// every violation in one pass.
    pub fn validate(&self) -> Result<(), Vec<PrimitiveRegistryError>> {
        let mut errors: Vec<PrimitiveRegistryError> = Vec::new();
        let mut seen: HashMap<&str, ()> = HashMap::new();
        let mut already_reported_dup: HashSet<&str> = HashSet::new();

        for p in &self.primitives {
            // Unique IDs (one error per offending id, even if it appears 3+ times).
            if seen.insert(p.id.as_str(), ()).is_some()
                && already_reported_dup.insert(p.id.as_str())
            {
                errors.push(PrimitiveRegistryError::DuplicateId(
                    p.id.as_str().to_string(),
                ));
            }

            // Kind / codomain coherence.
            match &p.kind {
                PrimitiveKind::BoolPredicate => {
                    if !matches!(p.codomain, Codomain::Bool) {
                        errors.push(PrimitiveRegistryError::KindCodomainMismatch {
                            primitive: p.id.as_str().to_string(),
                            detail: "BoolPredicate kind requires Codomain::Bool".into(),
                        });
                    }
                }
                PrimitiveKind::IntValue => {
                    if !matches!(p.codomain, Codomain::Int) {
                        errors.push(PrimitiveRegistryError::KindCodomainMismatch {
                            primitive: p.id.as_str().to_string(),
                            detail: "IntValue kind requires Codomain::Int".into(),
                        });
                    }
                }
                PrimitiveKind::EnumFamily { variants, .. } => {
                    if variants.is_empty() {
                        errors.push(PrimitiveRegistryError::EmptyEnumVariants(
                            p.id.as_str().to_string(),
                        ));
                    }
                    let mut vseen: HashSet<&str> = HashSet::new();
                    for v in variants {
                        if !vseen.insert(v.as_str()) {
                            errors.push(PrimitiveRegistryError::DuplicateEnumVariant {
                                primitive: p.id.as_str().to_string(),
                                variant: v.clone(),
                            });
                        }
                    }
                    match &p.codomain {
                        Codomain::Enum(c_variants) => {
                            if c_variants != variants {
                                errors.push(PrimitiveRegistryError::KindCodomainMismatch {
                                    primitive: p.id.as_str().to_string(),
                                    detail:
                                        "EnumFamily variants must equal Codomain::Enum variants"
                                            .into(),
                                });
                            }
                        }
                        _ => errors.push(PrimitiveRegistryError::KindCodomainMismatch {
                            primitive: p.id.as_str().to_string(),
                            detail: "EnumFamily kind requires Codomain::Enum".into(),
                        }),
                    }
                }
            }

            // Arity matches domain length.
            if p.arity as usize != p.domain.len() {
                errors.push(PrimitiveRegistryError::ArityMismatch {
                    primitive: p.id.as_str().to_string(),
                    declared: p.arity,
                    actual: p.domain.len(),
                });
            }
        }

        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }
}

impl CanonicalEncode for PrimitiveRegistry {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "PrimitiveRegistry".into(),
            fields: vec![(
                "primitives".into(),
                CValue::List(
                    self.primitives
                        .iter()
                        .map(|p| p.canonical_value())
                        .collect(),
                ),
            )],
        }
    }
}
