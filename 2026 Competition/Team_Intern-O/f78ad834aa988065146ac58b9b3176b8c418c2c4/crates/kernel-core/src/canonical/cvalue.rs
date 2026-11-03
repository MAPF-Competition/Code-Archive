//! The canonical value model.
//!
//! Per `docs/implementation/phase0.md` §0A: a tagged sum of finite primitive
//! types plus `List`, `Map`, and `Struct` aggregates. Floats and
//! platform-dependent integers are deliberately absent.

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CValue {
    Null,
    Bool(bool),
    U64(u64),
    I64(i64),
    Bytes(Vec<u8>),
    Text(String),
    List(Vec<CValue>),
    /// Map entries must be sorted by canonical key bytes and have unique keys.
    /// Both invariants are enforced at encode time.
    Map(Vec<(CValue, CValue)>),
    /// Struct fields must be sorted by field name and have unique names.
    /// Both invariants are enforced at encode time.
    Struct {
        type_name: String,
        fields: Vec<(String, CValue)>,
    },
}
