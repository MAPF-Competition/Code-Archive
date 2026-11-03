//! Predicate dependency graph: `DependencyGraph`, `DependencyEdge`,
//! `DependencyKind`.
//!
//! Per `docs/implementation/phase2.md` §10 and `docs/anchors/02_engg_anchor.md`
//! §3. The graph records *how each closed predicate entered* `Σ_Π`:
//!
//! - `Pullback { action_schema_id }` is a proper edge `from → to` where
//!   `to = pullback(from, action_schema)`. This is the math-only edge:
//!   `f → f ∘ F_a`.
//! - `Legal { action_schema_id }`, `GoalSeed`, `ScoreSeed`, `PrimitiveSeed`
//!   are *self-edges* (`from = to`) that tag how a seed predicate entered
//!   `B_0`. The information is redundant with `PredicateOrigin` on the
//!   predicate itself; the graph carries it so downstream consumers
//!   (DepClose receipts, residual-explanation in Phase 3, relation-support
//!   tracking in Phase 6) can read origin without joining tables.
//!
//! ## Order independence
//!
//! The closure compiler builds the graph incrementally. Two iteration
//! orders may insert the same set of nodes/edges in different sequences.
//! To make the substrate hash robust to compiler implementation details,
//! canonical encoding (and thus the substrate hash) is *order-independent*:
//! `canonical_value` sorts both nodes and edges by canonical bytes before
//! emitting. `add_node` / `add_edge` are idempotent (no-op if already
//! present).
//!
//! ## Hash stability invariant
//!
//! Two `DependencyGraph` instances with the same set of nodes and edges
//! (regardless of insertion order) produce byte-identical canonical bytes
//! and therefore byte-identical content hashes. This is the
//! `GenerationHashesStable` / `SubstrateHashStable` check in the
//! `SubstrateBuildReceipt` (Phase 2D).

use std::collections::HashSet;

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{sha256, Hash256, PredicateId};

use super::action_schema_id::ActionSchemaId;
use super::normalize::enc_bytes;

// ---------------------------------------------------------------------------
// DependencyKind
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub enum DependencyKind {
    /// Proper edge: `to = pullback(from, action_schema_id)`.
    Pullback { action_schema_id: ActionSchemaId },
    /// Self-edge: predicate is the legality observable for an action
    /// schema (`Legal(·, action_schema)`).
    Legal { action_schema_id: ActionSchemaId },
    /// Self-edge: predicate seeded `B_0` from the goal expression.
    GoalSeed,
    /// Self-edge: predicate seeded `B_0` as a decomposed score component.
    ScoreSeed,
    /// Self-edge: predicate seeded `B_0` from the primitive registry.
    PrimitiveSeed,
}

impl CanonicalEncode for DependencyKind {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Pullback { action_schema_id } => CValue::Struct {
                type_name: "DependencyKind".into(),
                fields: vec![
                    ("action_schema_id".into(), action_schema_id.canonical_value()),
                    ("kind".into(), CValue::Text("pullback".into())),
                ],
            },
            Self::Legal { action_schema_id } => CValue::Struct {
                type_name: "DependencyKind".into(),
                fields: vec![
                    ("action_schema_id".into(), action_schema_id.canonical_value()),
                    ("kind".into(), CValue::Text("legal".into())),
                ],
            },
            Self::GoalSeed => CValue::Struct {
                type_name: "DependencyKind".into(),
                fields: vec![("kind".into(), CValue::Text("goal_seed".into()))],
            },
            Self::ScoreSeed => CValue::Struct {
                type_name: "DependencyKind".into(),
                fields: vec![("kind".into(), CValue::Text("score_seed".into()))],
            },
            Self::PrimitiveSeed => CValue::Struct {
                type_name: "DependencyKind".into(),
                fields: vec![("kind".into(), CValue::Text("primitive_seed".into()))],
            },
        }
    }
}

// ---------------------------------------------------------------------------
// DependencyEdge
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct DependencyEdge {
    pub from: PredicateId,
    pub to: PredicateId,
    pub kind: DependencyKind,
}

impl DependencyEdge {
    /// Convenience: build a Pullback edge `source → derived` under
    /// `action_schema_id`.
    pub fn pullback(
        source: PredicateId,
        derived: PredicateId,
        action_schema_id: ActionSchemaId,
    ) -> Self {
        Self {
            from: source,
            to: derived,
            kind: DependencyKind::Pullback { action_schema_id },
        }
    }

    /// Convenience: self-edge tagging a predicate as the `Legal(·, a)`
    /// observable for `action_schema_id`.
    pub fn legal_seed(predicate: PredicateId, action_schema_id: ActionSchemaId) -> Self {
        Self {
            from: predicate,
            to: predicate,
            kind: DependencyKind::Legal { action_schema_id },
        }
    }

    pub fn goal_seed(predicate: PredicateId) -> Self {
        Self {
            from: predicate,
            to: predicate,
            kind: DependencyKind::GoalSeed,
        }
    }

    pub fn score_seed(predicate: PredicateId) -> Self {
        Self {
            from: predicate,
            to: predicate,
            kind: DependencyKind::ScoreSeed,
        }
    }

    pub fn primitive_seed(predicate: PredicateId) -> Self {
        Self {
            from: predicate,
            to: predicate,
            kind: DependencyKind::PrimitiveSeed,
        }
    }
}

impl CanonicalEncode for DependencyEdge {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "DependencyEdge".into(),
            fields: vec![
                ("from".into(), self.from.canonical_value()),
                ("kind".into(), self.kind.canonical_value()),
                ("to".into(), self.to.canonical_value()),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// DependencyGraph
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Default)]
pub struct DependencyGraph {
    pub nodes: Vec<PredicateId>,
    pub edges: Vec<DependencyEdge>,
}

impl DependencyGraph {
    pub fn new() -> Self {
        Self::default()
    }

    /// Insert a node if not already present. Idempotent.
    pub fn add_node(&mut self, pid: PredicateId) {
        if !self.nodes.contains(&pid) {
            self.nodes.push(pid);
        }
    }

    /// Insert an edge if not already present. Idempotent on canonical
    /// bytes — identical (from, to, kind) triples collapse.
    pub fn add_edge(&mut self, edge: DependencyEdge) {
        if !self.edges.contains(&edge) {
            self.edges.push(edge);
        }
    }

    /// Number of nodes (after dedup).
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Number of edges (after dedup).
    pub fn edge_count(&self) -> usize {
        self.edges.len()
    }

    /// Content hash over the canonical-sorted view of the graph. Two
    /// graphs with the same set of nodes and edges produce identical
    /// hashes regardless of insertion order.
    pub fn canonical_hash(&self) -> Hash256 {
        let bytes = enc_bytes(self);
        Hash256::new(sha256(&bytes))
    }
}

/// Custom equality: order-independent. Two graphs are equal iff their
/// canonical sorted views match. This is the right contract for a closure
/// substrate where insertion order is an implementation detail.
impl PartialEq for DependencyGraph {
    fn eq(&self, other: &Self) -> bool {
        // Collect into HashSets for order-independent comparison.
        let self_nodes: HashSet<&PredicateId> = self.nodes.iter().collect();
        let other_nodes: HashSet<&PredicateId> = other.nodes.iter().collect();
        if self_nodes != other_nodes {
            return false;
        }
        let self_edges: HashSet<&DependencyEdge> = self.edges.iter().collect();
        let other_edges: HashSet<&DependencyEdge> = other.edges.iter().collect();
        self_edges == other_edges
    }
}

impl Eq for DependencyGraph {}

impl CanonicalEncode for DependencyGraph {
    fn canonical_value(&self) -> CValue {
        // Sort both vecs by canonical bytes for deterministic encoding.
        let mut node_refs: Vec<&PredicateId> = self.nodes.iter().collect();
        node_refs.sort_by_cached_key(|p| enc_bytes(*p));

        let mut edge_refs: Vec<&DependencyEdge> = self.edges.iter().collect();
        edge_refs.sort_by_cached_key(|e| enc_bytes(*e));

        CValue::Struct {
            type_name: "DependencyGraph".into(),
            fields: vec![
                (
                    "edges".into(),
                    CValue::List(edge_refs.iter().map(|e| e.canonical_value()).collect()),
                ),
                (
                    "nodes".into(),
                    CValue::List(node_refs.iter().map(|p| p.canonical_value()).collect()),
                ),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn pid(seed: u8) -> PredicateId {
        PredicateId::from_canonical_bytes(&[seed])
    }

    fn schema(name: &str) -> ActionSchemaId {
        ActionSchemaId::new(name).expect("valid")
    }

    // -- Idempotent inserts --------------------------------------------

    #[test]
    fn add_node_is_idempotent() {
        let mut g = DependencyGraph::new();
        g.add_node(pid(1));
        g.add_node(pid(1));
        g.add_node(pid(1));
        assert_eq!(g.node_count(), 1);
    }

    #[test]
    fn add_edge_is_idempotent() {
        let mut g = DependencyGraph::new();
        let e = DependencyEdge::pullback(pid(1), pid(2), schema("Inc"));
        g.add_edge(e.clone());
        g.add_edge(e.clone());
        assert_eq!(g.edge_count(), 1);
    }

    #[test]
    fn distinct_edges_with_same_endpoints_kept() {
        // Same (from, to) but different kinds — both retained.
        let mut g = DependencyGraph::new();
        g.add_edge(DependencyEdge::pullback(pid(1), pid(2), schema("Inc")));
        g.add_edge(DependencyEdge::pullback(pid(1), pid(2), schema("Dec")));
        assert_eq!(g.edge_count(), 2);
    }

    // -- Order independence -------------------------------------------

    #[test]
    fn canonical_value_independent_of_insert_order() {
        let mut a = DependencyGraph::new();
        a.add_node(pid(1));
        a.add_node(pid(2));
        a.add_node(pid(3));
        a.add_edge(DependencyEdge::pullback(pid(1), pid(2), schema("Inc")));
        a.add_edge(DependencyEdge::pullback(pid(2), pid(3), schema("Inc")));

        let mut b = DependencyGraph::new();
        b.add_node(pid(3));
        b.add_node(pid(2));
        b.add_node(pid(1));
        b.add_edge(DependencyEdge::pullback(pid(2), pid(3), schema("Inc")));
        b.add_edge(DependencyEdge::pullback(pid(1), pid(2), schema("Inc")));

        assert_eq!(a.canonical_hash(), b.canonical_hash());
        assert_eq!(a, b);
    }

    #[test]
    fn canonical_hash_distinguishes_content() {
        let mut a = DependencyGraph::new();
        a.add_node(pid(1));
        a.add_edge(DependencyEdge::primitive_seed(pid(1)));

        let mut b = DependencyGraph::new();
        b.add_node(pid(1));
        // Different kind even though same endpoints.
        b.add_edge(DependencyEdge::goal_seed(pid(1)));

        assert_ne!(a.canonical_hash(), b.canonical_hash());
    }

    // -- Self-edge seed kinds -----------------------------------------

    #[test]
    fn seed_helpers_produce_self_edges() {
        let p = pid(7);
        let prim = DependencyEdge::primitive_seed(p);
        assert_eq!(prim.from, prim.to);
        assert_eq!(prim.kind, DependencyKind::PrimitiveSeed);

        let goal = DependencyEdge::goal_seed(p);
        assert_eq!(goal.from, goal.to);

        let score = DependencyEdge::score_seed(p);
        assert_eq!(score.from, score.to);

        let leg = DependencyEdge::legal_seed(p, schema("Tick"));
        assert_eq!(leg.from, leg.to);
        match &leg.kind {
            DependencyKind::Legal { action_schema_id } => {
                assert_eq!(action_schema_id.as_str(), "Tick");
            }
            other => panic!("expected Legal kind, got {other:?}"),
        }
    }

    #[test]
    fn pullback_helper_is_proper_edge() {
        let e = DependencyEdge::pullback(pid(1), pid(2), schema("Tick"));
        assert_ne!(e.from, e.to);
    }

    // -- Equality ------------------------------------------------------

    #[test]
    fn graph_equality_is_order_independent() {
        let mut a = DependencyGraph::new();
        a.add_node(pid(1));
        a.add_node(pid(2));
        a.add_edge(DependencyEdge::pullback(pid(1), pid(2), schema("X")));

        let mut b = DependencyGraph::new();
        b.add_node(pid(2));
        b.add_node(pid(1));
        b.add_edge(DependencyEdge::pullback(pid(1), pid(2), schema("X")));

        assert_eq!(a, b);
    }

    #[test]
    fn graph_inequality_on_missing_edge() {
        let mut a = DependencyGraph::new();
        a.add_node(pid(1));
        a.add_node(pid(2));
        a.add_edge(DependencyEdge::pullback(pid(1), pid(2), schema("X")));

        let mut b = DependencyGraph::new();
        b.add_node(pid(1));
        b.add_node(pid(2));
        // No edge.

        assert_ne!(a, b);
    }

    // -- Empty graph ---------------------------------------------------

    #[test]
    fn empty_graph_has_stable_hash() {
        let a = DependencyGraph::new();
        let b = DependencyGraph::new();
        assert_eq!(a.canonical_hash(), b.canonical_hash());
        assert_eq!(a.node_count(), 0);
        assert_eq!(a.edge_count(), 0);
    }
}
