//! `CounterResidualProvider` — Phase 3's CounterWorld `ResidualProvider`.
//!
//! Per `docs/implementation/phase3.md` §11 and
//! `docs/lorr/05_audit_register.md` A1.
//!
//! The provider exposes `R_π` for CounterWorld as the *set of terminal
//! states reachable from the prefix's deterministic post-state*. Concretely:
//!
//! 1. Replay the prefix's `BranchChoice`s as `CounterStep`s starting from
//!    `(counter=0, step=0)`. The result is a single deterministic
//!    `CounterWorldState`.
//! 2. Enumerate every legal completion (`Inc / Dec / Stay`) of the
//!    remaining `bound - len(prefix)` steps, applying the same clamped
//!    transition law as `CounterWorld`.
//! 3. Collect each completion's terminal state. The deduplicated set is
//!    `R_π`.
//!
//! Two consequences:
//!
//! - `A(π)`, the answer support of the goal `counter == target`, is
//!   `Bool { possible_false, possible_true }` over whether any terminal
//!   state has `counter == target`.
//! - `(L_π, U_π)`, the score bounds, are min / max of `counter` over
//!   `R_π`. Because `R_π` is enumerated exhaustively, the bounds are
//!   exact and the certificate kind is `ExhaustiveFinite`.
//!
//! Soundness: this is the canonical Phase-3 toy implementation per
//! phase3.md §11 — finite enumeration is allowed for toys. CLAUDE.md §4
//! forbids enumeration-as-a-generic-requirement, but the per-domain
//! provider trait is the right place to host it.

use std::collections::BTreeMap;

use crate::canonical::CValue;
use crate::closure::ClosureSubstrate;
use crate::forcing::{
    AnswerSupport, BoundCertificateKind, BranchChoice, ChildResidual, Prefix, ResidualError,
    ResidualProvider, ScoreBounds,
};
use crate::hash::{sha256, Hash256};
use crate::semantics::ScoreValue;

use super::counter_world::{CounterStep, CounterWorldConfig, CounterWorldState};

/// Phase-3 residual provider for `CounterWorld`.
///
/// Per `docs/implementation/phase3.md` §11. Carries only the
/// `CounterWorldConfig` (n / target / bound) — every residual is
/// recomputed from the prefix on demand, so the provider is
/// immutable across queries.
#[derive(Debug, Clone)]
pub struct CounterResidualProvider {
    pub config: CounterWorldConfig,
}

impl CounterResidualProvider {
    pub fn new(config: CounterWorldConfig) -> Self {
        Self { config }
    }

    /// Apply a single `CounterStep` to a state under CounterWorld's
    /// clamped saturating arithmetic. Mirrors
    /// `counter_world::CounterWorld::transition` exactly.
    fn apply(&self, state: CounterWorldState, step: CounterStep) -> CounterWorldState {
        let counter = match step {
            CounterStep::Inc => state.counter.saturating_add(1).min(self.config.n),
            CounterStep::Dec => state.counter.saturating_sub(1),
            CounterStep::Stay => state.counter,
        };
        CounterWorldState {
            counter,
            step: state.step + 1,
        }
    }

    /// Replay the prefix as a deterministic state starting from
    /// `(counter=0, step=0)`. Returns
    /// `ResidualError::IncompleteSubstrate` if a prefix choice cannot be
    /// converted to a `CounterStep` — this is the "missing relation"
    /// signal that the substrate cannot answer the query.
    fn replay_prefix(&self, prefix: &Prefix) -> Result<CounterWorldState, ResidualError> {
        let mut state = CounterWorldState {
            counter: 0,
            step: 0,
        };
        for choice in &prefix.choices {
            let step = choice_to_step(choice)?;
            if state.step >= self.config.bound {
                return Err(ResidualError::BoundExceeded {
                    steps: state.step + 1,
                    bound: self.config.bound,
                });
            }
            state = self.apply(state, step);
        }
        Ok(state)
    }

    /// Enumerate every legal completion of `remaining` steps from
    /// `seed`. The result deduplicates terminal states (different
    /// trajectories that end at the same `(counter, step)` collapse to
    /// a single residual entry).
    fn enumerate_terminals(
        &self,
        seed: CounterWorldState,
        remaining: u64,
    ) -> Vec<CounterWorldState> {
        // BTreeMap keyed on (counter, step) gives us deterministic
        // dedup + sort without an extra Sort pass.
        let mut frontier: BTreeMap<(u64, u64), CounterWorldState> = BTreeMap::new();
        frontier.insert((seed.counter, seed.step), seed);

        for _ in 0..remaining {
            let mut next: BTreeMap<(u64, u64), CounterWorldState> = BTreeMap::new();
            for s in frontier.values() {
                for step in [CounterStep::Inc, CounterStep::Dec, CounterStep::Stay] {
                    let s2 = self.apply(*s, step);
                    next.insert((s2.counter, s2.step), s2);
                }
            }
            frontier = next;
        }
        frontier.into_values().collect()
    }
}

/// Convert a `BranchChoice` into a `CounterStep`.
///
/// Per `docs/implementation/phase3.md` §3 + §11. Only `Symbol("Inc" |
/// "Dec" | "Stay")` is recognised. Anything else is `IncompleteSubstrate`
/// — we refuse to invent a heuristic interpretation.
fn choice_to_step(choice: &BranchChoice) -> Result<CounterStep, ResidualError> {
    match choice {
        BranchChoice::Symbol(s) => match CounterStep::parse(s) {
            Some(step) => Ok(step),
            None => Err(ResidualError::UnknownChoice {
                detail: format!("unknown CounterWorld step symbol: {s:?}"),
            }),
        },
        other => Err(ResidualError::IncompleteSubstrate {
            detail: format!(
                "CounterWorld substrate does not interpret BranchChoice::{} as an action",
                other.kind_str()
            ),
        }),
    }
}

/// Hash a residual (sorted `Vec<CounterWorldState>`) to its canonical
/// content hash. Used by the classifier as `ForcingOutput.residual_hash`.
fn residual_to_hash(residual: &[CounterWorldState]) -> Hash256 {
    let mut sorted: Vec<&CounterWorldState> = residual.iter().collect();
    sorted.sort_by_key(|s| (s.counter, s.step));
    let cv = CValue::List(
        sorted
            .iter()
            .map(|s| CValue::Struct {
                type_name: "CounterWorldState".into(),
                fields: vec![
                    ("counter".into(), CValue::U64(s.counter)),
                    ("step".into(), CValue::U64(s.step)),
                ],
            })
            .collect(),
    );
    let bytes = crate::canonical::encode_cvalue(&cv).expect("CounterWorldState always encodable");
    Hash256::new(sha256(&bytes))
}

impl ResidualProvider for CounterResidualProvider {
    type Residual = Vec<CounterWorldState>;

    fn root_residual(
        &self,
        _substrate: &ClosureSubstrate,
    ) -> Result<Self::Residual, ResidualError> {
        let seed = CounterWorldState {
            counter: 0,
            step: 0,
        };
        Ok(self.enumerate_terminals(seed, self.config.bound))
    }

    fn residual_for_prefix(
        &self,
        _substrate: &ClosureSubstrate,
        prefix: &Prefix,
    ) -> Result<Self::Residual, ResidualError> {
        let post = self.replay_prefix(prefix)?;
        let consumed = post.step;
        if consumed > self.config.bound {
            return Err(ResidualError::BoundExceeded {
                steps: consumed,
                bound: self.config.bound,
            });
        }
        let remaining = self.config.bound - consumed;
        Ok(self.enumerate_terminals(post, remaining))
    }

    fn children(
        &self,
        _substrate: &ClosureSubstrate,
        prefix: &Prefix,
        _residual: &Self::Residual,
    ) -> Result<Vec<ChildResidual<Self::Residual>>, ResidualError> {
        let post = self.replay_prefix(prefix)?;
        if post.step >= self.config.bound {
            // No further actions possible — caller has already learned
            // this is a terminal-style prefix.
            return Ok(Vec::new());
        }
        let remaining = self.config.bound - post.step - 1;
        let mut out = Vec::with_capacity(3);
        for step in [CounterStep::Inc, CounterStep::Dec, CounterStep::Stay] {
            let seed = self.apply(post, step);
            let child_residual = self.enumerate_terminals(seed, remaining);
            let residual_hash = residual_to_hash(&child_residual);
            out.push(ChildResidual {
                choice: BranchChoice::Symbol(step.as_str().into()),
                residual: child_residual,
                residual_hash,
            });
        }
        Ok(out)
    }

    fn answer_support(
        &self,
        _substrate: &ClosureSubstrate,
        residual: &Self::Residual,
    ) -> Result<AnswerSupport, ResidualError> {
        if residual.is_empty() {
            return Ok(AnswerSupport::Empty);
        }
        let mut possible_true = false;
        let mut possible_false = false;
        for s in residual {
            // Goal predicate: counter == target. CounterWorld stores
            // `counter` as u64 and `target` as i64; cast at the boundary
            // (target may be negative, in which case the equality is
            // never true for the unsigned counter).
            let hits = i64::try_from(s.counter)
                .map(|c| c == self.config.target)
                .unwrap_or(false);
            if hits {
                possible_true = true;
            } else {
                possible_false = true;
            }
            if possible_true && possible_false {
                break;
            }
        }
        Ok(AnswerSupport::Bool {
            possible_false,
            possible_true,
        })
    }

    fn score_bounds(
        &self,
        _substrate: &ClosureSubstrate,
        residual: &Self::Residual,
    ) -> Result<ScoreBounds, ResidualError> {
        if residual.is_empty() {
            return Ok(ScoreBounds {
                lower: None,
                upper: None,
                objective_sense: crate::packet::ObjectiveSense::Maximize,
                certificate_kind: BoundCertificateKind::ExhaustiveFinite,
                exact: true,
            });
        }
        let lower = residual.iter().map(|s| s.counter as i64).min().unwrap();
        let upper = residual.iter().map(|s| s.counter as i64).max().unwrap();
        Ok(ScoreBounds {
            lower: Some(ScoreValue::Scalar(lower)),
            upper: Some(ScoreValue::Scalar(upper)),
            objective_sense: crate::packet::ObjectiveSense::Maximize,
            certificate_kind: BoundCertificateKind::ExhaustiveFinite,
            exact: true,
        })
    }

    fn residual_hash(&self, residual: &Self::Residual) -> Hash256 {
        residual_to_hash(residual)
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::closure::{ClosureCompiler, ClosureSubstrate};
    use crate::toy::{CounterClosureAdapter, CounterWorld};

    fn build_substrate(cfg: CounterWorldConfig) -> (CounterWorld, ClosureSubstrate) {
        let world = CounterWorld::new(cfg);
        let adapter = CounterClosureAdapter::from_world(&world);
        let input = adapter.build_input(world.packet_id(), world.semantics_id(), 5);
        let substrate = ClosureCompiler::compile(input, &adapter).expect("compiles");
        (world, substrate)
    }

    fn prefix(world: &CounterWorld, sub: &ClosureSubstrate, steps: &[CounterStep]) -> Prefix {
        Prefix::build(
            world.packet_id(),
            sub.substrate_hash,
            steps
                .iter()
                .map(|s| BranchChoice::Symbol(s.as_str().into()))
                .collect(),
        )
        .unwrap()
    }

    #[test]
    fn root_residual_enumerates_all_terminals() {
        let cfg = CounterWorldConfig {
            n: 3,
            target: 1,
            bound: 2,
        };
        let (_, sub) = build_substrate(cfg);
        let provider = CounterResidualProvider::new(cfg);
        let r = provider.root_residual(&sub).unwrap();
        // From (0,0) with 2 steps: counter ∈ {0..2} (saturating). Step=2 always.
        assert!(!r.is_empty());
        assert!(r.iter().all(|s| s.step == 2));
    }

    #[test]
    fn answer_support_bool_signals_target_reachability() {
        let cfg = CounterWorldConfig {
            n: 5,
            target: 5,
            bound: 2, // not enough to reach 5
        };
        let (world, sub) = build_substrate(cfg);
        let provider = CounterResidualProvider::new(cfg);
        let p = prefix(&world, &sub, &[]);
        let r = provider.residual_for_prefix(&sub, &p).unwrap();
        let support = provider.answer_support(&sub, &r).unwrap();
        match support {
            AnswerSupport::Bool {
                possible_false,
                possible_true,
            } => {
                assert!(possible_false);
                assert!(!possible_true, "target 5 unreachable in 2 steps from 0");
            }
            other => panic!("expected Bool answer support, got {other:?}"),
        }
    }

    #[test]
    fn score_bounds_reflect_min_max_counter_in_residual() {
        let cfg = CounterWorldConfig {
            n: 5,
            target: 3,
            bound: 3,
        };
        let (world, sub) = build_substrate(cfg);
        let provider = CounterResidualProvider::new(cfg);
        let p = prefix(&world, &sub, &[]);
        let r = provider.residual_for_prefix(&sub, &p).unwrap();
        let b = provider.score_bounds(&sub, &r).unwrap();
        // From (0,0) with 3 steps and saturating Dec: min counter=0, max=3.
        assert_eq!(b.lower, Some(ScoreValue::Scalar(0)));
        assert_eq!(b.upper, Some(ScoreValue::Scalar(3)));
        assert!(b.exact);
        assert_eq!(b.certificate_kind, BoundCertificateKind::ExhaustiveFinite);
    }

    #[test]
    fn children_returns_three_branches_when_steps_remain() {
        let cfg = CounterWorldConfig {
            n: 3,
            target: 2,
            bound: 3,
        };
        let (world, sub) = build_substrate(cfg);
        let provider = CounterResidualProvider::new(cfg);
        let p = prefix(&world, &sub, &[]);
        let r = provider.root_residual(&sub).unwrap();
        let kids = provider.children(&sub, &p, &r).unwrap();
        assert_eq!(kids.len(), 3, "Inc / Dec / Stay each get one child");
    }

    #[test]
    fn children_returns_empty_when_bound_exhausted() {
        let cfg = CounterWorldConfig {
            n: 3,
            target: 2,
            bound: 2,
        };
        let (world, sub) = build_substrate(cfg);
        let provider = CounterResidualProvider::new(cfg);
        let p = prefix(&world, &sub, &[CounterStep::Inc, CounterStep::Inc]);
        let r = provider.residual_for_prefix(&sub, &p).unwrap();
        let kids = provider.children(&sub, &p, &r).unwrap();
        assert!(kids.is_empty());
    }

    #[test]
    fn unknown_branch_choice_signals_incomplete_substrate() {
        let cfg = CounterWorldConfig {
            n: 3,
            target: 2,
            bound: 3,
        };
        let (world, sub) = build_substrate(cfg);
        let provider = CounterResidualProvider::new(cfg);
        let p = Prefix::build(
            world.packet_id(),
            sub.substrate_hash,
            vec![BranchChoice::Bit(true)],
        )
        .unwrap();
        let err = provider.residual_for_prefix(&sub, &p).unwrap_err();
        assert!(matches!(err, ResidualError::IncompleteSubstrate { .. }));
    }
}
