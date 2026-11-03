//! Schedule witness (MAPF/LoRR shape).
//!
//! Per `docs/implementation/phase0.md` §0H. The Phase 0 schema is
//! domain-neutral; the MAPF/LoRR adapter (Phase 4) fills in
//! `path_encoding` and `task_events` with its specific shapes — typically
//! the (x, y, z, q) decode of an oriented path-current per
//! `docs/lorr/01_problem_formulation.md` §6.

use crate::canonical::{CValue, CanonicalEncode};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ScheduleWitness {
    pub horizon: u64,
    pub agent_count: u64,
    pub path_encoding: CValue,
    pub task_events: CValue,
}

impl CanonicalEncode for ScheduleWitness {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ScheduleWitness".into(),
            fields: vec![
                ("agent_count".into(), CValue::U64(self.agent_count)),
                ("horizon".into(), CValue::U64(self.horizon)),
                ("path_encoding".into(), self.path_encoding.clone()),
                ("task_events".into(), self.task_events.clone()),
            ],
        }
    }
}
