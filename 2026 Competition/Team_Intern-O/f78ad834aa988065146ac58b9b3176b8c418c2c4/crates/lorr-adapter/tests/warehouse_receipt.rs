//! Warehouse map closure-receipt acceptance gate (audit A2.2-receipt).
//!
//! per `docs/lorr/05_audit_register.md` A2.2-receipt §"Definition of done"
//! and `docs/anchors/06_physics_information_matrix.md` §X.4 (the framework's
//! verified |E|=352 claim for the warehouse fixture). These tests reproduce
//! the framework's count constructively and verify every property the
//! receipt promises.

use std::collections::HashSet;

use lorr_adapter::closure_receipt::{build_receipt, replay_receipt};
use lorr_adapter::simulator::parse::parse_map;
use lorr_adapter::simulator::types::CellKind;

fn warehouse_map_str() -> String {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map");
    std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("failed to read warehouse map at {:?}: {}", path, e))
}

#[test]
fn warehouse_e_count_is_352() {
    let m = warehouse_map_str();
    let g = parse_map(&m).unwrap();
    let r = build_receipt(&g).unwrap();
    assert_eq!(
        r.e_count, 352,
        "framework's verified |E|=352 not reproduced numerically"
    );
    assert_eq!(r.upper_cut.e_count, 352);
}

#[test]
fn warehouse_s_count_is_28144() {
    let m = warehouse_map_str();
    let g = parse_map(&m).unwrap();
    let r = build_receipt(&g).unwrap();
    assert_eq!(r.s_count, 28144);
}

#[test]
fn warehouse_paths_count_matches_e() {
    let m = warehouse_map_str();
    let g = parse_map(&m).unwrap();
    let r = build_receipt(&g).unwrap();
    assert_eq!(
        r.paths.len(),
        r.e_count,
        "max-flow must equal |E| for the warehouse fixture"
    );
}

#[test]
fn warehouse_paths_are_vertex_disjoint() {
    let m = warehouse_map_str();
    let g = parse_map(&m).unwrap();
    let r = build_receipt(&g).unwrap();
    // Pairwise: union the cell sets, count must equal sum of sizes.
    let mut all: HashSet<u32> = HashSet::new();
    let mut total: usize = 0;
    for path in &r.paths {
        let unique: HashSet<u32> = path.iter().copied().collect();
        assert_eq!(unique.len(), path.len(), "intra-path duplicate cell");
        total += path.len();
        for &c in path {
            assert!(
                all.insert(c),
                "vertex {} appears in two paths (vertex-disjointness violated)",
                c
            );
        }
    }
    assert_eq!(all.len(), total, "global disjointness invariant");
}

#[test]
fn warehouse_paths_start_at_e_end_at_s() {
    let m = warehouse_map_str();
    let g = parse_map(&m).unwrap();
    let r = build_receipt(&g).unwrap();
    for path in &r.paths {
        let first = path[0] as i32;
        let last = *path.last().unwrap() as i32;
        assert_eq!(g.cell_at(first), Some(CellKind::Emitter));
        assert_eq!(g.cell_at(last), Some(CellKind::ServicePoint));
    }
}

#[test]
fn warehouse_paths_are_4_connected_walks() {
    let m = warehouse_map_str();
    let g = parse_map(&m).unwrap();
    let r = build_receipt(&g).unwrap();
    let cols = g.cols as i32;
    for path in &r.paths {
        for w in path.windows(2) {
            let (a, b) = (w[0] as i32, w[1] as i32);
            let dr = (b / cols) - (a / cols);
            let dc = (b % cols) - (a % cols);
            assert_eq!(
                dr.abs() + dc.abs(),
                1,
                "step {}->{} is not 4-connected (dr={}, dc={})",
                a,
                b,
                dr,
                dc
            );
        }
    }
}

#[test]
fn warehouse_paths_avoid_obstacles() {
    let m = warehouse_map_str();
    let g = parse_map(&m).unwrap();
    let r = build_receipt(&g).unwrap();
    for path in &r.paths {
        for &c in path {
            let kind = g.cell_at(c as i32).expect("path within grid");
            assert!(
                !matches!(kind, CellKind::Obstacle),
                "path enters obstacle cell {} (kind={:?})",
                c,
                kind
            );
        }
    }
}

#[test]
fn warehouse_replay_passes() {
    let m = warehouse_map_str();
    let g = parse_map(&m).unwrap();
    let r = build_receipt(&g).unwrap();
    let report = replay_receipt(&r, &g).expect("replay must succeed");
    assert!(
        report.all_reached,
        "not all 352 receipt robots reached their service point"
    );
    assert_eq!(report.per_path.len(), 352);
}

#[test]
fn warehouse_makespan_bound_matches_longest_path() {
    let m = warehouse_map_str();
    let g = parse_map(&m).unwrap();
    let r = build_receipt(&g).unwrap();
    let longest = r.paths.iter().map(|p| p.len() as u32).max().unwrap();
    assert_eq!(r.makespan_bound, longest);
}
