#!/usr/bin/env python3
"""RED-first unit tests for the field_synth -> .w bridge
(docs/OFFLINE_ANNEAL_SMALLMAP_PLAN.md §1.5 OF-0b).

The bridge is the offline critical path: it turns measured [FLOWSUM] directional
flow into a loadable Int4 .w guidance field. It is pure/deterministic (the outer
probe loop + alpha line-search live elsewhere), so it is unit-tested here with no
subprocess. Direction indices MUST stay byte-consistent with
default_planner/utils.cpp get_d (0=E,1=S,2=W,3=N), else penalties land on the
transposed direction and silently steer the wrong way.
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "scripts", "ggo"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "scripts"))
import wformat        # noqa: E402
import synth_to_w     # noqa: E402


# t2 anchor: get_d(diff,cols) = (diff==1)?0 : (diff==-1)?2 : (diff==cols)?1 : 3.
# edge_direction adds the adjacency guard (row-wrap is not a real 4-neighbour).
def test_direction_matches_get_d():
    cols, rows = 3, 3
    # center cell 4 in a 3x3 grid; its 4 real neighbours.
    assert synth_to_w.edge_direction(4, 5, cols, rows) == 0  # +1 East
    assert synth_to_w.edge_direction(4, 7, cols, rows) == 1  # +cols South
    assert synth_to_w.edge_direction(4, 3, cols, rows) == 2  # -1 West
    assert synth_to_w.edge_direction(4, 1, cols, rows) == 3  # -cols North


# t8: a +1 diff that wraps a row (from at last column) is NOT East — it is an
# illegal adjacency the executor never emits; the bridge must reject it so a
# corrupt line cannot write a transposed penalty.
def test_direction_rejects_row_wrap():
    cols, rows = 3, 3
    # cell 2 is col 2 (last). 2->3 is diff +1 but physically wraps to next row.
    assert synth_to_w.edge_direction(2, 3, cols, rows) is None
    # cell 3 is col 0. 3->2 is diff -1 but wraps to previous row.
    assert synth_to_w.edge_direction(3, 2, cols, rows) is None
    # non-adjacent diff -> None.
    assert synth_to_w.edge_direction(0, 5, cols, rows) is None


# t1: a single counterflow edge writes a penalty ONLY on the minority direction's
# slot; everything else stays zero (neutral = byte-identical-OFF for those cells).
def test_single_counterflow_minority_only():
    rows, cols, cells = 1, 4, 4
    # edge cell0<->cell1: ab=flow(0->1)=9, ba=flow(1->0)=3. Majority is 0->1, so
    # the minority direction to DISCOURAGE is 1->0 (diff -1 => West => dir 2).
    line = "[FLOWSUM] edges_hot=1 counterflow_total=3 top:[(0,1,9,3)]"
    field = synth_to_w.build_field([line], [], rows, cols, cells, calib=1)
    assert field[1][2] == 3          # counterflow=min(9,3)=3 on cell1 West slot
    # every other slot is zero
    for c in range(cells):
        for d in range(4):
            if (c, d) != (1, 2):
                assert field[c][d] == 0


# t2b: penalties land on the correct 4 slots for all directions.
def test_all_four_directions_land():
    rows, cols, cells = 3, 3, 9
    # For each neighbour n of center 4, craft an edge whose minority is (4,n) so
    # the penalty sits on cell4's direction-to-n slot. minority=(a,b) iff ab<ba.
    lines = [
        "[FLOWSUM] edges_hot=4 counterflow_total=8 top:[(4,5,2,8),(4,7,2,8),(4,3,2,8),(4,1,2,8)]",
    ]
    field = synth_to_w.build_field(lines, [], rows, cols, cells, calib=1)
    assert field[4][0] == 2   # 4->5 East
    assert field[4][1] == 2   # 4->7 South
    assert field[4][2] == 2   # 4->3 West
    assert field[4][3] == 2   # 4->1 North


# t3: output is a valid .w that round-trips through the byte-exact codec.
def test_roundtrip_loadable_w():
    rows, cols, cells = 1, 4, 4
    field = synth_to_w.build_field(
        ["[FLOWSUM] edges_hot=1 counterflow_total=3 top:[(0,1,9,3)]"], [],
        rows, cols, cells, calib=2)
    with tempfile.NamedTemporaryFile(suffix=".w", delete=False) as f:
        path = f.name
    try:
        wformat.save_artifact(path, rows, cols, cells, field, bucket=333)
        r2, c2, n2, bucket, field2 = wformat.read_artifact(path)  # raises on checksum fail
        assert (r2, c2, n2, bucket) == (rows, cols, cells, 333)
        assert field2 == field
    finally:
        os.unlink(path)


# t4: empty input -> all-zero field == neutral == byte-identical-OFF equivalent.
def test_empty_input_is_zero_field():
    rows, cols, cells = 1, 4, 4
    field = synth_to_w.build_field([], [], rows, cols, cells, calib=5)
    assert field == [[0, 0, 0, 0] for _ in range(cells)]


# t5: calib is a linear scale on the written magnitudes.
def test_calib_monotonic_scale():
    rows, cols, cells = 1, 4, 4
    line = "[FLOWSUM] edges_hot=1 counterflow_total=3 top:[(0,1,9,3)]"
    f1 = synth_to_w.build_field([line], [], rows, cols, cells, calib=1)
    f10 = synth_to_w.build_field([line], [], rows, cols, cells, calib=10)
    assert f1[1][2] == 3 and f10[1][2] == 30


# t6: cumulative [FLOWSUM] snapshots must NOT be summed. The accumulator keeps
# one peak-saturation observation per edge, so two snapshots of the same edge do
# not double-count.
def test_accumulator_peak_not_sum():
    edges = synth_to_w.accumulate_flowsum([
        "[FLOWSUM] top:[(0,1,4,2)]",   # 50t snapshot
        "[FLOWSUM] top:[(0,1,9,3)]",   # 100t snapshot (cumulative, larger)
    ])
    assert len(edges) == 1
    e = edges[0]
    # peak observation is (9,3) in canonical orientation, not (13,5) summed.
    assert (e.ab, e.ba) == (9, 3)


# t7: an edge reported from both sides merges to one canonical edge.
def test_accumulator_canonical_merge():
    edges = synth_to_w.accumulate_flowsum([
        "[FLOWSUM] top:[(0,1,9,3)]",   # a=0,b=1: 0->1=9, 1->0=3
        "[FLOWSUM] top:[(1,0,3,9)]",   # same physical edge, reported from b side
    ])
    assert len(edges) == 1  # one canonical edge, not two


# t9: isotropic queue penalty broadcasts to all 4 direction slots of the cell.
def test_queue_penalty_isotropic():
    rows, cols, cells = 3, 3, 9
    field = synth_to_w.build_field([], [4], rows, cols, cells,
                                   queue_penalty=1, calib=3)
    assert field[4] == [3, 3, 3, 3]


# t10 (plan §4): a ONE-WAY penalty (one direction discouraged, the reverse left
# open) must NOT disconnect the graph — a bidirectional-capable fleet still
# traverses via the open reverse direction. This is exactly the lane pattern the
# guard must permit (else it would veto every useful field).
def test_connectivity_guard_passes_oneway():
    rows, cols, cells = 1, 4, 4          # corridor 0-1-2-3
    walls = [0, 0, 0, 0]
    field = [[0, 0, 0, 0] for _ in range(cells)]
    field[1][0] = 1000                    # ban 1->2 (East) only; 2->1 stays open
    assert synth_to_w.connectivity_ok(field, rows, cols, walls, ban_threshold=500)


# t11 (plan §4): banning BOTH directions across a corridor cut DE-FACTO severs
# it — the guard must flag it (this is what lane_field.h's hardcoded kAgainst=10
# cannot do for a soft additive field; the parametrized threshold can).
def test_connectivity_guard_flags_both_direction_ban():
    rows, cols, cells = 1, 4, 4
    walls = [0, 0, 0, 0]
    field = [[0, 0, 0, 0] for _ in range(cells)]
    field[1][0] = 1000                    # ban 1->2 (East)
    field[2][2] = 1000                    # ban 2->1 (West) -> edge (1,2) closed both ways
    assert not synth_to_w.connectivity_ok(field, rows, cols, walls, ban_threshold=500)


# t12: obstacles are excluded from the connectivity graph (a walled cell is not
# a disconnection).
def test_connectivity_ignores_walls():
    rows, cols, cells = 1, 4, 4
    walls = [0, 0, 1, 0]                  # cell 2 is an obstacle
    field = [[0, 0, 0, 0] for _ in range(cells)]
    # baseline already has {0,1} and {3} as two components (wall splits them);
    # a zero field must not make it WORSE than that baseline.
    assert synth_to_w.connectivity_ok(field, rows, cols, walls, ban_threshold=500)


def main():
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
    print("test_synth_to_w: all OK")


if __name__ == "__main__":
    main()
