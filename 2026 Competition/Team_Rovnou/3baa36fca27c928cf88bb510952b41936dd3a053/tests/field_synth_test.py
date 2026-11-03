#!/usr/bin/env python3
import importlib.util
import pathlib
import sys


ROOT = pathlib.Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("field_synth", ROOT / "scripts" / "field_synth.py")
field_synth = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = field_synth
SPEC.loader.exec_module(field_synth)


def test_counterflow_penalizes_minority_direction():
    edges = [field_synth.EdgeFlow(a=0, b=1, ab=9, ba=3)]
    penalties = field_synth.synthesize_penalties(edges, [], counterflow_scale=2)
    assert penalties[(1, 0)] == 6
    assert (0, 1) not in penalties


def test_queue_hot_cell_is_isotropic():
    penalties = field_synth.synthesize_penalties([], [7], queue_penalty=4)
    assert penalties[("cell", 7)] == 4


def test_same_direction_flow_is_ignored():
    edges = [field_synth.EdgeFlow(a=0, b=1, ab=5, ba=0)]
    assert field_synth.synthesize_penalties(edges, []) == {}


def test_clamps_penalties():
    edges = [field_synth.EdgeFlow(a=0, b=1, ab=100, ba=1)]
    penalties = field_synth.synthesize_penalties(edges, [], counterflow_scale=100, max_penalty=9)
    assert penalties[(1, 0)] == 9


def main():
    test_counterflow_penalizes_minority_direction()
    test_queue_hot_cell_is_isotropic()
    test_same_direction_flow_is_ignored()
    test_clamps_penalties()


if __name__ == "__main__":
    main()
