#!/usr/bin/env python3
import importlib.util
import pathlib
import sys


ROOT = pathlib.Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("route_decomp", ROOT / "scripts" / "route_decomp.py")
route_decomp = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = route_decomp
SPEC.loader.exec_module(route_decomp)


def test_three_way_decomposition():
    row = route_decomp.RouteRow(oracle=10, guide=15, realized=21, rot_ticks=3)
    parts = route_decomp.decompose(row)
    assert abs(parts.field_induced - 0.5) < 1e-9
    assert abs(parts.interaction_induced - 0.4) < 1e-9
    assert abs(parts.rot_overhead - 0.3) < 1e-9


def test_zero_oracle_is_safe():
    row = route_decomp.RouteRow(oracle=0, guide=0, realized=0, rot_ticks=0)
    parts = route_decomp.decompose(row)
    assert parts.field_induced == 0.0
    assert parts.interaction_induced == 0.0
    assert parts.rot_overhead == 0.0


def main():
    test_three_way_decomposition()
    test_zero_oracle_is_safe()


if __name__ == "__main__":
    main()
