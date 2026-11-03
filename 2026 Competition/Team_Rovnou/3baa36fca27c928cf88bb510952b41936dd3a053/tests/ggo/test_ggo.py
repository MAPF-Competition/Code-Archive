"""GGO-G1 unit tests (docs/GGO_G1_IMPL.md §5). Pure/deterministic only;
the subprocess/engage path is validated by the C++ round-trip smoke."""
import os
import sys
import tempfile
import json

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "scripts", "ggo"))
import wformat            # noqa: E402
import expand_field       # noqa: E402
import optimize           # noqa: E402
import evaluate           # noqa: E402


def test_golden_checksum():
    # 16-byte zero body -> non-standard-offset FNV (trap-detecting)
    assert wformat.fnv1a64(bytes(16)) == 0xa31e272015f12c43
    # standard offset would give the trap value -> guard against silent no-op
    assert wformat.fnv1a64(bytes(16)) != 0x88201fb960ff6465


def test_w_roundtrip_and_size():
    field = [[i, i + 1, i + 2, i + 3] for i in range(16)]
    with tempfile.NamedTemporaryFile(suffix=".w", delete=False) as f:
        path = f.name
    wformat.save_artifact(path, 4, 4, 16, field, bucket=400)
    assert os.path.getsize(path) == wformat.total_size(16) == 41 + 16 * 16
    r, c, ce, b, got = wformat.read_artifact(path)
    assert (r, c, ce, b) == (4, 4, 16, 400)
    assert got == field
    os.remove(path)


def test_w_rejects_corruption():
    field = [[1, 2, 3, 4]] * 4
    with tempfile.NamedTemporaryFile(suffix=".w", delete=False) as f:
        path = f.name
    wformat.save_artifact(path, 2, 2, 4, field)
    raw = bytearray(open(path, "rb").read())
    raw[40] ^= 0xFF  # flip a body byte -> checksum must fail
    open(path, "wb").write(raw)
    try:
        wformat.read_artifact(path)
        assert False, "corruption not detected"
    except ValueError:
        pass
    os.remove(path)


def test_expand_identity():
    # theta == 1.0 everywhere reproduces the template exactly
    rows, cols, cells = 8, 8, 64
    tf = [[i % 7 - 3, i % 5, -(i % 4), i % 3] for i in range(cells)]
    out = expand_field.expand(tf, rows, cols, [1.0] * 256)
    assert out == tf


def test_expand_clamps_multiplier():
    # theta huge -> clamped to MULT_HI=4.0
    rows, cols, cells = 8, 8, 64
    tf = [[10, 0, 0, 0]] * cells
    out = expand_field.expand(tf, rows, cols, [100.0] * 256)
    assert all(c[0] == 40 for c in out)  # 10 * clamp(100->4) = 40


def test_expand_dim_guard():
    try:
        expand_field.theta_to_grid([1.0] * 100)
        assert False
    except ValueError:
        pass


def test_split_theta():
    x = [1.0] * 256 + [0.10]
    field, lam_env = optimize.split_theta(x)
    assert len(field) == 256
    assert lam_env == 10  # 0.10 * 100
    x2 = [2.0] * 256 + [1.0]
    _, lam2 = optimize.split_theta(x2)
    assert lam2 == 100  # 1.0 * 100 = live+base identity


def test_delta_pct_handles_zero_baseline():
    assert optimize.delta_pct(0.0, 0.0) == 0.0
    assert optimize.delta_pct(10.0, 0.0) == 0.0
    assert abs(optimize.delta_pct(103.0, 100.0) - 3.0) < 1e-9


def test_problem_alias_resolution():
    cases = {
        "rand": "example_problems/random.domain/random-example_400.json",
        "random": "example_problems/random.domain/random-example_400.json",
        "fulfill": "example_problems/warehouse.domain/fulfill-example_2500.json",
        "warehouse": "example_problems/warehouse.domain/fulfill-example_2500.json",
        "bos": "example_problems/city.domain/bos-example_600.json",
        "city": "example_problems/city.domain/bos-example_600.json",
        "orz": "example_problems/game.domain/orz-example_1800.json",
        "game": "example_problems/game.domain/orz-example_1800.json",
    }
    for alias, expected in cases.items():
        assert evaluate.resolve_problem_path(alias) == expected
    assert evaluate.resolve_problem_path("custom/problem.json") == "custom/problem.json"


def test_prepare_seeded_problem_input_is_unique_and_keeps_relatives():
    with tempfile.TemporaryDirectory() as d:
        problem = os.path.join(d, "case.json")
        with open(problem, "w") as f:
            json.dump({
                "mapFile": "maps/m.map",
                "agentFile": "agents/a.agents",
                "taskFile": "tasks/t.tasks",
                "delayConfig": {"seed": 0, "pDelay": 0.01},
            }, f)
        first = evaluate.prepare_problem_input(problem, os.path.join(d, "a.json"), 7)
        second = evaluate.prepare_problem_input(problem, os.path.join(d, "b.json"), 8)
        assert first != second
        assert os.path.dirname(first) == d
        with open(first) as f:
            first_json = json.load(f)
        with open(second) as f:
            second_json = json.load(f)
        assert first_json["delayConfig"]["seed"] == 7
        assert second_json["delayConfig"]["seed"] == 8
        assert first_json["mapFile"] == "maps/m.map"
        with open(problem) as f:
            original_json = json.load(f)
        assert original_json["delayConfig"]["seed"] == 0


class _FakeES:
    def __init__(self): self.sigma = 0.3


def test_checkpoint_roundtrip():
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "ck.pkl")
        optimize.checkpoint(path, _FakeES(), 5, {"a": 1, "b": 2})
        st = optimize.load_checkpoint(path)
        assert st["gen"] == 5
        assert abs(st["es"].sigma - 0.3) < 1e-9


def run_all():
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"  ok: {fn.__name__}")
    print(f"GGO tests: {len(fns)}/{len(fns)} passed")


if __name__ == "__main__":
    run_all()
