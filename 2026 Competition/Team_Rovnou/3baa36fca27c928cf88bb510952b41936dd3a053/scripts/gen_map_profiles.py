#!/usr/bin/env python3
"""Generate rovnou/static/map_profiles.gen.h from rovnou/maps.yaml.

The runtime reads only the generated C++ header (stdlib-only, eval-safe -- no
YAML parser, no file IO at eval). This codegen turns the human-editable YAML into
that dependency-free table.

Usage:
    python3 scripts/gen_map_profiles.py            # regenerate the header
    python3 scripts/gen_map_profiles.py --check    # CI: fail if header is stale
    python3 scripts/gen_map_profiles.py --self-test # smoke test the generator
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
YAML_PATH = os.path.join(ROOT, "rovnou", "maps.yaml")
GEN_PATH = os.path.join(ROOT, "rovnou", "static", "map_profiles.gen.h")


def _bool(v):
    return "true" if v else "false"


def render(cfg):
    maps = cfg.get("maps") or []
    dispatch = bool((cfg.get("default") or {}).get("dispatch", True))
    rows = []
    for m in maps:
        rows.append(
            "    {%d, %d, %s, %s, %s, %d, %d, \"%s\"},"
            % (
                int(m["rows"]),
                int(m["cols"]),
                _bool(m.get("run", False)),
                _bool(m.get("flow", False)),
                _bool(m.get("lanes", False)),
                int(m.get("flow_lambda", 4)),
                int(m.get("lanes_penalty", 10)),
                str(m.get("name", "")),
            )
        )
    body = "\n".join(rows)
    return (
        "// GENERATED from rovnou/maps.yaml by scripts/gen_map_profiles.py.\n"
        "// DO NOT EDIT -- edit maps.yaml and rerun the generator.\n"
        "#pragma once\n"
        "#include <cstddef>\n\n"
        "namespace rovnou {\n\n"
        "struct MapProfileEntry {\n"
        "    int rows;\n"
        "    int cols;\n"
        "    bool run;\n"
        "    bool flow;\n"
        "    bool lanes;\n"
        "    int flow_lambda;\n"
        "    int lanes_penalty;\n"
        "    const char* name;\n"
        "};\n\n"
        "inline constexpr MapProfileEntry kMapProfiles[] = {\n"
        + (body + "\n" if body else "")
        + "};\n"
        "inline constexpr std::size_t kMapProfileCount =\n"
        "    sizeof(kMapProfiles) / sizeof(kMapProfiles[0]);\n"
        "inline constexpr bool kDefaultDispatch = " + _bool(dispatch) + ";\n\n"
        "}  // namespace rovnou\n"
    )


def load_yaml():
    import yaml  # PyYAML (dev-time only)

    with open(YAML_PATH) as f:
        return yaml.safe_load(f)


def self_test():
    cfg = {
        "default": {"dispatch": True},
        "maps": [
            {"name": "x", "rows": 64, "cols": 64, "run": False, "flow": True,
             "flow_lambda": 4, "lanes": False},
        ],
    }
    out = render(cfg)
    assert "{64, 64, false, true, false, 4, 10, \"x\"}" in out, out
    assert "kDefaultDispatch = true" in out
    assert "kMapProfileCount" in out
    print("gen_map_profiles self-test OK")


def main(argv):
    if "--self-test" in argv:
        self_test()
        return 0
    out = render(load_yaml())
    if "--check" in argv:
        try:
            with open(GEN_PATH) as f:
                current = f.read()
        except FileNotFoundError:
            current = None
        if current != out:
            sys.stderr.write(
                "map_profiles.gen.h is STALE -- run: python3 scripts/gen_map_profiles.py\n"
            )
            return 1
        print("map_profiles.gen.h up to date")
        return 0
    with open(GEN_PATH, "w") as f:
        f.write(out)
    print("wrote " + GEN_PATH)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
