#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SCRIPT="$ROOT_DIR/scripts/make_iron_proxy.py"
BENCH="$ROOT_DIR/scripts/bench.sh"
MAKEFILE="$ROOT_DIR/Makefile"
IRON_DIR="$ROOT_DIR/example_problems/iron_harvest.domain"
SRC_JSON="$IRON_DIR/iron-example_10000.json"

fail() { echo "iron_proxy_guard_test: FAIL: $*" >&2; exit 1; }

test -f "$SCRIPT" || fail "missing scripts/make_iron_proxy.py"
python3 "$SCRIPT" --self-test >/dev/null

python3 - "$IRON_DIR" "$SRC_JSON" <<'PY'
import json
import pathlib
import sys

iron_dir = pathlib.Path(sys.argv[1])
src_json = pathlib.Path(sys.argv[2])

def read_agents(path):
    count = None
    cells = []
    for raw in path.read_text().splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if count is None:
            count = int(line)
        else:
            cells.append(int(line))
    assert count is not None, f"{path}: missing count"
    assert len(cells) == count, f"{path}: count={count} cells={len(cells)}"
    return cells

src = json.loads(src_json.read_text())
src_agents = read_agents(iron_dir / src["agentFile"])
for n in (3000, 4000, 6000):
    proxy_json = iron_dir / f"iron-proxy_{n}.json"
    assert proxy_json.exists(), f"missing {proxy_json}"
    proxy = json.loads(proxy_json.read_text())
    assert proxy["teamSize"] == n
    assert proxy["agentFile"] == f"agents/iron-proxy_{n}.agents"
    for key in ("mapFile", "taskFile", "numTasksReveal", "version",
                "agentCounter", "agentSize", "delayConfig"):
        assert proxy[key] == src[key], f"{n}: {key} drifted"
    proxy_agents_path = iron_dir / proxy["agentFile"]
    first_line = proxy_agents_path.read_text().splitlines()[0].strip()
    assert first_line == str(n), f"{n}: agents file must start with bare count"
    proxy_agents = read_agents(proxy_agents_path)
    assert proxy_agents == src_agents[:n], f"{n}: agents are not source prefix"
PY

for n in 3000 4000 6000; do
    grep -Eq "iron_proxy_${n}\\)" "$BENCH" \
        || fail "bench.sh must expose --problem iron_proxy_${n}"
    local_out="$(make -n "iron-proxy-${n}" 2>/dev/null)" \
        || fail "make iron-proxy-${n} must dry-run"
    grep -Eq -- "--problem iron_proxy_${n}" <<<"$local_out" \
        || fail "make iron-proxy-${n} must dispatch iron_proxy_${n}"
    remote_out="$(make -n "remote-iron-proxy-${n}" 2>/dev/null)" \
        || fail "make remote-iron-proxy-${n} must dry-run"
    grep -Eq -- "--problem iron_proxy_${n}" <<<"$remote_out" \
        || fail "make remote-iron-proxy-${n} must dispatch iron_proxy_${n}"
done

grep -Eq 'iron_proxy_3000|iron_proxy_4000|iron_proxy_6000' "$ROOT_DIR/tests/map_targets_guard_test.sh" \
    || fail "map_targets_guard_test.sh must lock iron proxy aliases"

echo "iron_proxy_guard_test: ok"
