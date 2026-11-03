# FOUR-POINT (b) + (c) -- OWNER ACTION REQUIRED (protected paths)

`scripts/verify_knobs.py` and `scripts/bench.sh` are listed in
`harness/configs/protected_paths.yaml`. I may not edit them. Everything below is the exact patch
text for you to apply; I have applied points (a) and (d) on my side (single code gate + banner
token, and the unset/on/off/garbage test in `atlas/tools/knob_unset_on_off.sh`).

## The scope is larger than I reported

I told you two knobs were unwired. An audit against `atlas/runtime/knobs.h` found EIGHT live
atlas gates missing from one or both registries. Missing (c) is, by AGENTS.md, *always* an error
(the 2026-06-11 silent-inert incident).

## TRUE SCOPE: the brief undercounts. 8 live atlas gates are unwired, not 2.

I audited every `LORR_ATLAS_*` in `atlas/runtime/knobs.h` (the `k*GateEnv` constants) against
`scripts/bench.sh` (`-e` list) and `scripts/verify_knobs.py` (both registries):

| knob | live gate (knobs.h) | bench.sh -e | verify_knobs.py |
|---|---|---|---|
| LORR_ATLAS_CAND_CAP | YES | YES | YES (VALUE_KNOB_MAP) |
| LORR_ATLAS_REPAIR | YES | YES | YES (VALUE_KNOB_MAP) |
| LORR_ATLAS_REROUTE | YES | YES | YES (VALUE_KNOB_MAP) |
| LORR_ATLAS_HORIZON | YES | YES | YES (VALUE_KNOB_MAP) |
| LORR_ATLAS_STALL_RELEASE | YES | YES | YES (VALUE_KNOB_MAP) |
| LORR_ATLAS_TAX | (probe) | YES | YES (KNOB_MAP, "dev-only") |
| LORR_ATLAS_TAX_EVERY | (probe) | YES | YES (VALUE_KNOB_MAP) |
| LORR_ATLAS_AGENT_SIZE | - | YES | MISSING |
| LORR_ATLAS_TRACE / _TRACE_SAMPLE | - | YES | MISSING (banner-reported, not knobs) |
| **LORR_ATLAS_LANES** | **YES** | **MISSING** | **MISSING** |
| **LORR_ATLAS_FLOW** | **YES** | **MISSING** | **MISSING** |
| **LORR_ATLAS_ORDER** | **YES** | **MISSING** | **MISSING** |
| **LORR_ATLAS_GUIDE_ALL** | **YES** | **MISSING** | **MISSING** |
| **LORR_ATLAS_PRICE** | **YES** | **MISSING** | **MISSING** |
| **LORR_ATLAS_PRICE_PERIOD** | **YES** | **MISSING** | **MISSING** |
| **LORR_ATLAS_TURN_COST** | **YES** | **MISSING** | **MISSING** |
| **LORR_ATLAS_CHEAP_PRICE** | **YES** | **MISSING** | **MISSING** |

So: **7 atlas knobs ARE registered; 8 live gates are missing from BOTH files** (LORR_ATLAS_PIBT
is a stale comment in `atlas/integration/controller_runtime.h:99`, not a gate).

### The worst one is not LANES or FLOW — it is LORR_ATLAS_ORDER.
`framework_bridge_entry.cpp:675` resolves it **default ON**, and it is the G1 deep-prefix policy
whose split half is *known-destructive* (fulfill 1212 -> 27). It has no `-e` passthrough. A Docker
A/B arm that sets `LORR_ATLAS_ORDER=off` gets the var **stripped at the container boundary** and
silently runs the default-ON arm — the two arms are byte-identical config and the A/B measures
noise. This is exactly the 2026-06-11 incident class this tooling exists to prevent, and it is
worse here because `--local` runs inherit the env directly, so it *works locally and dies on
remote* (the "local -0.9%, remote -68.3%" divergence pattern). I did not put these in the patch
because ORDER/GUIDE_ALL/CHEAP_PRICE are on/off (`resolve_onoff_knob`) and PRICE/PRICE_PERIOD/
TURN_COST are ints — their registry kinds need an owner decision. But the `-e` lines are pure
upside and I recommend adding them in the same hunk:

        -e LORR_ATLAS_ORDER \
        -e LORR_ATLAS_GUIDE_ALL \
        -e LORR_ATLAS_PRICE \
        -e LORR_ATLAS_PRICE_PERIOD \
        -e LORR_ATLAS_TURN_COST \
        -e LORR_ATLAS_CHEAP_PRICE \

## The registry is NOT called KNOB_MAP for these knobs — and using KNOB_MAP would be INERT.

`scripts/verify_knobs.py` has **two** tables. `KNOB_MAP` (line 22) is for **on/off** gates;
`VALUE_KNOB_MAP` (line 301) is for **value** knobs. LANES and FLOW print `atlas_lanes=<int>` /
`atlas_flow=<int>`, not `on`/`off`, so they belong in **VALUE_KNOB_MAP**.

This is load-bearing, not stylistic. `parse_banner()` (line 515) builds its dict with
`if v in ("on", "off")`, and `verify()` (line 526) only checks `k in banner`. A `KNOB_MAP` entry
for `atlas_lanes` would therefore **never fire on any log** — the token is `2`, not `on`, so it is
dropped from the banner dict and the comparison is skipped forever. It would look wired and verify
nothing. (`"count"` semantics does not save you: that is for knobs whose ENV is numeric but whose
BANNER is `on`/`off`, e.g. `narrow`, `percell_cap`.)

## Why "nonnegative-int" and not "map-nonnegative-int"

The five existing atlas entries all use `map-` kinds because the banner prints a per-map resolved
value, and `expected_values()` (line 447) deliberately excludes `map-` kinds from the unset-arm
expectation. LANES/FLOW are **not** per-map: `framework_bridge_entry.cpp:564` and `:570` resolve
them against global literals (`2` and `0`), and the code comment is explicit — "NOT as a per-map
pin ... the lane system GATES ITSELF ... what is map-conditional here is the CONSTRUCTION, not the
setting." So the unset arm has a knowable expectation and should be checked. `"nonnegative-int"`
(the kind used by `LORR_ATLAS_TAX_EVERY` and the `LORR_ROVNOU_*` value knobs) gives that.

I confirmed `normalize_value(kind="nonnegative-int", ...)` reproduces
`atlas::resolve_int_knob(raw, fallback, minimum=0)` **exactly**: unset -> default, garbage -> default,
negative -> default, else the integer. Executed against the live module:

    expected_values("")                      -> atlas_lanes=0, atlas_flow=0
    LORR_ATLAS_LANES=6                       -> "6"
    LORR_ATLAS_LANES=banana / =-1            -> "0"   (both fall back, as knobs.h does)

## ORDERING CONSTRAINT (the one thing that can bite the owner)

The `atlas_lanes` default of `"0"` is a **hard gate on the pending default flip**. I ran the real
`verify()` against synthetic logs:

    legacy [Knobs] log, atlas unset          -> rc=0   (no regression; token absent -> skipped)
    [ATLAS:CONFIG] atlas_lanes=2, env unset  -> rc=1   KNOB-VERIFY FAIL: atlas_lanes expected 0, log says 2
    [ATLAS:CONFIG] atlas_lanes=0, env unset  -> rc=0
    [ATLAS:CONFIG] atlas_lanes=6, LANES=6    -> rc=0

So **while `framework_bridge_entry.cpp:565` still says `resolve_int_knob(..., 2, 0)`, every unset
atlas arm fails knob-verify.** The registry entry and the `2 -> 0` default flip must land in the
same commit. That is the intended forcing function (it makes the pending fix un-forgettable), but
the owner must not land the registry entry alone. Note `scripts/ab_bench.sh:136` and `:216` are the
live callers of the 2-positional `verify()` form that runs this check — bench.sh itself only calls
`--expect` and `--build-stamp`, so bench.sh alone will not trip it.

## lane_cells / lane_ok are NOT knobs — assert them with --expect

`lane_cells=<n>/<m>` and `lane_ok=<0|1>` (banner emitted at `framework_bridge_entry.cpp:707`) have
no env var and no on/off form. They belong in neither table. They are MECHANISM-BUILT evidence and
the correct channel is the `--expect` contract, which `parse_banner_tokens()` already reads from
`[ATLAS:CONFIG]` (verified: `lane_cells` parses as `"812/33201"`). Any arm claiming a lane effect
must assert it:

    ./scripts/bench.sh --problem fulfill --expect 'atlas_lanes=6,lane_ok=1'

`atlas_lanes=6` with `lane_cells=0/...` means the builder produced **no lane at all** — the setting
reached the binary but the mechanism did not build, so the arm is byte-identical to OFF and any
measured effect is noise. That is precisely the distinction `atlas/tools/knob_unset_on_off.sh:104`
already checks, and `--expect` is how it gets enforced in a scored run.

## Side effects the owner should know about

- **No test file needs updating.** No `tests/*.sh` greps for atlas registry entries (unlike the
  dp_fork/rovnou knobs, which `tests/runtime_tuning_guard_test.sh` pins line-by-line). The added
  self-test asserts are covered by `tests/benchmark_tooling_guard_test.sh:332`
  (`verify_knobs.py --self-test`).
- **`atlas/tools/knob_unset_on_off.sh:94`** asserts `unset -> the code default (2)`. It is NOT a
  protected path, but it must flip to `0` in the same commit as the default fix or it will fail.
- **Harness four-point lint is unaffected.** `harness/lorrh/knobs.py:183` imports only `KNOB_MAP`,
  and `discover_gates` (line 289) treats a knob as a gate only when its semantics are
  `opt-in|opt-out|map`. Int knobs in `VALUE_KNOB_MAP` are correctly not linted as gates.
- **`registry_gaps` (`harness/lorrh/knobs.py:376`) uses `known = KNOB_MAP ∪ bench.sh -e`.** Adding
  the two `-e` lines makes them "known", so they will surface as `unregistered` in
  `harness/configs/knob_registry.yaml` — which today declares **zero** `LORR_ATLAS_*` knobs, so
  every existing atlas knob is already in that bucket. Pre-existing gap, not a new one, but the
  clean fix is to declare the atlas knobs in `knob_registry.yaml` too.

## Files (absolute paths)

- /Users/ekusiadadus/dev/LORR26_ekusiadadus/scripts/verify_knobs.py  (PROTECTED — not edited)
- /Users/ekusiadadus/dev/LORR26_ekusiadadus/scripts/bench.sh          (PROTECTED — not edited)
- /Users/ekusiadadus/dev/LORR26_ekusiadadus/atlas/runtime/knobs.h:112,115  (gate env constants)
- /Users/ekusiadadus/dev/LORR26_ekusiadadus/atlas/integration/framework_bridge_entry.cpp:564-572
  (the `2` on line 565 is the pending-fix default), :707 (banner format string)
- /Users/ekusiadadus/dev/LORR26_ekusiadadus/atlas/tools/knob_unset_on_off.sh:94 (asserts default 2)
- /Users/ekusiadadus/dev/LORR26_ekusiadadus/scripts/ab_bench.sh:136,216 (live callers of verify())

Nothing was edited. Both patches were dry-run against the live `verify_knobs.py` module by
monkey-patching the tables in a scratch process, not by modifying the file.

## Patch 1 -- scripts/verify_knobs.py

```diff
--- a/scripts/verify_knobs.py
+++ b/scripts/verify_knobs.py
@@ -348,4 +348,24 @@ VALUE_KNOB_MAP = {
     "LORR_ATLAS_HORIZON": ("atlas_horizon", "-1", "map-nonnegative-int"),
     "LORR_ATLAS_STALL_RELEASE": (
         "atlas_stall_release", "-1", "map-nonnegative-int"),
+    # --- atlas N5b/N6 PIBT-ranking value knobs (integer, 0 disables) ---------
+    # Both resolve through atlas/runtime/knobs.h resolve_int_knob(raw, default,
+    # minimum=0): unset/garbage/negative all fall back to the code default, which
+    # is exactly what normalize_value()'s "nonnegative-int" reproduces. They are
+    # deliberately NOT "map-" kinds: unlike atlas_cand_cap/atlas_horizon the
+    # SETTING is global -- the lane builder GATES ITSELF off the map (it lanes
+    # only one-wide runs and drops any lane it cannot prove strongly connected),
+    # so what is map-conditional is the CONSTRUCTION, not the setting. The unset
+    # arm therefore HAS a knowable expectation and is verified like any other
+    # code default, instead of being skipped.
+    #
+    # N5b one-way corridor bias. Ships default-OFF (0). Land this entry WITH the
+    # resolve_int_knob default flip (2 -> 0) in framework_bridge_entry.cpp: while
+    # the binary still defaults to 2, every unset atlas arm fails knob-verify
+    # here ("atlas_lanes expected 0, log says 2"). That is the forcing function,
+    # not a bug -- but it means the two changes cannot land apart.
+    "LORR_ATLAS_LANES": ("atlas_lanes", "0", "nonnegative-int"),
+    # N6 focal congestion price on the PIBT tie-break. Ships default-OFF (0):
+    # the mechanism is safe by construction (it reorders EQUALS only) but it
+    # measured NULL, and this repo does not ship an unmeasured default.
+    "LORR_ATLAS_FLOW": ("atlas_flow", "0", "nonnegative-int"),
 }
 
 
@@ -675,6 +695,26 @@ def self_test():
     assert expected_values("LORR_ROVNOU_FLOW_BATCH=128")[
         "rovnou_flow_batch"] == "128"
     assert expected_values("LORR_ATLAS_TAX_EVERY=10")["atlas_tax_every"] == "10"
+    # atlas N5b/N6 integer knobs: 0 disables; garbage/negative -> code default.
+    assert expected_values("")["atlas_lanes"] == "0"
+    assert expected_values("")["atlas_flow"] == "0"
+    assert expected_values("LORR_ATLAS_LANES=6")["atlas_lanes"] == "6"
+    assert expected_values("LORR_ATLAS_LANES=0")["atlas_lanes"] == "0"
+    assert expected_values("LORR_ATLAS_LANES=banana")["atlas_lanes"] == "0"
+    assert expected_values("LORR_ATLAS_LANES=-1")["atlas_lanes"] == "0"
+    assert expected_values("LORR_ATLAS_FLOW=4")["atlas_flow"] == "4"
+    assert expected_values("LORR_ATLAS_FLOW=0")["atlas_flow"] == "0"
+    assert expected_values("LORR_ATLAS_FLOW=-3")["atlas_flow"] == "0"
+    # The knob SETTING and the MECHANISM are different claims. lane_cells and
+    # lane_ok have NO env var, so they are not knobs and cannot live in either
+    # table; they are asserted with --expect, which reads these [ATLAS:CONFIG]
+    # tokens directly. atlas_lanes=6 at lane_cells=0 means the builder produced
+    # no lane at all, so any lane effect claimed on that map is null.
+    at = parse_banner_tokens(
+        "[ATLAS:CONFIG] controller=atlas atlas_lanes=6 "
+        "lane_cells=812/33201 lane_ok=1 atlas_flow=0")
+    assert at["atlas_lanes"] == "6" and at["atlas_flow"] == "0"
+    assert at["lane_cells"] == "812/33201" and at["lane_ok"] == "1"
+    assert parse_expectations("atlas_lanes=6,lane_ok=1") == {
+        "atlas_lanes": "6", "lane_ok": "1"}
 
     exp = expected_states("LORR_FROZEN_SCHED=on LORR_PLANNER_DELAY=on")
     assert exp["frozen_sched"] and exp["planner_delay"]
```

## Patch 2 -- scripts/bench.sh

```diff
--- a/scripts/bench.sh
+++ b/scripts/bench.sh
@@ -606,6 +606,8 @@
         -e LORR_ATLAS_REROUTE \
         -e LORR_ATLAS_HORIZON \
         -e LORR_ATLAS_STALL_RELEASE \
+        -e LORR_ATLAS_LANES \
+        -e LORR_ATLAS_FLOW \
         -e LORR_ATLAS_TRACE \
         -e LORR_ATLAS_TRACE_SAMPLE \
         -e LORR_ROVNOU_DEADLINE \

If the diff is fragile, the equivalent instruction is:

  FILE:   /Users/ekusiadadus/dev/LORR26_ekusiadadus/scripts/bench.sh
  ANCHOR: line 608, exactly `        -e LORR_ATLAS_STALL_RELEASE \`
          (8 spaces indent, trailing ` \`; it is the last line of the atlas
           block before `        -e LORR_ATLAS_TRACE \`)
  ADD IMMEDIATELY AFTER IT, byte-for-byte:

        -e LORR_ATLAS_LANES \
        -e LORR_ATLAS_FLOW \
```

## Ordering note

`LORR_ATLAS_LANES` now defaults to a MAP-CLASS PIN, not to a fixed integer: unset resolves to 2
on a proved alternating aisle map (warehouse) and to 0 everywhere else. So its `verify_knobs.py`
entry must NOT assert a single unset value across maps -- it is `map-nonnegative-int` in kind,
like `atlas_cand_cap` and `atlas_horizon`, not a global constant. The audit's draft entry assumed
a global default of 0 and predates that change; the kind field needs to be `map-nonnegative-int`.
`LORR_ATLAS_FLOW` IS a global default of 0 and the draft is correct for it as written.
