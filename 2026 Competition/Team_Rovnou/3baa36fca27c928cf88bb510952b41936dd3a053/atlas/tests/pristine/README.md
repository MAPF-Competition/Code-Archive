# Pristine upstream protected headers (Start-Kit v3.1.0)

This directory vendors the **pristine** MAPF-Competition Start-Kit protected files
at tag `v3.1.0`, checked in so the `contract-pristine` gate can run offline.

## Why this exists (blocker B3)

`atlas/plans/A0_VERTICAL_SLICE.md` §3 B3: the local checkout's protected files are
*contaminated* with measurement dependencies that the evaluation service overwrites.
Specifically `inc/ActionModel.h` in this checkout carries

```
#include "../src/dp_fork/edge_usage.h"
...
    DPFork::EdgeUsage::reset(rows * cols);
```

The Atlas contract suite (`tests/contract/`) reaches the real simulator through
`tests/contract/oracle.h`, which compiles `../../../src/ActionModel.cpp`, which
`#include`s `inc/ActionModel.h`. So the ordinary `contract` build **transitively
includes `dp_fork`** — yet `atlas/tools/dependency_scan.sh` only scans `atlas/**`
and cannot see a contamination that lives in `inc/`. A normal local build is not
an independence proof.

`contract-pristine` fixes this by putting `tests/pristine/inc` **first** on the
include path, so the pristine `inc/ActionModel.h` (which has no `dp_fork` include)
shadows the contaminated one, and the differential suite builds without ever
referencing the legacy tree.

Shadowing alone is **not** enough to give the gate teeth. The gate keeps
`-I../inc` on the include path (the pristine framework headers such as `Grid.h`
live under `../inc`), and `../inc/../src` still holds the legacy tree. So a
shadow header that was *re*-contaminated with `#include "../src/dp_fork/..."`
would resolve that include through the `-I../inc` backdoor and compile clean —
include-path exclusion would silently pass. The teeth are therefore a
**header-provenance** check: the Makefile traces every header the pristine build
opens (`g++ -H`) and `verify_pristine.sh --scan-trace` fails the gate if the
trace names any legacy tree. A contaminated shadow header is caught even though
its include still resolves.

## What is vendored, and what is NOT

`MANIFEST.sha256` pins the authoritative SHA-256 of **nine** upstream v3.1.0 files
as a complete independence record. They split into two roles:

**Vendored here** (they differ from pristine in this checkout, so the gate needs
the upstream copy to shadow / to record the contamination):

- `inc/ActionModel.h`   — the only one on the oracle compile path; drops the
                          `dp_fork` include. This is the header the gate *needs*.
- `inc/Simulator.h`     — independence record only (not on the compile path).
- `inc/TaskManager.h`   — independence record only (API signature changed locally).
- `src/Simulator.cpp`         — independence record only.
- `src/TaskManager.cpp`       — independence record only.
- `src/CompetitionSystem.cpp` — independence record only.
- `src/driver.cpp`            — independence record only.

**NOT vendored** (already byte-identical to pristine in this checkout — the
contract build compiles the local repo copies directly, so a second copy would
only rot):

- `src/ActionModel.cpp`
- `src/Grid.cpp`

`verify_pristine.sh` still checks the local repo copies of those two against the
manifest, so drift in the compiled translation units also fails the gate.

## Regenerating / verifying

```
bash atlas/tools/verify_pristine.sh            # fetch-if-missing, then verify all
bash atlas/tools/verify_pristine.sh --refresh  # drop vendored copies and refetch
```

The script fetches each vendored file from
`https://raw.githubusercontent.com/MAPF-Competition/Start-Kit/v3.1.0/<path>`,
verifies its SHA-256 against `MANIFEST.sha256`, and refuses to install any file
whose digest does not match. It is idempotent: an already-vendored, matching file
needs no network. A missing file with no network, or any digest mismatch, fails
loudly (non-zero exit) — it never silently passes.

Do not hand-edit the vendored files. They are upstream artifacts; any local edit
is drift and will fail the gate.
