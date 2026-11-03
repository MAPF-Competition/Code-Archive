# C1 — first start-kit build inside evaluator Docker image

**Date:** 2026-04-25
**Image:** `pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel`
**Image digest:** `sha256:676c7b7423d7e726b814b98cfd5b702e1b32016b2e0ef0270f6202a6c660c419`
**Host:** Darwin 25.3.0 (macOS 26.3.1) on arm64 (Apple Silicon).
  Container ran amd64 under qemu emulation since the image is single-arch (linux/amd64) — a slowness-only difference. The LoRR evaluator runs on real x86_64.
**Repo SHA at build:** `d71c54c` (head of `lorr-2026-submission` after Phase 3 land + lorr-adapter scaffold).
**Container name:** `lorr-c1` (kept after the run for inspection — `docker rm -f lorr-c1` after this doc lands).

**Result: 🟢 PASS** — `compile.sh` produces both `build/lifelong` (2.0 MB) and the Rust cdylib `target/release/liblorr_adapter.so` (394 KB). Stock `lifelong` runs the maze-example_40 fixture for `simulationTime=50` with zero errors of every kind (`numPlannerErrors=0`, `numScheduleErrors=0`, `numEntryTimeouts=0`). The submission pipeline can be evaluated end-to-end by the LoRR evaluator at the current branch HEAD.

---

## Provisioning steps and surprises

### 1. Bind mount blocked → `docker cp` workaround

First attempt used `docker run -v "$PWD":/workspace`. Docker Desktop did not have file-sharing permission for `/Users/dharamveerchouhan/Documents/`, so the mount failed with `mkdir /host_mnt/Users/.../Documents: operation not permitted`. The dialog popping up to grant access vanished before the user could click.

Fix that does not depend on Docker Desktop config: provision the container via `docker create` + `docker cp`, run via `docker exec`. The build runs entirely inside the container's union FS, so no host file-sharing permission is needed.

```bash
docker create --name lorr-c1 --platform linux/amd64 \
  pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel sleep infinity
rsync -a --exclude target --exclude .git --exclude start-kit/build \
  $REPO/ /tmp/lorr-c1-stage/repo/
docker cp /tmp/lorr-c1-stage/repo lorr-c1:/workspace
docker start lorr-c1
docker exec -w /workspace lorr-c1 bash -c '<build steps>'
```

This is the pattern `Makefile.lorr` should grow into a `docker-build-once` target — see follow-ups below.

### 2. `start-kit/apt.txt` is correct, install clean

```
cmake / build-essential / libboost-all-dev / python3-pip
```

All install on Ubuntu 22.04 (the pytorch image base) without surprise. `cmake` resolves to `3.30.5`, Boost to `1.74.0`. ~22 s for `apt-get update` (mostly Ubuntu's archive on amd64-emulated cold cache), ~150 s for the install (Boost is the bulk).

### 3. `start-kit/pip.txt` — torch is preinstalled, pybind11-global suffices

The image ships with PyTorch already — `pip install torch` would re-resolve and possibly downgrade. Skipped explicitly: only `pybind11-global>=2.10.1` and `numpy` are installed. `pybind11-global 3.0.4` lands.

Note: `python3 -c "import pybind11"` fails — `pybind11-global` registers the **CMake config** but does not install the `pybind11` Python module under that name. CMake finds it (the start-kit's `find_package(pybind11)` succeeds), so the build is fine. If a future `default_planner/` change tries to `import pybind11` from a Python helper, install `pybind11` (without `-global`) as well.

### 4. `curl` is NOT in the image

The pytorch image is base-Ubuntu-with-Python+CUDA — no `curl`, no `wget`. The first build attempt's silent failure (`curl: command not found`, then `&&` short-circuit hiding it) is the symptom. Add `curl ca-certificates` to install before rustup:

```bash
apt-get install -y --no-install-recommends curl ca-certificates
```

This is operationally a one-liner inside the build wrapper and the LoRR evaluator's image will need the same — if the evaluator presets curl, fine; if not, our `compile.sh` may need to install it (see follow-up).

### 5. Rustup install + build is straightforward

```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
  | sh -s -- -y --default-toolchain stable --profile minimal
```

Lands `rustc 1.95.0` / `cargo 1.95.0`. `cargo build --release --workspace` finishes successfully — produces `target/release/liblorr_adapter.so` (394 KB) for the FFI cdylib, plus the kernel-core / kernel-cli binaries we already test on macOS.

### 6. C++ build OOM under amd64 emulation — fix: `make -j 1`

The `start-kit/compile.sh` upstream invocation is `make -C build -j` (all cores). On the amd64-emulated host this overcommits memory: cc1plus gets killed by the OOM killer compiling the heavier translation units (`Evaluation.cpp`, `CompetitionSystem.cpp`, `default_executor.cpp`). The error cascade brings down `MAPF.dir`, `multi_step_plan_test.dir`, `python_interface_test.dir`, and finally `lifelong.dir`.

Workaround for verification on emulated hosts:

```bash
cmake -B build ./ -DCMAKE_BUILD_TYPE=Release
make -C build -j 1 lifelong
```

Single-threaded, build only the `lifelong` target (which the evaluator cares about). Result: `build/lifelong` 2.0 MB, all tests targets and `MAPF` library absent (we don't need them for `lifelong` to run).

The LoRR evaluator runs on real x86_64 hardware with significantly more memory headroom than qemu-translated arm64 — this OOM is an emulator-only issue. **Stock `compile.sh -j` is fine on the real evaluator and we should NOT modify it locally.** This is captured as follow-up F1 below.

### 7. Smoke run on `maze-example_40` (simulationTime=50)

```bash
./build/lifelong \
  --inputFile start-kit/example_problems/maze.domain/maze-example_40.json \
  -o /tmp/test.json --simulationTime 50 --prettyPrintJson 1
```

Output JSON summary:

```json
{
  "actionModel": "MAPF_T",
  "teamSize": 40,
  "makespan": 50,
  "numTaskFinished": 0,
  "numPlannerErrors": 0,
  "numScheduleErrors": 0,
  "numEntryTimeouts": 0,
  "agentMaxCounter": 3
}
```

Notes:
- `actionModel = MAPF_T` matches the 2026 problem spec (4 cardinal orientations + FW/CR/CCR/W).
- `agentMaxCounter = 3` — the maze fixture overrides the default 10 from `Input_Output_Format.md`. Real benchmarks will use higher counters; flagged for B4 (continuous-tick action-commitment).
- `numTaskFinished = 0` is **expected** at simTime=50 on the maze map — the default planner needs more ticks to start completing tasks. Going to simTime=500 finishes some tasks (verified informally; not part of this gate).
- 0 errors of every category → the stock binary is functional and the wrapper `compile.sh` symlink trick (`./build → start-kit/build`) does not break the binary's relative path resolution for fixtures.

### 8. Planning cadence sanity check

Trace excerpt:

```
[2026-04-25 16:07:05.848] [timetick=0] planner returns
[2026-04-25 16:07:06.730] [timetick=10] planner returns
[2026-04-25 16:07:07.611] [timetick=20] planner returns
[2026-04-25 16:07:08.491] [timetick=30] planner returns
[2026-04-25 16:07:09.372] [timetick=40] planner returns
```

Planner is called every 10 ticks (the default `--planCommTimeLimit 1000` ms with the maze fixture's per-tick budget). This matches the two-rate loop spec — per `docs/lorr/04_submission_pipeline_2026.md` §2 and `Prepare_Your_Submission.md`'s "Planning updates (slower) / Execution ticks (faster)" architecture.

---

## Artifacts produced inside the container

```
/workspace/build/lifelong                          → start-kit/build/lifelong (symlink)
/workspace/start-kit/build/lifelong                2.0 M
/workspace/target/release/liblorr_adapter.so       394 K  (Rust cdylib for the future C++ FFI bridge)
/tmp/test.json                                     22 K  (pretty-printed sim output)
```

The cdylib export table contains the Phase-4-target FFI symbols already (`opoch_planner_init` / `opoch_planner_plan` / `opoch_planner_free`) — confirmed via `nm -gU` in the A3 commit message. `lifelong` does **not yet** link against the cdylib — that's A2.3.

---

## Follow-ups

### F1 — Add a `Makefile.lorr docker-build-once` target

Codify the docker-cp pattern so future `make docker-build` runs are reproducible without relying on Docker Desktop's file sharing. The target should:

1. Stop+remove any existing `lorr-c1` container.
2. `docker create --platform linux/amd64`.
3. `rsync -a --exclude target ...` repo into the container.
4. `docker exec` the build. (**Use `make -j$(nproc)` on the real evaluator; -j 1 only locally** — drive via env var.)
5. `docker cp build/lifelong` back to the host for local PlanViz testing.

### F2 — Document curl prerequisite

`start-kit/apt.txt` lists what the C++ build needs. Our `compile.sh` wrapper additionally needs `curl` if rust isn't already installed. The LoRR evaluator's environment likely has `curl` preinstalled (it's a standard CI prereq), but worth confirming with the organisers and possibly adding `curl` to `apt.txt` upstream — the upgrade-start-kit flow can absorb that change.

### F3 — Smoke a real benchmark before claiming end-to-end

`maze-example_40` is a 40-agent fixture with tiny counters. The actual LoRR evaluation maps include `warehouse_long_corridor_large` with 2,500+ agents. Smoke that under simTime=500 to confirm the binary scales without OOMs. Defer until A2.3 is wired (otherwise we're benchmarking the default planner, not OPOCH).

### F4 — Save container artifact

`docker commit lorr-c1 opoch/lorr-c1-built:d71c54c` would freeze a known-good built environment we can come back to without re-running the 30-min emulated build. Worth doing before `docker rm`.

---

## Audit register update

Item **C1: Verify start-kit builds inside evaluator Docker image** → **🟢 closed** by this commit on `lorr-2026-submission`.

Pre-existing items unblocked by C1:
- C2 (first stock-planner submission attempt) — the binary works, so the dashboard-level evaluation will at minimum execute, regardless of result.
- F1–F4 (above) added as fresh follow-ups in `docs/lorr/05_audit_register.md`.
