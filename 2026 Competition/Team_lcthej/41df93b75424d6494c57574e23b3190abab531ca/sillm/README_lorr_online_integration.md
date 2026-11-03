# LoRR26 SILLM online integration

This directory keeps the LoRR26-compatible integration path separate from `reproduce_paper/`, which remains the paper-faithful upstream SILLM reproduction path.  The online path adapts the portable SILLM core to LoRR26 Combined Track semantics: FW/CR/CCR/W actions, multi-tick action counters, forced-delay STOPs, staged actions owned by the executor, and per-tick GO/STOP execution.

SILLM mode is disabled by default so a default build with no special environment variables remains baseline-parity with the start-kit default C++ scheduler, planner, and executor. Enable SILLM explicitly only for candidate experiments. Larger instances still dispatch to the start-kit default C++ scheduler, planner, and executor unless SILLM is explicitly enabled and forced beyond the configured safety caps.

```bash
export LORR_SILLM_ENABLE=1    # opt in to the experimental SILLM online path
export LORR_SILLM_DISABLE=1   # force baseline/default components even if enable is set
export LORR_SILLM_FORCE=1     # when enabled, run SILLM even beyond the online safety caps
```

Common configuration:

```bash
export LORR_SILLM_GUIDANCE_MODE=BD        # BD, SG, or DG
export LORR_SILLM_MODEL_MANIFEST=sillm_model_manifest.json
export LORR_SILLM_REQUIRE_MODEL=0         # 1 makes missing/bad models a clear runtime error
export LORR_SILLM_MODEL_PATH=sillm_policy.pt
export LORR_SILLM_MODEL_SHA256=<sha256>
export LORR_SILLM_HORIZON=1
export LORR_SILLM_OBS_RADIUS=4
export LORR_SILLM_MAX_ONLINE_AGENTS=256   # larger instances fall back to default components unless LORR_SILLM_FORCE=1
export LORR_SILLM_MAX_ONLINE_CELLS=100000
```

Model files and static-guidance files are resolved relative to the official `--fileStoragePath` / `LORR_LARGE_FILE_STORAGE_PATH` directory when paths are not absolute.  A manifest may contain:

```json
{
  "model_path": "sillm_policy.pt",
  "sha256": "...",
  "device": "cpu",
  "observation_mode": "lorr_v2",
  "guidance_mode": "BD",
  "static_weights_path": "sillm_static_weights.csv",
  "require_model": false
}
```

The C++ TorchScript backend is compiled only when CMake can find libtorch/TorchConfig.cmake. If no backend is compiled and model mode is optional, online SILLM falls back to guidance-derived logits instead of fake learned logits. If `LORR_SILLM_REQUIRE_MODEL=1`, missing files, checksum mismatches, or an unavailable C++ backend fail clearly. The online path does not use the Python planner/scheduler/executor bridge.

Local validation uses the existing benchmark harness; do not commit generated output:

```bash
cd apps/lifelong-solver
./compile.sh
cd ../..
benchmarks/leaderboard-local/commands/run_stage.sh \
  apps/lifelong-solver/build/lifelong \
  stage0_smoke_300 \
  /tmp/lorr26_sillm_stage0 \
  benchmarks/leaderboard-local
```
