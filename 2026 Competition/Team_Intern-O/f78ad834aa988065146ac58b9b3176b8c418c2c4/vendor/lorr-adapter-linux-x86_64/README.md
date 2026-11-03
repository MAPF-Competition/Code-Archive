# vendor/lorr-adapter-linux-x86_64/

Pre-built `liblorr_adapter.so` (x86_64-linux) for the LoRR evaluator.

## Why this is checked in

The leagueofrobotrunners.org evaluator's build container blocks all
outbound internet beyond the apt mirror:

- `sh.rustup.rs` (rustup install) — DNS blocked
- conda channels — DNS blocked
- PyPI — DNS blocked

`apt-get` reaches `jammy-updates`, which has `cargo 1.75`. But our
dependency tree (`clap_lex`, etc.) requires `cargo ≥ 1.85` /
`edition2024`. So we cannot build the cdylib inside the evaluator.

Solution: ship a pre-built x86_64-linux binary in this directory.
`CMakeLists.txt` prefers it over `target/release/` when building on
Linux x86_64. `compile.sh` skips the cargo build entirely when this
file is present on a Linux x86_64 host.

## Refresh after Rust source changes

After modifying anything under `crates/`, refresh this binary:

```
make -f Makefile.lorr vendor-cdylib
```

This runs a fresh `pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel`
container with internet, installs rustup + stable cargo, runs
`cargo build --release --workspace`, copies out the resulting
`liblorr_adapter.so`. Internet access is required (the eval doesn't
have it; your dev machine does).

## Verification

The shipped binary is an x86_64 ELF shared object built against
glibc 2.35 (Ubuntu 22.04 base layer of the pytorch image). Built from:

- Branch: `lorr-2026-submission`
- Commit at vendor time: see `liblorr_adapter.commit` (next to the .so)
- Built inside: `pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel` + `rustup` stable
- Workspace: kernel-core + kernel-cli + lorr-adapter

Symbols exported (consumed by `src/TaskScheduler.cpp` via
`crates/lorr-adapter/include/opoch_planner.h`):

- `opoch_planner_init_from_map`
- `opoch_planner_get_pipeline_for_robot`
- `opoch_planner_get_pipeline_pickup`
- `opoch_planner_get_e_count`
- `opoch_planner_free`
