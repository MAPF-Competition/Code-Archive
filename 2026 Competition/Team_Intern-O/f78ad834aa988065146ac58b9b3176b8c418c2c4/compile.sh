#!/bin/bash
# OPOCH × LoRR 2026 — root-level compile.sh (flat layout).
#
# Called by the LoRR evaluator. Two-phase build:
#   1. Cargo build of the Rust kernel + lorr-adapter cdylib — only when
#      the vendored x86_64-linux binary is missing (e.g. running locally
#      on a different platform, or after a Rust source change). The
#      LoRR evaluator container has no outbound internet beyond the apt
#      mirror, so rustup install is impossible there; we ship a
#      pre-built cdylib at vendor/lorr-adapter-linux-x86_64/.
#   2. cmake + make for the C++ start-kit. Produces ./build/lifelong,
#      which is the binary the evaluator runs.

set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$REPO_ROOT"

echo "== OPOCH × LoRR 2026 build =="
echo "repo root: $REPO_ROOT"
echo "start-kit version: $(cat version.txt 2>/dev/null || echo unknown)"

VENDOR_LIB="vendor/lorr-adapter-linux-x86_64/liblorr_adapter.so"
NEED_CARGO=1

# Skip the cargo build entirely if we're on Linux x86_64 and the vendored
# binary is present — the C++ link reads from vendor/ in that case.
if [ -f "$VENDOR_LIB" ]; then
  uname_s="$(uname -s 2>/dev/null || echo unknown)"
  uname_m="$(uname -m 2>/dev/null || echo unknown)"
  if [ "$uname_s" = "Linux" ] && { [ "$uname_m" = "x86_64" ] || [ "$uname_m" = "amd64" ]; }; then
    echo "== using vendored cdylib at $VENDOR_LIB (skipping cargo build) =="
    NEED_CARGO=0
  fi
fi

if [ "$NEED_CARGO" -eq 1 ] && [ -f Cargo.toml ]; then
  if ! command -v cargo >/dev/null 2>&1; then
    if ! command -v curl >/dev/null 2>&1 && command -v apt-get >/dev/null 2>&1; then
      echo "== installing curl + ca-certificates =="
      apt-get update -qq
      apt-get install -y --no-install-recommends curl ca-certificates
    fi
    if command -v curl >/dev/null 2>&1; then
      echo "== installing Rust toolchain (rustup) =="
      curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
        | sh -s -- -y --default-toolchain stable --profile minimal
      # shellcheck disable=SC1091
      source "$HOME/.cargo/env"
    fi
  fi

  if ! command -v cargo >/dev/null 2>&1; then
    echo "FATAL: cargo unavailable, vendor/ missing too." >&2
    echo "       The C++ link needs liblorr_adapter; refresh the vendor binary" >&2
    echo "       on a host with network access via:" >&2
    echo "         make -f Makefile.lorr vendor-cdylib" >&2
    exit 1
  fi

  echo "== Rust kernel build =="
  cargo build --release --workspace
fi

echo "== C++ start-kit build =="
mkdir -p build
cmake -B build ./ -DCMAKE_BUILD_TYPE=Release
make -C build -j

ls -l build/lifelong
echo "== compile.sh complete =="
