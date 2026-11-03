#pragma once
// ============================================================================
// GPU MULTI-SOURCE BFS DISTANCE BACKBONE  (LORR_GPU_DIST, default OFF)
//
// WHY THIS EXISTS
// ---------------
// dist_oracle.h cannot afford exact per-goal tables above ~300k walkable
// cells (kExactTableWalkableLimit): a single full BFS costs as much as the A*
// it would accelerate, and iron has 2.2M walkable cells — ~50x any other
// archive map and ~7x the limit. There is exactly ONE precedent in the whole
// 2024 archive that scales distance preprocessing to iron: SYSU-LCIS ran a
// SOURCE-BATCHED, LEVEL-SYNCHRONOUS multi-source BFS on the GPU
// (Code-Archive/.../Team_SYSU-LCIS/.../src/CUDAHeuristics.cu, FGDC/update
// kernels; CUDAScheduler.cu:211-243 is the same pattern), holding a
// cells x num_sources array on-device and expanding one BFS level per kernel
// launch. They fit ~500 source fields (6.88GB) on an A10G. This file is that
// backbone, packaged as an isolated, opt-in, CPU-fallback-mandatory module.
//
// SAFETY CONTRACT (the Invalid-Actions production incident makes
// untested-shipped-code unacceptable, and we have NO local GPU)
// ------------------------------------------------------------------
//   * ALL CUDA code is behind  #ifdef LORR_CUDA.  When CUDA is absent at
//     BUILD time the binary is byte-for-byte the CPU-only binary of today:
//     gpu_dist.cu is never compiled, no cudart is linked, the normal g++
//     path is unchanged.
//   * RUNTIME: available() probes the device exactly once. cudaGetDeviceCount
//     != 1, OR any cudaError at probe, latches g_gpu=false PERMANENTLY and we
//     use the CPU twin forever. Default behaviour == today.
//   * DEFAULT OFF: enabled() gates on LORR_GPU_DIST (opt-in). Even on a CUDA
//     build with a working GPU, the GPU path is attempted ONLY when the knob
//     is explicitly on. It ships OFF everywhere until a submission proves the
//     eval-box GPU path is byte-correct.
//   * gpu_path_active() == available() && enabled(). build_distance_fields()
//     dispatches to the GPU kernel only when that is true; otherwise it runs
//     the CPU TWIN below.
//
// THE CPU TWIN (always compiled; reference + fallback + the testable part)
// ------------------------------------------------------------------------
// build_fields_cpu() runs the SAME source-batched, level-synchronous BFS the
// GPU kernel runs, on the CPU:
//   - dist[s][cell] holds the field for source s (the host mirror of SYSU's
//     `mapsDev` = cells x num_sources).
//   - Level 0 = each source. Each "level" sweep advances every cell currently
//     at the frontier value L to its still-unvisited 4-neighbours, marking
//     them L+1. Repeat until a full sweep adds nothing.
// Integer distances, FIXED neighbour order, no RNG => a deterministic, unique
// fixed point. A grid BFS distance field is UNIQUE (it is the shortest-path
// metric), so any correct algorithm — plain per-source BFS, the batched twin,
// or the GPU kernel — must produce the identical field. That uniqueness is
// the formal reason GPU==CPU is guaranteed by construction; the test asserts
// the twin==plain-BFS half of that on the CPU.
//
// WHAT IS / IS NOT TESTABLE WITHOUT A GPU
// ---------------------------------------
//   TESTABLE NOW (tests/gpu_dist_test.cpp, plain g++):
//     - CPU twin batched-BFS  ==  independent plain per-source BFS (bytes).
//     - Determinism: re-run is bit-identical.
//     - Gating: available()==false without LORR_CUDA; enabled() honours the
//       knob; dispatch uses the CPU twin whenever the GPU path is inactive.
//   NOT TESTABLE HERE (no device): that gpu_dist.cu's kernel emits the same
//     bytes as the twin. Guaranteed in PRINCIPLE by field-uniqueness, but the
//     EMPIRICAL GPU==CPU assert runs only on the eval box.
//
// SUBMISSION-VERIFICATION PLAN
// ----------------------------
//   1. Ship with LORR_GPU_DIST OFF. The eval binary is the CPU-only binary
//      (or, if the image has CUDA, an identical-behaviour binary because the
//      knob is off) — zero behavioural risk, identical to today.
//   2. A throwaway diagnostic submission builds with CUDA and sets
//      LORR_GPU_DIST=on plus a self-check that, at init, runs the GPU kernel
//      AND the CPU twin on the actual map's sources and aborts (falls back)
//      on the first mismatched cell, logging it. This proves GPU==CPU on the
//      real device/map before any score depends on the GPU path.
//   3. Only after that diagnostic comes back byte-clean does a scoring
//      submission turn the knob on. Until then the integration (dist_oracle)
//      keeps calling the CPU twin / Manhattan exactly as today.
//
// ISOLATION: this header touches no other file. dist_oracle.h / TaskScheduler
// integration is a LATER change set that will call build_distance_fields();
// nothing here changes runtime behaviour while the knob is OFF.
// ============================================================================

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace DPFork {
namespace GpuDist {

// Walls / unreachable cells carry this sentinel (matches dist_oracle.h).
constexpr uint16_t kUnreach = 0xFFFF;

// ---------------------------------------------------------------------------
// CPU TWIN: source-batched, level-synchronous multi-source BFS.
//
// walk[cell] != 0  => walkable; row-major, cell = r*cols + c.
// For each source s, out[s] is a flat field of size rows*cols: BFS distance
// from sources[s], or kUnreach for walls / cells not reachable from it.
//
// This is the level-sync sweep (SYSU's update<<<>>> loop) done serially: we
// hold the whole cells x num_sources field set and advance one BFS level at a
// time across ALL sources, exactly mirroring what the kernel does per launch.
// (A plain per-source FIFO BFS would give the identical field faster on CPU;
// we deliberately run the BATCHED level-sync form so the twin is a faithful
// structural reference for the GPU kernel, and the test cross-checks it
// against the plain BFS it must agree with.)
// ---------------------------------------------------------------------------
inline void build_fields_cpu(int rows, int cols,
                             const std::vector<uint8_t>& walk,
                             const std::vector<int>& sources,
                             std::vector<std::vector<uint16_t>>& out) {
    const int cells = rows * cols;
    const int n = static_cast<int>(sources.size());
    out.assign(n, std::vector<uint16_t>(cells, kUnreach));
    if (cells <= 0 || n == 0) return;

    // Seed level 0 at each source (walls/out-of-range sources stay empty).
    for (int s = 0; s < n; ++s) {
        const int src = sources[s];
        if (src >= 0 && src < cells && walk[src]) out[s][src] = 0;
    }

    // Fixed neighbour order {E, W, S, N} with explicit row-edge guards, so the
    // metric is identical to dist_oracle.h's bfs_into and to the GPU kernel.
    const int moves[4] = {1, -1, cols, -cols};

    // Level-synchronous frontier expansion, per source, until no cell changes.
    // A grid BFS reaches at most (rows+cols) levels along any axis-path, but we
    // loop on the "changed" flag so the bound is the true eccentricity.
    for (int s = 0; s < n; ++s) {
        std::vector<uint16_t>& fld = out[s];
        uint16_t level = 0;
        bool changed = true;
        while (changed) {
            changed = false;
            for (int cur = 0; cur < cells; ++cur) {
                if (fld[cur] != level) continue;  // only the current frontier
                const int col = cur % cols;
                for (int m = 0; m < 4; ++m) {
                    if (m == 0 && col == cols - 1) continue;  // east edge
                    if (m == 1 && col == 0) continue;         // west edge
                    const int nxt = cur + moves[m];
                    if (nxt < 0 || nxt >= cells) continue;
                    if (!walk[nxt]) continue;
                    if (fld[nxt] != kUnreach) continue;       // already settled
                    fld[nxt] = static_cast<uint16_t>(level + 1);
                    changed = true;
                }
            }
            if (level == 0xFFFE) break;  // saturate guard (no real map needs it)
            ++level;
        }
    }
}

// ---------------------------------------------------------------------------
// GPU path declaration (defined ONLY in gpu_dist.cu under LORR_CUDA). The thin
// C++ shim runs the level-sync kernel and copies fields back as uint16. On any
// device error it returns false and the caller uses the CPU twin.
// ---------------------------------------------------------------------------
#ifdef LORR_CUDA
// Detect a single working GPU exactly once. Returns true only if exactly one
// device is present and the probe raised no cudaError.
bool gpu_probe_once();
// Build all source fields on the GPU. Returns true on full success (out is
// filled); false on ANY cuda error (out left untouched -> caller falls back).
bool build_fields_gpu(int rows, int cols, const std::vector<uint8_t>& walk,
                      const std::vector<int>& sources,
                      std::vector<std::vector<uint16_t>>& out);
#endif

// ---------------------------------------------------------------------------
// Gating.
// ---------------------------------------------------------------------------

// available(): true only if LORR_CUDA was built AND a single working GPU was
// detected. Probed once and latched. Without LORR_CUDA this is a compile-time
// false — the binary is identical to today.
inline bool available() {
#ifdef LORR_CUDA
    static const bool v = gpu_probe_once();
    return v;
#else
    return false;
#endif
}

// Pure logic for the LORR_GPU_DIST opt-in gate (separated so the test can
// exercise every branch without process-global caching). Default OFF: only
// "on"/"1" enable.
inline bool enabled_uncached(const char* p) {
    return p != nullptr && (std::strcmp(p, "on") == 0 ||
                            std::strcmp(p, "1") == 0);
}

// enabled(): LORR_GPU_DIST opt-in gate (default OFF). Read once and cached.
// Independent of available() — a build can have the knob on but no GPU.
inline bool enabled() {
    static const bool v = enabled_uncached(std::getenv("LORR_GPU_DIST"));
    return v;
}

// DIAGNOSTIC (LORR_GPU_DIST_FORCE_CPU, default OFF): force the CPU twin even
// when a working GPU is present, WITHOUT disabling the field tier (enabled()
// stays true so dist_oracle's gpu_field_tier_active() still builds exact
// fields). Lets STEP-2 of the iron root-cause investigation run the EXACT
// integration through the byte-identical CPU twin and observe whether the
// collapse is GPU-build-time-specific (hyp B) or distance/integration (A/C).
// No behavioural effect when unset; never changes the field VALUES (twin is
// the bit-exact reference of the GPU kernel).
inline bool force_cpu_twin() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_GPU_DIST_FORCE_CPU");
        return p != nullptr && p[0] != '0' && p[0] != '\0';
    }();
    return v;
}

// The GPU path is attempted only when BOTH a working GPU exists AND the
// opt-in knob is on. Anything else => CPU twin (the default, == today).
inline bool gpu_path_active() {
    return available() && enabled() && !force_cpu_twin();
}

// ---------------------------------------------------------------------------
// PUBLIC API: build one flat uint16 distance field per source.
//
// rows, cols  : grid dimensions (cell = r*cols + c, row-major).
// walk        : size rows*cols; nonzero => walkable.
// sources     : source cell ids (walls / out-of-range yield an all-kUnreach
//               field for that slot, never a crash).
// out         : resized to sources.size(); out[s] is the size-(rows*cols)
//               field for sources[s].
//
// Dispatch: GPU kernel iff gpu_path_active(); else (and on any GPU error) the
// CPU twin. The CPU twin is the bit-exact reference and the fallback.
// ---------------------------------------------------------------------------
inline void build_distance_fields(int rows, int cols,
                                  const std::vector<uint8_t>& walk,
                                  const std::vector<int>& sources,
                                  std::vector<std::vector<uint16_t>>& out) {
#ifdef LORR_CUDA
    if (gpu_path_active()) {
        if (build_fields_gpu(rows, cols, walk, sources, out)) return;
        // GPU raised an error mid-build: fall through to the CPU twin so the
        // result is always produced and always correct.
    }
#endif
    build_fields_cpu(rows, cols, walk, sources, out);
}

}  // namespace GpuDist
}  // namespace DPFork
