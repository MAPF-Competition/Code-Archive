// ============================================================================
// GPU multi-source BFS kernel (compiled ONLY under LORR_CUDA).
//
// This is the device half of src/dp_fork/gpu_dist.h. It implements the SYSU-
// LCIS source-batched, level-synchronous BFS pattern
// (Code-Archive/.../Team_SYSU-LCIS/.../src/CUDAHeuristics.cu — initGlobalMap +
// update kernels, FGDC driver; CUDAScheduler.cu:211-243 is the same loop):
//
//   mapsDev = cells x num_sources, one distance field per source. One kernel
//   launch advances every cell at the current BFS level to its unvisited
//   walkable 4-neighbours (level+1), decrementing a global "changed" counter.
//   Relaunch until a full sweep changes nothing (counter stable).
//
// DIFFERENCES FROM SYSU (deliberate, to match gpu_dist.h's CPU twin byte-for
// -byte): we store uint16 distances with kUnreach=0xFFFF for walls/unvisited
// (SYSU used int with a 0/1-seeded scheme); level 0 is the source itself; the
// neighbour order is the fixed {E,W,S,N} with row-edge guards used everywhere
// in this codebase (dist_oracle.h, the CPU twin). A grid BFS field is unique
// (shortest-path metric), so these representation choices do not change the
// result — GPU output == CPU twin output by construction.
//
// SAFETY: every CUDA call is checked; the FIRST error makes the whole build
// return false and the host falls back to the CPU twin. No exceptions cross
// the C++/CUDA boundary. Pinned host memory is used for the device<->host
// field transfer (the SYSU transfer pattern).
//
// NOTE: this file is never seen by the no-CUDA g++ build (CMake only adds it
// when check_language(CUDA) succeeds). On the local/remote machines without
// CUDA the binary is identical to today.
// ============================================================================

#include "gpu_dist.h"

#include <cuda_runtime.h>

#include <cstdint>
#include <cstring>
#include <iostream>
#include <vector>

namespace DPFork {
namespace GpuDist {

namespace {

constexpr int kBlock = 256;

// Return true and log on the first cuda error (so the caller bails to CPU).
inline bool cuda_failed(cudaError_t e, const char* what) {
    if (e != cudaSuccess) {
        std::cerr << "[GpuDist] CUDA error in " << what << ": "
                  << cudaGetErrorString(e) << " -> CPU fallback" << std::endl;
        return true;
    }
    return false;
}

// Seed: every walkable cell = kUnreach, every wall = kUnreach; each source's
// own cell = 0. (cells x num_sources flattened as s*cells + cell.)
__global__ void seed_fields(uint16_t* maps, const uint8_t* walk,
                            const int* sources, int cells, int n) {
    const long long idx =
        static_cast<long long>(blockIdx.x) * blockDim.x + threadIdx.x;
    const long long total = static_cast<long long>(cells) * n;
    if (idx >= total) return;
    maps[idx] = 0xFFFF;  // kUnreach
    const int s = static_cast<int>(idx / cells);
    const int cell = static_cast<int>(idx - static_cast<long long>(s) * cells);
    const int src = sources[s];
    if (cell == src && src >= 0 && src < cells && walk[src] != 0) {
        maps[idx] = 0;  // level 0 at the source
    }
}

// One level sweep. Any cell whose value == `level` pushes its unvisited
// walkable 4-neighbours to level+1 and flags changed. Fixed {E,W,S,N} order
// with row-edge guards (matches the CPU twin / dist_oracle.h).
__global__ void expand_level(uint16_t* maps, const uint8_t* walk, int rows,
                             int cols, int n, uint16_t level, int* changed) {
    const long long idx =
        static_cast<long long>(blockIdx.x) * blockDim.x + threadIdx.x;
    const int cells = rows * cols;
    const long long total = static_cast<long long>(cells) * n;
    if (idx >= total) return;
    if (maps[idx] != level) return;

    const int s = static_cast<int>(idx / cells);
    const int cur = static_cast<int>(idx - static_cast<long long>(s) * cells);
    const long long base = static_cast<long long>(s) * cells;
    const int col = cur % cols;
    const uint16_t nl = static_cast<uint16_t>(level + 1);

    // East
    if (col != cols - 1) {
        const int nxt = cur + 1;
        if (walk[nxt] != 0 && maps[base + nxt] == 0xFFFF) {
            maps[base + nxt] = nl;
            atomicExch(changed, 1);
        }
    }
    // West
    if (col != 0) {
        const int nxt = cur - 1;
        if (walk[nxt] != 0 && maps[base + nxt] == 0xFFFF) {
            maps[base + nxt] = nl;
            atomicExch(changed, 1);
        }
    }
    // South
    {
        const int nxt = cur + cols;
        if (nxt < cells && walk[nxt] != 0 && maps[base + nxt] == 0xFFFF) {
            maps[base + nxt] = nl;
            atomicExch(changed, 1);
        }
    }
    // North
    {
        const int nxt = cur - cols;
        if (nxt >= 0 && walk[nxt] != 0 && maps[base + nxt] == 0xFFFF) {
            maps[base + nxt] = nl;
            atomicExch(changed, 1);
        }
    }
}

}  // namespace

// Probe a single working GPU exactly once (called via the cached available()).
bool gpu_probe_once() {
    int count = 0;
    cudaError_t e = cudaGetDeviceCount(&count);
    if (e != cudaSuccess) {
        std::cerr << "[GpuDist] cudaGetDeviceCount failed: "
                  << cudaGetErrorString(e) << " -> GPU disabled" << std::endl;
        return false;
    }
    if (count != 1) {
        std::cerr << "[GpuDist] device count " << count
                  << " != 1 -> GPU disabled (CPU twin)" << std::endl;
        return false;
    }
    // Touch the device so a sick driver fails here, not mid-build.
    e = cudaSetDevice(0);
    if (e != cudaSuccess) {
        std::cerr << "[GpuDist] cudaSetDevice(0) failed: "
                  << cudaGetErrorString(e) << " -> GPU disabled" << std::endl;
        return false;
    }
    cudaFree(nullptr);  // force context creation; ignore benign result
    if (cudaGetLastError() != cudaSuccess) {
        std::cerr << "[GpuDist] context init error -> GPU disabled" << std::endl;
        return false;
    }
    std::cerr << "[GpuDist] one working GPU detected (probe ok)" << std::endl;
    return true;
}

// Build every source field on the GPU. Returns false on the first cuda error
// (out is left untouched so the host runs the CPU twin instead).
bool build_fields_gpu(int rows, int cols, const std::vector<uint8_t>& walk,
                      const std::vector<int>& sources,
                      std::vector<std::vector<uint16_t>>& out) {
    const int cells = rows * cols;
    const int n = static_cast<int>(sources.size());
    if (cells <= 0 || n == 0) {
        out.assign(n, std::vector<uint16_t>(cells > 0 ? cells : 0, kUnreach));
        return true;
    }

    const size_t maps_bytes = static_cast<size_t>(cells) * n * sizeof(uint16_t);
    const size_t walk_bytes = static_cast<size_t>(cells) * sizeof(uint8_t);
    const size_t src_bytes = static_cast<size_t>(n) * sizeof(int);

    uint16_t* d_maps = nullptr;
    uint8_t* d_walk = nullptr;
    int* d_src = nullptr;
    int* d_changed = nullptr;
    uint16_t* h_pinned = nullptr;
    bool ok = false;

    do {
        if (cuda_failed(cudaMalloc(&d_maps, maps_bytes), "malloc maps")) break;
        if (cuda_failed(cudaMalloc(&d_walk, walk_bytes), "malloc walk")) break;
        if (cuda_failed(cudaMalloc(&d_src, src_bytes), "malloc src")) break;
        if (cuda_failed(cudaMalloc(&d_changed, sizeof(int)), "malloc flag"))
            break;
        // Pinned host buffer for the device->host field transfer (SYSU
        // pattern: page-locked memory for the large copy-back).
        if (cuda_failed(cudaMallocHost(&h_pinned, maps_bytes), "mallocHost"))
            break;

        if (cuda_failed(cudaMemcpy(d_walk, walk.data(), walk_bytes,
                                   cudaMemcpyHostToDevice), "copy walk"))
            break;
        if (cuda_failed(cudaMemcpy(d_src, sources.data(), src_bytes,
                                   cudaMemcpyHostToDevice), "copy src"))
            break;

        const long long total = static_cast<long long>(cells) * n;
        const int grid = static_cast<int>((total + kBlock - 1) / kBlock);

        seed_fields<<<grid, kBlock>>>(d_maps, d_walk, d_src, cells, n);
        if (cuda_failed(cudaGetLastError(), "seed launch")) break;

        // Level-synchronous loop: relaunch until a sweep changes nothing.
        bool failed = false;
        for (uint16_t level = 0; level < 0xFFFE; ++level) {
            int zero = 0;
            if (cuda_failed(cudaMemcpy(d_changed, &zero, sizeof(int),
                                       cudaMemcpyHostToDevice), "reset flag")) {
                failed = true;
                break;
            }
            expand_level<<<grid, kBlock>>>(d_maps, d_walk, rows, cols, n, level,
                                           d_changed);
            if (cuda_failed(cudaGetLastError(), "expand launch")) {
                failed = true;
                break;
            }
            int changed = 0;
            if (cuda_failed(cudaMemcpy(&changed, d_changed, sizeof(int),
                                       cudaMemcpyDeviceToHost), "read flag")) {
                failed = true;
                break;
            }
            if (changed == 0) break;  // global fixed point reached
        }
        if (failed) break;

        if (cuda_failed(cudaDeviceSynchronize(), "sync")) break;
        if (cuda_failed(cudaMemcpy(h_pinned, d_maps, maps_bytes,
                                   cudaMemcpyDeviceToHost), "copy back"))
            break;

        // Slice the flat cells x num_sources buffer into per-source fields.
        out.assign(n, std::vector<uint16_t>(cells));
        for (int s = 0; s < n; ++s) {
            std::memcpy(out[s].data(), h_pinned + static_cast<size_t>(s) * cells,
                        static_cast<size_t>(cells) * sizeof(uint16_t));
        }
        ok = true;
    } while (false);

    if (d_maps) cudaFree(d_maps);
    if (d_walk) cudaFree(d_walk);
    if (d_src) cudaFree(d_src);
    if (d_changed) cudaFree(d_changed);
    if (h_pinned) cudaFreeHost(h_pinned);
    return ok;
}

}  // namespace GpuDist
}  // namespace DPFork
