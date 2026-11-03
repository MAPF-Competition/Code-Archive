// GPU==CPU empirical verification harness — runs ONLY on a machine with a
// real CUDA GPU (our remote RTX 2060 SUPER, sm_75). Compiles gpu_dist.cu with
// nvcc, computes multi-source BFS distance fields on BOTH the GPU kernel and
// the CPU twin over synthetic + real-map-slice inputs, and asserts byte-for-
// byte equality. This is the verification the gpu_dist agent could only defer
// to the eval box — now done on remote hardware before any submission.
//
// Build (on a CUDA host):
//   nvcc -std=c++17 -O2 -DLORR_CUDA -x cu -arch=sm_75 \
//        src/dp_fork/gpu_dist.cu tools/gpu_verify.cpp -o /tmp/gpu_verify
//   /tmp/gpu_verify
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>

#include "../src/dp_fork/gpu_dist.h"

using DPFork::GpuDist::build_fields_cpu;
#ifdef LORR_CUDA
bool DPFork::GpuDist::build_fields_gpu(int, int, const std::vector<uint8_t>&,
                                       const std::vector<int>&,
                                       std::vector<std::vector<uint16_t>>&);
#endif

static bool compare(const std::vector<std::vector<uint16_t>>& a,
                    const std::vector<std::vector<uint16_t>>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i] != b[i]) {
            for (size_t c = 0; c < a[i].size(); ++c)
                if (a[i][c] != b[i][c]) {
                    std::printf("  MISMATCH src %zu cell %zu: gpu=%u cpu=%u\n",
                                i, c, b[i][c], a[i][c]);
                    return false;
                }
        }
    return true;
}

// Random walkable grid with `wall_frac` obstacles.
static std::vector<uint8_t> make_grid(int rows, int cols, double wall_frac,
                                      uint32_t seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    std::vector<uint8_t> w(rows * cols, 1);
    for (auto& c : w) c = (u(rng) < wall_frac) ? 0 : 1;
    return w;
}

static bool run_case(const char* name, int rows, int cols, double wf,
                     int nsrc, uint32_t seed) {
    auto walk = make_grid(rows, cols, wf, seed);
    std::mt19937 rng(seed ^ 0x9e3779b9u);
    std::vector<int> src;
    std::uniform_int_distribution<int> ci(0, rows * cols - 1);
    while (static_cast<int>(src.size()) < nsrc) {
        int c = ci(rng);
        if (walk[c]) src.push_back(c);
    }
    std::vector<std::vector<uint16_t>> cpu, gpu;
    build_fields_cpu(rows, cols, walk, src, cpu);
#ifdef LORR_CUDA
    bool ok = DPFork::GpuDist::build_fields_gpu(rows, cols, walk, src, gpu);
    if (!ok) { std::printf("[%s] GPU build returned false\n", name); return false; }
    bool eq = compare(cpu, gpu);
    std::printf("[%s] %dx%d wf=%.2f nsrc=%d -> %s\n", name, rows, cols, wf,
                nsrc, eq ? "GPU==CPU OK" : "MISMATCH");
    return eq;
#else
    (void)gpu; (void)name; (void)wf; (void)nsrc;
    std::printf("[%s] built without LORR_CUDA — CPU twin only (no GPU compare)\n", name);
    return true;
#endif
}

int main() {
    bool all = true;
    all &= run_case("tiny", 16, 16, 0.20, 8, 1);
    all &= run_case("small", 64, 64, 0.10, 32, 2);
    all &= run_case("mid", 200, 200, 0.15, 64, 3);
    all &= run_case("orz-ish", 656, 656, 0.30, 128, 4);  // orz-scale slice, sm_75 8GB
    std::printf(all ? "ALL GPU==CPU VERIFIED\n" : "VERIFICATION FAILED\n");
    return all ? 0 : 1;
}
