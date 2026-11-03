# CUDA Search Acceleration

This directory is reserved for CUDA kernels and support code used to accelerate
search and planning algorithms.

Intended usage:
- put CUDA kernels in `cuda/*.cu`
- put thin host wrappers or shared helpers in `cuda/*.cpp` / `cuda/*.h`
- keep deep-learning frameworks out of this path; this target is meant for
  algorithmic acceleration only

Build behavior:
- CUDA is mandatory for this repository
- CMake requires both `nvcc` and `CUDAToolkit`
- configuration fails immediately if CUDA is unavailable
- builds expose `LORR_USE_CUDA=1`

Default architecture:
- `LORR_CUDA_ARCHITECTURES=86`, matching the competition A10G GPU

Override example:

```bash
cmake -B build ./ -DENABLE_CUDA_ACCEL=ON -DLORR_CUDA_ARCHITECTURES=89
```
