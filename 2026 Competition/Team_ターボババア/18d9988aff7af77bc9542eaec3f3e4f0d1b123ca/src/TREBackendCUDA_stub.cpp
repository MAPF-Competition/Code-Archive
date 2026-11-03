// Phase 0/1/2 CUDA backend stub.
//
// When CMake is configured with WITH_CUDA=ON, TREBackendCPU.cpp references
// create_cuda_backend() via the HAS_CUDA macro. Phase 3 replaces this TU with
// a real TREBackendCUDA (.cu + .cpp) that provides kernels.
//
// Until then, this stub returns nullptr so `create_backend(CUDA|AUTO)` falls
// back cleanly to the CPU backend without a link error.
#include "ITREBackend.h"

#ifdef HAS_CUDA

std::unique_ptr<ITREBackend> create_cuda_backend()
{
    // Not yet implemented — Phase 3 fills this in.
    return nullptr;
}

#endif
