#include "ITREBackend.h"
#include <iostream>

// Phase 0 stub: CPU backend reports AMBIGUOUS for all agents so the Executor
// falls through to its own legacy-equivalent decision pathway. Phase 1+ adds
// real conflict/priority logic here.
class TREBackendCPU : public ITREBackend
{
public:
    bool initialize(SharedEnvironment* env, int /*preprocess_time_limit*/) override
    {
        (void)env;
        return true;
    }

    void classify(const TREState& state,
                  std::vector<uint8_t>& decisions,
                  std::vector<float>& scores) override
    {
        const int n = state.env ? state.env->num_of_agents : 0;
        decisions.assign(n, /*AMBIGUOUS*/ 2);
        scores.assign(n, 0.0f);
    }

    const char* name() const override { return "cpu"; }
};

#ifdef HAS_CUDA
std::unique_ptr<ITREBackend> create_cuda_backend();
#endif

std::unique_ptr<ITREBackend> create_backend(TREBackendKind kind)
{
    switch (kind)
    {
        case TREBackendKind::CUDA:
#ifdef HAS_CUDA
            return create_cuda_backend();
#else
            std::cout << "[TRE] CUDA requested but not compiled; falling back to CPU"
                      << std::endl;
            return std::make_unique<TREBackendCPU>();
#endif
        case TREBackendKind::AUTO:
#ifdef HAS_CUDA
            {
                auto b = create_cuda_backend();
                if (b) return b;
            }
#endif
            return std::make_unique<TREBackendCPU>();
        case TREBackendKind::CPU:
        default:
            return std::make_unique<TREBackendCPU>();
    }
}
