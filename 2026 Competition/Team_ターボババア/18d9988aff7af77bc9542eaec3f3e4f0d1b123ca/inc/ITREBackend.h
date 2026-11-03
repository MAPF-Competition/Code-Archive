#pragma once
#include "SharedEnv.h"
#include "ActionModel.h"
#include <vector>
#include <memory>

enum class TREBackendKind { CPU, CUDA, AUTO };

// Minimal per-tick runtime snapshot shared between Executor and backend.
// Defined here (not pImpl'd) so backend implementations can consume it directly.
struct TREState
{
    SharedEnvironment* env = nullptr;
    int current_tick = 0;
    int max_counter = 10;
    // Phase 1+ extends with staged-action summaries, reservations, etc.
};

// Wide-search backend abstraction.
// Phase 0: interface only; TREBackendCPU returns trivial results so the Executor
//          falls back to its legacy-equivalent pathway.
// Phase 3: TREBackendCUDA adds GPU kernels (rollout / conflict / classify).
class ITREBackend
{
public:
    virtual ~ITREBackend() = default;
    virtual bool initialize(SharedEnvironment* env, int preprocess_time_limit) = 0;
    virtual void classify(const TREState& state,
                          std::vector<uint8_t>& decisions,
                          std::vector<float>& scores) = 0;
    virtual const char* name() const = 0;
};

std::unique_ptr<ITREBackend> create_backend(TREBackendKind kind);
