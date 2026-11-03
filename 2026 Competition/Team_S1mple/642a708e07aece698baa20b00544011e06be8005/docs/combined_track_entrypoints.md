# Combined Track Entrypoints

This branch isolates the Combined track implementation behind dedicated entry
modules while keeping the starter-kit API intact.

Track-owned entry modules:
- `src/combined_track_scheduler.cpp`
- `src/combined_track_planner.cpp`
- `src/combined_track_executor.cpp`

Starter-kit API shims:
- `src/TaskScheduler.cpp`
- `src/MAPFPlanner.cpp`
- `src/Executor.cpp`

CUDA skeleton:
- `cuda/combined_track_cuda.cpp`
- `cuda/combined_track_kernels.cu`
- `inc/combined_track_cuda.h`

Suggested implementation direction:
- scheduler: GPU-assisted task scoring / assignment candidate filtering
- planner: GPU-assisted batched state expansion / heuristic evaluation
- executor: GPU-assisted conflict screening or dependency checks

Current minimal runnable CUDA module:
- scheduler computes a full free-agent x free-task obstacle-aware score matrix on GPU
- first-leg and task-suffix costs are built from exact `get_h(...)` obstacle-aware distances
- GPU assembles pair scores in parallel from those precomputed components
- frontier ordering uses lower bound plus regret / exclusivity / popularity tie-breaks
