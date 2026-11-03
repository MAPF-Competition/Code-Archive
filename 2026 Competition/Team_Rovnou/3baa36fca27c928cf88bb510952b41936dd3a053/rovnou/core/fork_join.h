#pragma once
#include <algorithm>
#include <thread>
#include <utility>
#include <vector>

namespace rovnou {

class DeterministicForkJoin {
  public:
    template <typename T, typename Fn>
    static std::vector<T> map(int items, int threads, Fn&& fn) {
        if (items <= 0) return {};
        const int worker_count = std::max(1, std::min(threads, items));
        std::vector<T> out(static_cast<size_t>(items));
        std::vector<std::thread> workers;
        workers.reserve(static_cast<size_t>(worker_count));
        for (int worker = 0; worker < worker_count; ++worker) {
            workers.emplace_back([&, worker] {
                for (int index = worker; index < items; index += worker_count) {
                    out[static_cast<size_t>(index)] = fn(index);
                }
            });
        }
        for (std::thread& worker : workers) {
            worker.join();
        }
        return out;
    }

    // Same contract as map(), but `fn(worker, index)` also receives the worker
    // slot so callers can hand each thread its OWN scratch (per-thread memory
    // pool, plan section 4.1: A* scratch is allocated once per worker and
    // reused, never per work item). Output is indexed by ITEM, so the result is
    // independent of how the items were partitioned -- T=1 and T=24 are
    // byte-identical. Worker count is returned via `workers_used` so the caller
    // can size its pool array identically.
    template <typename T, typename Fn>
    static std::vector<T> map_worker(int items, int threads, int* workers_used,
                                     Fn&& fn) {
        if (items <= 0) {
            if (workers_used != nullptr) *workers_used = 0;
            return {};
        }
        const int worker_count = std::max(1, std::min(threads, items));
        if (workers_used != nullptr) *workers_used = worker_count;
        std::vector<T> out(static_cast<size_t>(items));
        std::vector<std::thread> workers;
        workers.reserve(static_cast<size_t>(worker_count));
        for (int worker = 0; worker < worker_count; ++worker) {
            workers.emplace_back([&, worker] {
                for (int index = worker; index < items; index += worker_count) {
                    out[static_cast<size_t>(index)] = fn(worker, index);
                }
            });
        }
        for (std::thread& worker : workers) {
            worker.join();
        }
        return out;
    }

    // How many workers map()/map_worker() will actually spawn for this shape.
    static int workers_for(int items, int threads) {
        if (items <= 0) return 0;
        return std::max(1, std::min(threads, items));
    }

    template <typename Fn>
    static std::vector<int> map_int(int items, int threads, Fn&& fn) {
        return map<int>(items, threads, std::forward<Fn>(fn));
    }

    static long long stable_sum(const std::vector<int>& values) {
        long long total = 0;
        for (int value : values) {
            total += value;
        }
        return total;
    }
};

}  // namespace rovnou
