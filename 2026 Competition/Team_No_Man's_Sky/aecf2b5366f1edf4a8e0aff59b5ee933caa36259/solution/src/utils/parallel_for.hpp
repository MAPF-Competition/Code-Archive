#pragma once

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace straple {

// Персистентный мини-пул для data-parallel циклов World-операций на main-потоке
// (predict-roll оракула, fill_robots_from_roll): большие per-agent циклы с
// независимыми записями в свой слот i режутся на чанки и исполняются worker'ами
// пула + вызывающим потоком. Результат байт-в-байт равен серийному (записи
// дизъюнктны по i, чтение — shared const), поэтому включён по умолчанию.
//
// ⚠ Параллельный режим требует ЯВНОГО thread-local opt-in — ParallelForScope в
// вызывающем стеке. Без него parallel_for_agents исполняется серийно. Причина:
// общие функции (fill_robots_from_roll, predict-циклы) зовутся и из
// scheduler-BG / planner-worker потоков — их fan-out на pool-потоки обошёл бы
// thread-identity защиты HeuristicMatrix (hm_scheduler_thread → Manhattan-путь;
// pool-поток читал бы agent_ball/goal_rows конкурентно с recompute — класс
// гонки, ронявший AgentBall на iron), а конкурентные run() из двух потоков
// гонялись бы за общий job-slot. Scope ставит ТОЛЬКО launch-путь main-потока
// (launch_async_step_solve_after_guard), где solve-worker idle.
//
// LORR_WORLD_MT_THREADS — общее число потоков секции (default 8, клампится к
// hardware_concurrency; <=1 → серийное исполнение, kill-switch). Секции
// короткие (единицы-десятки мс раз в период на launch-тике) — пул спит на
// condition_variable между вызовами; run() дополнительно сериализован мьютексом
// (страховка от будущих конкурентных вызовов).
//
// parallel_for_agents(item_count, fn): fn(begin, end) зовётся для полуинтервалов
// [begin, end); при item_count < kParallelForMinItems (малые карты) — один
// серийный вызов fn(0, item_count) без пробуждения пула.
inline constexpr size_t kParallelForMinItems = 2048;

class ParallelForScope {
public:
    ParallelForScope() : previous_(thread_enabled()) {
        thread_enabled() = true;
    }
    ~ParallelForScope() {
        thread_enabled() = previous_;
    }
    ParallelForScope(const ParallelForScope &) = delete;
    ParallelForScope &operator=(const ParallelForScope &) = delete;

    [[nodiscard]] static bool enabled_on_this_thread() {
        return thread_enabled();
    }

private:
    static bool &thread_enabled() {
        static thread_local bool enabled = false;
        return enabled;
    }
    bool previous_;
};

class ParallelForPool {
public:
    static ParallelForPool &instance() {
        static ParallelForPool pool;
        return pool;
    }

    [[nodiscard]] int thread_count() const {
        return static_cast<int>(worker_threads_.size()) + 1;
    }

    void run(size_t item_count, const std::function<void(size_t, size_t)> &chunk_fn) {
        if (item_count == 0) {
            return;
        }
        if (worker_threads_.empty() || item_count < kParallelForMinItems) {
            chunk_fn(0, item_count);
            return;
        }
        const std::lock_guard<std::mutex> run_serializer(run_mutex_);
        const size_t total_threads = worker_threads_.size() + 1;
        {
            std::lock_guard<std::mutex> lock(job_mutex_);
            job_fn_ = &chunk_fn;
            job_item_count_ = item_count;
            job_chunk_size_ = std::max<size_t>(256, item_count / (total_threads * 4));
            job_next_index_.store(0, std::memory_order_relaxed);
            job_pending_workers_.store(static_cast<int>(worker_threads_.size()),
                                       std::memory_order_relaxed);
            job_generation_++;
        }
        job_start_cv_.notify_all();
        run_chunks(chunk_fn, item_count, job_chunk_size_);
        std::unique_lock<std::mutex> lock(job_mutex_);
        job_done_cv_.wait(lock, [this]() {
            return job_pending_workers_.load(std::memory_order_acquire) == 0;
        });
        job_fn_ = nullptr;
    }

    ParallelForPool(const ParallelForPool &) = delete;
    ParallelForPool &operator=(const ParallelForPool &) = delete;

private:
    ParallelForPool() {
        int requested_threads = 8;
        if (const char *env_threads = std::getenv("LORR_WORLD_MT_THREADS");
                env_threads != nullptr && env_threads[0] != '\0') {
            requested_threads = std::atoi(env_threads);
        }
        const int hardware_threads =
                static_cast<int>(std::thread::hardware_concurrency());
        if (hardware_threads > 0) {
            requested_threads = std::min(requested_threads, hardware_threads);
        }
        const int worker_count = requested_threads - 1;
        if (worker_count <= 0) {
            return;
        }
        worker_threads_.reserve(static_cast<size_t>(worker_count));
        for (int worker = 0; worker < worker_count; worker++) {
            worker_threads_.emplace_back([this]() {
                worker_loop();
            });
        }
    }

    ~ParallelForPool() {
        {
            std::lock_guard<std::mutex> lock(job_mutex_);
            stop_ = true;
        }
        job_start_cv_.notify_all();
        for (std::thread &worker : worker_threads_) {
            if (worker.joinable()) {
                worker.join();
            }
        }
    }

    void worker_loop() {
        uint64_t seen_generation = 0;
        while (true) {
            const std::function<void(size_t, size_t)> *chunk_fn = nullptr;
            size_t item_count = 0;
            size_t chunk_size = 0;
            {
                std::unique_lock<std::mutex> lock(job_mutex_);
                job_start_cv_.wait(lock, [this, seen_generation]() {
                    return stop_ || job_generation_ != seen_generation;
                });
                if (stop_) {
                    return;
                }
                seen_generation = job_generation_;
                chunk_fn = job_fn_;
                item_count = job_item_count_;
                chunk_size = job_chunk_size_;
            }
            if (chunk_fn != nullptr) {
                run_chunks(*chunk_fn, item_count, chunk_size);
            }
            if (job_pending_workers_.fetch_sub(1, std::memory_order_acq_rel) == 1) {
                std::lock_guard<std::mutex> lock(job_mutex_);
                job_done_cv_.notify_all();
            }
        }
    }

    void run_chunks(const std::function<void(size_t, size_t)> &chunk_fn,
                    size_t item_count, size_t chunk_size) {
        while (true) {
            const size_t begin =
                    job_next_index_.fetch_add(chunk_size, std::memory_order_relaxed);
            if (begin >= item_count) {
                return;
            }
            chunk_fn(begin, std::min(item_count, begin + chunk_size));
        }
    }

    std::vector<std::thread> worker_threads_;
    std::mutex run_mutex_;
    std::mutex job_mutex_;
    std::condition_variable job_start_cv_;
    std::condition_variable job_done_cv_;
    const std::function<void(size_t, size_t)> *job_fn_ = nullptr;
    size_t job_item_count_ = 0;
    size_t job_chunk_size_ = 0;
    uint64_t job_generation_ = 0;
    std::atomic<size_t> job_next_index_{0};
    std::atomic<int> job_pending_workers_{0};
    bool stop_ = false;
};

inline void parallel_for_agents(size_t item_count,
                                const std::function<void(size_t, size_t)> &chunk_fn) {
    if (item_count < kParallelForMinItems || !ParallelForScope::enabled_on_this_thread()) {
        if (item_count > 0) {
            chunk_fn(0, item_count);
        }
        return;
    }
    ParallelForPool::instance().run(item_count, chunk_fn);
}

}  // namespace straple
