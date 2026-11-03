#pragma once
#include <deque>
#include <functional>
#include <future>
#include <thread>

namespace ash {
class ThreadPool
{
public:
    using Task = std::function<void(size_t)>;
    using Iteration = std::function<void(size_t, size_t)>;
    using Future = std::future<void>;

    class MultiFuture
    {
    public:
        void wait();

    private:
        friend ThreadPool;
        explicit MultiFuture(std::vector<Future>&& futures);
        std::vector<Future> _futures;
    };

    ThreadPool(const ThreadPool& other) = delete;
    ThreadPool(ThreadPool&& other) = delete;
    ThreadPool& operator=(const ThreadPool& other) = delete;
    ThreadPool& operator=(ThreadPool&& other) = delete;

    static void initialize(size_t poolSize = std::thread::hardware_concurrency());
    static ThreadPool& get();
    void shutdown();
    Future enqueueTask(Task task);
    MultiFuture enqueueLoop(size_t begin, size_t end, const Iteration& iteration);
    size_t getNumberOfThreads() const;
    ~ThreadPool();

private:
    using PackagedTask = std::packaged_task<void(size_t)>;

    ThreadPool(size_t poolSize);
    void run(size_t threadId);

    std::deque<PackagedTask> _tasks;
    std::vector<std::thread> _threads;
    std::mutex _mutex;
    std::condition_variable _tasksCondVar;
    bool _shutdownRequested;
    bool _active;

    static std::unique_ptr<ThreadPool> _instance;
};
} // ash
