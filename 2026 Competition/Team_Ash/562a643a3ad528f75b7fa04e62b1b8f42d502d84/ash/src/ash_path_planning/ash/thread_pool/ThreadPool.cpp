#include "ThreadPool.hpp"

#include "ash/common/AshError.hpp"

namespace ash {
void ThreadPool::MultiFuture::wait()
{
    for (auto& future : _futures)
    {
        future.get();
    }
}

ThreadPool::MultiFuture::MultiFuture(std::vector<Future>&& futures) : _futures(std::move(futures))
{}

void ThreadPool::initialize(size_t poolSize)
{
    if (!_instance)
    {
        _instance.reset(new ThreadPool(poolSize));
    }
}

ThreadPool& ThreadPool::get()
{
    ASH_TERMINATE_UNLESS(_instance, "Not initialized");
    return *_instance;
}

void ThreadPool::shutdown()
{
    if (_active)
    {
        std::unique_lock lock(_mutex);
        _shutdownRequested = true;
        lock.unlock();
        _tasksCondVar.notify_all();
        for (auto& thread : _threads)
        {
            thread.join();
        }
        _active = false;
    }
}

ThreadPool::Future ThreadPool::enqueueTask(Task task)
{
    ASH_TERMINATE_UNLESS(!_shutdownRequested, "Trying to enqueue while shutting down");
    std::unique_lock lock(_mutex);
    _tasks.emplace_back(std::move(task));
    auto future = _tasks.back().get_future();
    lock.unlock();
    _tasksCondVar.notify_one();
    return future;
}

ThreadPool::MultiFuture ThreadPool::enqueueLoop(size_t begin,
                                                size_t end,
                                                const Iteration& iteration)
{
    std::vector<Future> futures;
    futures.reserve(_threads.size());
    size_t numberOfIterations = end - begin;
    size_t iterationsPerThread = numberOfIterations / _threads.size();
    size_t remainder = numberOfIterations % _threads.size();
    size_t offset = begin;
    for (size_t i = 0; i < _threads.size(); ++i)
    {
        size_t nIterationsThisThread = iterationsPerThread + (i < remainder);
        if (nIterationsThisThread == 0)
        {
            break;
        }
        size_t thisThreadBegin = offset;
        size_t thisThreadEnd = offset = offset + nIterationsThisThread;
        futures.push_back(enqueueTask(
            [thisThreadBegin, thisThreadEnd, iteration](size_t threadId)
            {
                for (size_t i = thisThreadBegin; i < thisThreadEnd; ++i)
                {
                    iteration(i, threadId);
                }
            }));
    }
    return MultiFuture(std::move(futures));
}

size_t ThreadPool::getNumberOfThreads() const
{
    return _threads.size();
}

ThreadPool::~ThreadPool()
{
    shutdown();
}

ThreadPool::ThreadPool(size_t poolSize)
    : _threads(std::max(size_t{1}, poolSize))
    , _shutdownRequested(false)
    , _active(true)
{
    for (size_t threadId = 0; threadId < _threads.size(); ++threadId)
    {
        _threads[threadId] = std::thread([this, threadId]() { run(threadId); });
    }
}

void ThreadPool::run(size_t threadId)
{
    while (true)
    {
        std::unique_lock lock(_mutex);
        _tasksCondVar.wait(lock, [this]() { return !_tasks.empty() || _shutdownRequested; });
        if (_shutdownRequested && _tasks.empty())
        {
            break;
        }
        auto task = std::move(_tasks.front());
        _tasks.pop_front();
        lock.unlock();
        task(threadId);
    }
}

std::unique_ptr<ThreadPool> ThreadPool::_instance(nullptr);
} // ash
