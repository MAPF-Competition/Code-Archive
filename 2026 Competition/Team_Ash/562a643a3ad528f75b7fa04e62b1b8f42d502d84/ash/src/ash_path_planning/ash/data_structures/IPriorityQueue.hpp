#pragma once
#include <memory>

namespace ash {

template <class T>
class IPriorityQueue
{
public:
    using QueuePriority = unsigned;
    using Size = unsigned;

    virtual void push(QueuePriority priority, QueuePriority tieBreaker, T element) = 0;
    virtual T pop() = 0;
    virtual bool empty() const = 0;
    virtual Size size() const = 0;
    virtual void clear() = 0;
    virtual ~IPriorityQueue() = default;
};

template <class T>
using IPriorityQueuePtr = std::unique_ptr<IPriorityQueue<T>>;

}
