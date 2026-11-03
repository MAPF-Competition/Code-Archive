#pragma once

#include <vector>

#include "IPriorityQueue.hpp"

namespace ash {
template <class T>
class BucketPriorityQueue : public IPriorityQueue<T>
{
public:
    using QueuePriority = unsigned;
    using Index = unsigned;
    using Size = unsigned;

    explicit BucketPriorityQueue(Size initialNumberOfBuckets = 1, Size defaultBucketCapacity = 1);
    void push(QueuePriority priority, QueuePriority tieBreaker, T element) override;
    T pop() override;
    bool empty() const override;
    Size size() const override;
    void clear() override;
    ~BucketPriorityQueue() override;

private:
    void resize(Size numberOfBuckets);

    std::vector<std::vector<T>> _buckets;
    Index _minPriorityBucket;
    Size _size;
    Size _defaultBucketCapacity;
    QueuePriority _maxPriority;
    QueuePriority _minPriority;
};
}

#include "BucketPriorityQueue.ipp"
