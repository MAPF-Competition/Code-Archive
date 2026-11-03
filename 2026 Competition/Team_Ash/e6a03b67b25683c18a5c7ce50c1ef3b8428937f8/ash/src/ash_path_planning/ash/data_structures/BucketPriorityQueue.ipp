#pragma once

#include "ash/common/AshError.hpp"

namespace ash {
template <class T>
BucketPriorityQueue<T>::BucketPriorityQueue(Size initialNumberOfBuckets, Size defaultBucketCapacity)
    : _buckets(initialNumberOfBuckets)
    , _minPriorityBucket(0)
    , _size(0)
    , _defaultBucketCapacity(std::max<Size>(1, defaultBucketCapacity))
    , _maxPriority(0)
    , _minPriority(0)
{
    for (auto& bucket : _buckets)
    {
        bucket.reserve(defaultBucketCapacity);
    }
}

template <class T>
void BucketPriorityQueue<T>::push(QueuePriority priority, QueuePriority /*tieBreaker*/, T element)
{
    Index bucketIndex = 0;
    if (_size == 0)
    {
        _maxPriority = _minPriority = priority;
        _minPriorityBucket = 0;
        bucketIndex = 0;
    }
    else
    {
        QueuePriority updatedMinPriority = std::min(priority, _minPriority);
        QueuePriority updatedMaxPriority = std::max(priority, _maxPriority);
        Size requiredNumberOfBuckets = updatedMaxPriority - updatedMinPriority + 1;
        if (requiredNumberOfBuckets > _buckets.size())
        {
            resize(requiredNumberOfBuckets);
        }
        bucketIndex =
            (_minPriorityBucket + _buckets.size() + priority - _minPriority) % _buckets.size();
        _minPriorityBucket = priority < _minPriority ? bucketIndex : _minPriorityBucket;
        _minPriority = updatedMinPriority;
        _maxPriority = updatedMaxPriority;
    }
    _buckets[bucketIndex].push_back(std::move(element));
    ++_size;
}

template <class T>
T BucketPriorityQueue<T>::pop()
{
    ASH_TERMINATE_UNLESS(_size > 0, "Empty queue");
    auto& bucket = _buckets[_minPriorityBucket];
    T ret = std::move(bucket.back());
    bucket.pop_back();
    --_size;
    if (_size > 0)
    {
        while (_buckets[_minPriorityBucket].empty())
        {
            ++_minPriority;
            _minPriorityBucket = (_minPriorityBucket + 1) % _buckets.size();
        }
    }
    else
    {
        _maxPriority = _minPriority = _minPriorityBucket = 0;
    }
    return ret;
}

template <class T>
bool BucketPriorityQueue<T>::empty() const
{
    return _size == 0;
}

template <class T>
typename BucketPriorityQueue<T>::Size BucketPriorityQueue<T>::size() const
{
    return _size;
}

template <class T>
void BucketPriorityQueue<T>::clear()
{
    _size = _minPriorityBucket = _maxPriority = _minPriority = 0;
    for (auto& bucket : _buckets)
    {
        bucket.clear();
    }
}

template <class T>
BucketPriorityQueue<T>::~BucketPriorityQueue()
{
    std::cout << '[' << __func__ << "] #buckets: " << _buckets.size() << std::endl;
}

template <class T>
void BucketPriorityQueue<T>::resize(Size numberOfBuckets)
{
    ASH_TERMINATE_UNLESS(numberOfBuckets > _buckets.size(), "Trying to decrease number of buckets");
    std::vector<std::vector<T>> buckets(numberOfBuckets);
    for (Index i = 0; i <= _maxPriority - _minPriority; i++)
    {
        buckets[i] = std::move(_buckets[(_minPriorityBucket + i) % _buckets.size()]);
    }
    for (auto& bucket : buckets)
    {
        bucket.reserve(_defaultBucketCapacity);
    }
    _buckets = std::move(buckets);
    _minPriorityBucket = 0;
}
}
