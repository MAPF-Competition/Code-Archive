#pragma once

#include <queue>

#include "IPriorityQueue.hpp"

namespace ash {
template <class T>
class HeapPriorityQueue : public IPriorityQueue<T>
{
public:
    using QueuePriority = unsigned;
    using Size = unsigned;

    void push(QueuePriority priority, QueuePriority tieBreaker, T element) override;
    T pop() override;
    bool empty() const override;
    Size size() const override;
    void clear() override;

private:
    struct Node
    {
        T element;
        unsigned priority;
        unsigned tieBreaker;

        bool operator>(const Node& other) const;
    };

    using PriorityQueue = std::priority_queue<Node, std::vector<Node>, std::greater<Node>>;

    PriorityQueue _priorityQueue;
};
} // ash

#include "HeapPriorityQueue.ipp"
