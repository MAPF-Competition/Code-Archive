#pragma once

#include "ash/common/AshError.hpp"

using namespace ash;

template <class T>
void HeapPriorityQueue<T>::push(QueuePriority priority, QueuePriority tieBreaker, T element)
{
    _priorityQueue.push({std::move(element), priority, tieBreaker});
}

template <class T>
T HeapPriorityQueue<T>::pop()
{
    ASH_TERMINATE_UNLESS(!_priorityQueue.empty(), "Empty queue");
    T element = std::move(_priorityQueue.top().element);
    _priorityQueue.pop();
    return element;
}

template <class T>
bool HeapPriorityQueue<T>::empty() const
{
    return _priorityQueue.empty();
}

template <class T>
typename HeapPriorityQueue<T>::Size HeapPriorityQueue<T>::size() const
{
    return _priorityQueue.size();
}

template <class T>
void HeapPriorityQueue<T>::clear()
{
    _priorityQueue = {};
}

template <class T>
bool HeapPriorityQueue<T>::Node::operator>(const Node& other) const
{
    if (priority != other.priority)
    {
        return priority > other.priority;
    }

    return tieBreaker > other.tieBreaker;
}
