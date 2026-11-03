#pragma once
#include <cstddef>
#include <memory>

namespace ash {

template <class Element, class... Scores>
class IHeap
{
public:
    virtual void push(Element element, const std::tuple<Scores...>& scores) = 0;
    virtual void push(Element element, Scores... scores) = 0;
    virtual Element pop(std::tuple<Scores...>& scores) = 0;
    virtual Element pop(Scores&... scores) = 0;
    virtual Element pop() = 0;
    virtual std::tuple<Scores...> getTopScores() const = 0;
    virtual bool isEmpty() const = 0;
    virtual size_t getSize() const = 0;
    virtual void clear() = 0;
    virtual ~IHeap() = default;
};

template <class Element, class... Scores>
using IHeapPtr = std::unique_ptr<IHeap<Element, Scores...>>;

} // ash
