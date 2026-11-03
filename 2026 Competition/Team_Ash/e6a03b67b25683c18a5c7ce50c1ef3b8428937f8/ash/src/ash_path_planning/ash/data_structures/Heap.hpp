

#pragma once
#include <queue>
#include <vector>

#include <boost/heap/fibonacci_heap.hpp>

#include <ash/common/AshError.hpp>

#include "IHeap.hpp"

namespace ash {

enum class HeapSpecifier
{
    STD,
    BOOST_FIBONACCI
};

namespace internal {

template <class Element, class... Scores>
struct HeapNode
{
    std::tuple<Scores...> scores;
    Element element;

    explicit HeapNode(Element element, Scores... scores)
        : scores(std::move(scores)...)
        , element(std::move(element))
    {}
    HeapNode(Element element, const std::tuple<Scores...>& scores)
        : scores(scores)
        , element(std::move(element)) {};
    bool operator>(const HeapNode& other) const { return scores > other.scores; }
};

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
struct HeapTrait;

template <class Element, class... Scores>
struct HeapTrait<HeapSpecifier::STD, Element, Scores...>
{
    using Node = HeapNode<Element, Scores...>;
    using Type = std::priority_queue<Node, std::vector<Node>, std::greater<Node>>;
};

template <class Element, class... Scores>
struct HeapTrait<HeapSpecifier::BOOST_FIBONACCI, Element, Scores...>
{
    using Node = HeapNode<Element, Scores...>;
    using Type = boost::heap::fibonacci_heap<Node, boost::heap::compare<std::greater<Node>>>;
};

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
using HeapInternalType = typename HeapTrait<HEAP_SPECIFIER, Element, Scores...>::Type;
}

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
class Heap : public IHeap<Element, Scores...>
{
public:
    using ParentPtr = IHeapPtr<Element, Scores...>;

    void push(Element element, const std::tuple<Scores...>& scores) override;
    void push(Element element, Scores... scores) override;
    Element pop(std::tuple<Scores...>& scores) override;
    Element pop(Scores&... scores) override;
    Element pop() override;
    std::tuple<Scores...> getTopScores() const override;
    bool isEmpty() const override;
    size_t getSize() const override;
    void clear() override;

private:
    using HeapNode = internal::HeapNode<Element, Scores...>;
    internal::HeapInternalType<HEAP_SPECIFIER, Element, Scores...> _heap;
};

namespace internal {

template <HeapSpecifier HEAP_SPECIFIER, class Element, class ScoreTuple>
struct HeapFromScoreTupleHelper;

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
struct HeapFromScoreTupleHelper<HEAP_SPECIFIER, Element, std::tuple<Scores...>>
{
    using Type = Heap<HEAP_SPECIFIER, Element, Scores...>;
    using Ptr = IHeapPtr<Element, Scores...>;
};

}

template <class Element, class ScoreTuple>
auto createHeapFromTuple(HeapSpecifier heapSpecifier = HeapSpecifier::STD)
{
    switch (heapSpecifier)
    {
        case HeapSpecifier::STD:
            {
                using Helper =
                    internal::HeapFromScoreTupleHelper<HeapSpecifier::STD, Element, ScoreTuple>;
                return typename Helper::Ptr(std::make_unique<typename Helper::Type>());
            }
        case HeapSpecifier::BOOST_FIBONACCI:
            {
                using Helper = internal::
                    HeapFromScoreTupleHelper<HeapSpecifier::BOOST_FIBONACCI, Element, ScoreTuple>;
                return typename Helper::Ptr(std::make_unique<typename Helper::Type>());
            }
    }
    ASH_TERMINATE_UNLESS(false, "Unknown heap specifier");
}

template <class Element, class... Scores>
IHeapPtr<Element, Scores...> createHeap(HeapSpecifier heapSpecifier = HeapSpecifier::STD)
{
    return createHeapFromTuple<Element, std::tuple<Scores...>>(heapSpecifier);
}

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
void Heap<HEAP_SPECIFIER, Element, Scores...>::push(Element element,
                                                    const std::tuple<Scores...>& scores)
{
    _heap.emplace(std::move(element), scores);
}

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
void Heap<HEAP_SPECIFIER, Element, Scores...>::push(Element element, Scores... scores)
{
    _heap.emplace(std::move(element), scores...);
}

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
Element Heap<HEAP_SPECIFIER, Element, Scores...>::pop(std::tuple<Scores...>& scores)
{
    auto& top = _heap.top();
    scores = top.scores;
    Element element = std::move(top.element);
    _heap.pop();
    return element;
}

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
Element Heap<HEAP_SPECIFIER, Element, Scores...>::pop(Scores&... scores)
{
    auto& top = _heap.top();
    std::tie(scores...) = top.scores;
    Element element = std::move(top.element);
    _heap.pop();
    return element;
}

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
Element Heap<HEAP_SPECIFIER, Element, Scores...>::pop()
{
    auto& top = _heap.top();
    Element element = std::move(top.element);
    _heap.pop();
    return element;
}

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
std::tuple<Scores...> Heap<HEAP_SPECIFIER, Element, Scores...>::getTopScores() const
{
    return _heap.top().scores;
}

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
bool Heap<HEAP_SPECIFIER, Element, Scores...>::isEmpty() const
{
    return _heap.empty();
}

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
size_t Heap<HEAP_SPECIFIER, Element, Scores...>::getSize() const
{
    return _heap.size();
}

template <HeapSpecifier HEAP_SPECIFIER, class Element, class... Scores>
void Heap<HEAP_SPECIFIER, Element, Scores...>::clear()
{
    if constexpr (HEAP_SPECIFIER == HeapSpecifier::STD)
    {
        _heap = {};
    }
    else
    {
        _heap.clear();
    }
}
} // ash
