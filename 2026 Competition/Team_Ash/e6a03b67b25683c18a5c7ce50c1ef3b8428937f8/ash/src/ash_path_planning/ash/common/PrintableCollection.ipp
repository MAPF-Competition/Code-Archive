#pragma once
#include "PrintableCollection.hpp"

namespace ash {

template <class Collection>
PrintableCollection<Collection>::PrintableCollection(const Collection& collection, size_t maxSize)
    : _collection(collection)
    , _maxSize(maxSize)
{}

template <class Collection>
typename PrintableCollection<Collection>::ConstIterator PrintableCollection<Collection>::begin()
    const
{
    return _collection.begin();
}

template <class Collection>
typename PrintableCollection<Collection>::ConstIterator PrintableCollection<Collection>::end() const
{
    return _collection.end();
}

template <class Collection>
size_t PrintableCollection<Collection>::getMaxSize() const
{
    return _maxSize;
}

template <class Collection>
std::ostream& operator<<(std::ostream& out, const PrintableCollection<Collection>& printable)
{
    size_t i = 0;
    out << '[';
    for (const auto& item : printable)
    {
        if (i > 0)
        {
            out << ", ";
        }
        if (i >= printable.getMaxSize())
        {
            out << "...";
            break;
        }
        out << item;
        ++i;
    }
    out << ']';
    return out;
}
}
