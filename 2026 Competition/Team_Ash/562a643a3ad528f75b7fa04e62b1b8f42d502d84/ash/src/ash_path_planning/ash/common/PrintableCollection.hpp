#pragma once
#include <limits>
#include <ostream>

namespace ash {

template <class Collection>
class PrintableCollection
{
public:
    using ConstIterator = typename Collection::const_iterator;

    PrintableCollection(const Collection& collection,
                        size_t maxSize = std::numeric_limits<size_t>::max());
    ConstIterator begin() const;
    ConstIterator end() const;
    size_t getMaxSize() const;

private:
    const Collection& _collection;
    size_t _maxSize;
};

template <class Collection>
std::ostream& operator<<(std::ostream& out, const PrintableCollection<Collection>& printable);

}

#include "PrintableCollection.ipp"
