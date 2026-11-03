#pragma once
#include <list>
#include <optional>
#include <unordered_map>

namespace ash {

template <class Key, class Value, class Hasher>
class LruCache
{
public:
    LruCache(size_t capacity);
    std::optional<Value> tryGetConst(const Key& key) const;
    std::optional<Value> tryGet(const Key& key);
    void emplace(const Key& key, Value value);
    size_t capacity() const;

private:
    struct Entry
    {
        Key key;
        Value value;
    };

    using List = std::list<Entry>;
    using Cache = std::unordered_map<Key, typename List::iterator, Hasher>;

    void removeLeastUsed();

    size_t _capacity;
    Cache _cache;
    List _sortedData;
};

}

#include "LruCache.ipp"
