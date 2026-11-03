#pragma once

namespace ash {

template <class Key, class Value, class Hasher>
LruCache<Key, Value, Hasher>::LruCache(size_t capacity) : _capacity(capacity)
{
    _cache.reserve(capacity * 3 / 2);
}

template <class Key, class Value, class Hasher>
std::optional<Value> LruCache<Key, Value, Hasher>::tryGetConst(const Key& key) const
{
    auto it = _cache.find(key);
    if (it == _cache.end())
    {
        return {};
    }
    return it->second->value;
}

template <class Key, class Value, class Hasher>
std::optional<Value> LruCache<Key, Value, Hasher>::tryGet(const Key& key)
{
    auto it = _cache.find(key);
    if (it == _cache.end())
    {
        return {};
    }
    _sortedData.splice(_sortedData.begin(), _sortedData, it->second);
    return it->second->value;
}

template <class Key, class Value, class Hasher>
void LruCache<Key, Value, Hasher>::emplace(const Key& key, Value value)
{
    auto [it, inserted] = _cache.emplace(key, _sortedData.end());
    if (inserted)
    {
        _sortedData.push_front({key, std::move(value)});
        it->second = _sortedData.begin();
        if (_sortedData.size() > _capacity)
        {
            removeLeastUsed();
        }
    }
    else
    {
        it->second->value = std::move(value);
        _sortedData.splice(_sortedData.begin(), _sortedData, it->second);
    }
}

template <class Key, class Value, class Hasher>
size_t LruCache<Key, Value, Hasher>::capacity() const
{
    return _capacity;
}

template <class Key, class Value, class Hasher>
void LruCache<Key, Value, Hasher>::removeLeastUsed()
{
    _cache.erase(_sortedData.back().key);
    _sortedData.pop_back();
}

}
