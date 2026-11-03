// atlas::RouteCache -- persistent single-agent route cache (defect D2 recovery;
// A4_A5_CORRECTNESS_RECOVERY §4.6). Framework-free: standard library plus atlas
// headers only. The compute-through template lives inline in route_cache.h; the
// non-template members are defined here so a module may keep its logic in a .cpp
// (IMPLEMENTATION_PLAN 3.2) while every unit test links this object.
#include "route/route_cache.h"

#include <utility>

namespace atlas {

const Route* RouteCache::find(const RouteKey& key) {
    const auto it = entries_.find(key);
    if (it == entries_.end()) {
        misses_.add(1);  // a cold key: the caller must recompute
        return nullptr;
    }
    hits_.add(1);
    return &it->second;
}

void RouteCache::insert(const RouteKey& key, Route route) {
    // insert_or_assign overwrites any stale value for this key with the freshly
    // computed route. Storing is not a lookup, so no hit/miss counter changes.
    entries_.insert_or_assign(key, std::move(route));
}

bool RouteCache::invalidate(const RouteKey& key) {
    const auto it = entries_.find(key);
    if (it == entries_.end()) {
        return false;  // nothing dropped -> nothing counted
    }
    entries_.erase(it);
    invalidations_.add(1);
    return true;
}

std::size_t RouteCache::invalidate_goal(int goal_cell) {
    std::size_t removed = 0;
    for (auto it = entries_.begin(); it != entries_.end();) {
        if (it->first.goal_cell == goal_cell) {
            it = entries_.erase(it);
            ++removed;
        } else {
            ++it;
        }
    }
    if (removed > 0) {
        invalidations_.add(static_cast<long long>(removed));
    }
    return removed;
}

std::size_t RouteCache::invalidate_all() {
    const std::size_t removed = entries_.size();
    entries_.clear();
    if (removed > 0) {
        invalidations_.add(static_cast<long long>(removed));
    }
    return removed;
}

bool RouteCache::contains(const RouteKey& key) const {
    return entries_.find(key) != entries_.end();
}

const Route* RouteCache::peek(const RouteKey& key) const {
    const auto it = entries_.find(key);
    return it == entries_.end() ? nullptr : &it->second;
}

std::size_t RouteCache::size() const { return entries_.size(); }

bool RouteCache::empty() const { return entries_.empty(); }

long long RouteCache::hit_count() const {
    return static_cast<long long>(hits_.value());
}

long long RouteCache::miss_count() const {
    return static_cast<long long>(misses_.value());
}

long long RouteCache::invalidation_count() const {
    return static_cast<long long>(invalidations_.value());
}

}  // namespace atlas
