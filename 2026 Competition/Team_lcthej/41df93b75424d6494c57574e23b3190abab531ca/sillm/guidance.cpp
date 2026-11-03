#include "guidance.h"

#include <algorithm>
#include <fstream>
#include <queue>
#include <sstream>
#include <utility>

namespace sillm {
namespace {

struct QueueNode {
    double dist;
    int loc;
    bool operator>(const QueueNode& other) const { return dist > other.dist; }
};

std::vector<double> dijkstra(const MapAdapter& map,
                             int target,
                             const std::vector<double>* weights,
                             const std::vector<double>* traffic,
                             double congestion_alpha,
                             std::size_t expansion_budget,
                             bool* budget_exhausted)
{
    if (budget_exhausted) *budget_exhausted = false;
    std::vector<double> dist(map.size(), kInfDistance);
    if (!map.passable(target)) return dist;

    std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> open;
    dist[target] = 0.0;
    open.push({0.0, target});
    std::size_t expansions = 0;

    while (!open.empty())
    {
        const QueueNode cur = open.top();
        open.pop();
        if (cur.dist != dist[cur.loc]) continue;
        if (expansion_budget > 0 && expansions >= expansion_budget)
        {
            if (budget_exhausted) *budget_exhausted = true;
            return {};
        }
        ++expansions;
        for (int next : map.neighbors(cur.loc))
        {
            double step = 1.0;
            if (weights && next >= 0 && next < static_cast<int>(weights->size()))
                step = std::max(1e-6, (*weights)[next]);
            if (traffic && next >= 0 && next < static_cast<int>(traffic->size()))
                step += congestion_alpha * std::max(0.0, (*traffic)[next]);
            const double nd = cur.dist + step;
            if (nd < dist[next])
            {
                dist[next] = nd;
                open.push({nd, next});
            }
        }
    }
    return dist;
}

} // namespace

double GuidanceField::at(int loc) const
{
    if (loc < 0 || loc >= static_cast<int>(distance.size())) return kInfDistance;
    return distance[loc];
}

GuidanceField NullGuidanceProvider::getGuidance(int target, const std::vector<double>*, std::size_t)
{
    GuidanceField field;
    field.requested_mode = GuidanceMode::Unavailable;
    field.effective_mode = GuidanceMode::Unavailable;
    field.target = target;
    field.available = false;
    field.fallback = true;
    field.fallback_reason = "no guidance provider configured";
    return field;
}

BackwardDijkstraGuidance::BackwardDijkstraGuidance(const MapAdapter& map, std::size_t cache_capacity):
    map_(map), capacity_(std::max<std::size_t>(1, cache_capacity))
{
}

GuidanceField BackwardDijkstraGuidance::getGuidance(int target, const std::vector<double>*, std::size_t)
{
    if (const GuidanceField* cached = find(target)) return *cached;
    ++stats_.misses;
    GuidanceField field = compute(target);
    put(target, field);
    return field;
}

GuidanceField BackwardDijkstraGuidance::compute(int target) const
{
    GuidanceField field;
    field.requested_mode = GuidanceMode::BackwardDijkstra;
    field.effective_mode = GuidanceMode::BackwardDijkstra;
    field.target = target;
    field.distance = dijkstra(map_, target, nullptr, nullptr, 0.0, 0, nullptr);
    field.available = !field.distance.empty() && map_.passable(target);
    if (!field.available) field.fallback_reason = "target is not passable or map is invalid";
    return field;
}

const GuidanceField* BackwardDijkstraGuidance::find(int target)
{
    auto it = cache_.find(target);
    if (it == cache_.end()) return nullptr;
    lru_.splice(lru_.begin(), lru_, it->second.it);
    ++stats_.hits;
    return &it->second.field;
}

void BackwardDijkstraGuidance::put(int target, GuidanceField field)
{
    auto it = cache_.find(target);
    if (it != cache_.end())
    {
        it->second.field = std::move(field);
        lru_.splice(lru_.begin(), lru_, it->second.it);
        stats_.size = cache_.size();
        return;
    }
    lru_.push_front(target);
    cache_.emplace(target, CacheEntry{std::move(field), lru_.begin()});
    while (cache_.size() > capacity_)
    {
        int victim = lru_.back();
        lru_.pop_back();
        cache_.erase(victim);
        ++stats_.evictions;
    }
    stats_.size = cache_.size();
}

GuidanceCacheStats BackwardDijkstraGuidance::cacheStats() const
{
    GuidanceCacheStats s = stats_;
    s.size = cache_.size();
    return s;
}

void BackwardDijkstraGuidance::clearCache()
{
    cache_.clear();
    lru_.clear();
    stats_.size = 0;
}

StaticGuidanceProvider::StaticGuidanceProvider(const MapAdapter& map,
                                               std::shared_ptr<GuidanceProvider> fallback,
                                               std::size_t cache_capacity):
    map_(map), fallback_(std::move(fallback)), capacity_(std::max<std::size_t>(1, cache_capacity))
{
}

bool StaticGuidanceProvider::setCellWeights(const std::vector<double>& cell_weights)
{
    if (static_cast<int>(cell_weights.size()) != map_.size()) return false;
    weights_ = cell_weights;
    clearCache();
    return true;
}

bool StaticGuidanceProvider::loadCellWeightsCsv(const std::string& path, std::string* error)
{
    std::ifstream in(path);
    if (!in.is_open())
    {
        if (error) *error = "unable to open static guidance weights: " + path;
        return false;
    }
    std::vector<double> weights;
    std::string token;
    while (std::getline(in, token, ','))
    {
        std::stringstream lines(token);
        std::string item;
        while (std::getline(lines, item))
        {
            if (item.empty()) continue;
            try
            {
                weights.push_back(std::stod(item));
            }
            catch (const std::exception&)
            {
                if (error) *error = "malformed static guidance weight: " + item;
                return false;
            }
        }
    }
    if (!setCellWeights(weights))
    {
        if (error) *error = "static guidance weight count does not match map cells";
        return false;
    }
    return true;
}

GuidanceField StaticGuidanceProvider::getGuidance(int target, const std::vector<double>*, std::size_t)
{
    if (!weights_) return fallbackField(target, "static guidance weights are not available");
    if (const GuidanceField* cached = find(target)) return *cached;
    ++stats_.misses;
    GuidanceField field = computeWeighted(target);
    put(target, field);
    return field;
}

GuidanceField StaticGuidanceProvider::computeWeighted(int target) const
{
    GuidanceField field;
    field.requested_mode = GuidanceMode::Static;
    field.effective_mode = GuidanceMode::Static;
    field.target = target;
    field.distance = dijkstra(map_, target, &(*weights_), nullptr, 0.0, 0, nullptr);
    field.available = !field.distance.empty() && map_.passable(target);
    if (!field.available) field.fallback_reason = "static guidance target is not passable or map is invalid";
    return field;
}

GuidanceField StaticGuidanceProvider::fallbackField(int target, const std::string& reason)
{
    GuidanceField field;
    if (fallback_) field = fallback_->getGuidance(target);
    field.requested_mode = GuidanceMode::Static;
    if (!field.available) field.effective_mode = GuidanceMode::Unavailable;
    field.fallback = true;
    field.fallback_reason = reason;
    return field;
}

const GuidanceField* StaticGuidanceProvider::find(int target)
{
    auto it = cache_.find(target);
    if (it == cache_.end()) return nullptr;
    lru_.splice(lru_.begin(), lru_, it->second.it);
    ++stats_.hits;
    return &it->second.field;
}

void StaticGuidanceProvider::put(int target, GuidanceField field)
{
    auto it = cache_.find(target);
    if (it != cache_.end())
    {
        it->second.field = std::move(field);
        lru_.splice(lru_.begin(), lru_, it->second.it);
        stats_.size = cache_.size();
        return;
    }
    lru_.push_front(target);
    cache_.emplace(target, CacheEntry{std::move(field), lru_.begin()});
    while (cache_.size() > capacity_)
    {
        int victim = lru_.back();
        lru_.pop_back();
        cache_.erase(victim);
        ++stats_.evictions;
    }
    stats_.size = cache_.size();
}

GuidanceCacheStats StaticGuidanceProvider::cacheStats() const
{
    GuidanceCacheStats s = stats_;
    s.size = cache_.size();
    return s;
}

void StaticGuidanceProvider::clearCache()
{
    cache_.clear();
    lru_.clear();
    stats_.size = 0;
}

DynamicGuidanceProvider::DynamicGuidanceProvider(const MapAdapter& map,
                                                 std::shared_ptr<GuidanceProvider> fallback,
                                                 std::size_t cache_capacity):
    map_(map), fallback_(std::move(fallback)), capacity_(std::max<std::size_t>(1, cache_capacity))
{
}

void DynamicGuidanceProvider::updateTraffic(const std::vector<double>& traffic)
{
    traffic_ = traffic;
    ++traffic_epoch_;
    clearCache();
}

GuidanceField DynamicGuidanceProvider::getGuidance(int target,
                                                   const std::vector<double>* traffic,
                                                   std::size_t expansion_budget)
{
    const std::vector<double>* active_traffic = traffic ? traffic : (traffic_.empty() ? nullptr : &traffic_);
    if (!active_traffic || static_cast<int>(active_traffic->size()) != map_.size())
        return fallbackField(target, "dynamic guidance traffic vector is missing or size-mismatched");

    const std::string key = makeKey(target);
    if (!traffic && (active_traffic == &traffic_))
    {
        if (const GuidanceField* cached = find(key)) return *cached;
    }
    ++stats_.misses;
    GuidanceField field = computeDynamic(target, *active_traffic, expansion_budget);
    if (field.fallback)
        return field;
    if (!traffic) put(key, field);
    return field;
}

GuidanceField DynamicGuidanceProvider::computeDynamic(int target,
                                                      const std::vector<double>& traffic,
                                                      std::size_t expansion_budget) const
{
    bool budget_exhausted = false;
    std::vector<double> dist = dijkstra(map_, target, nullptr, &traffic, congestion_alpha_, expansion_budget, &budget_exhausted);
    if (budget_exhausted)
        return const_cast<DynamicGuidanceProvider*>(this)->fallbackField(target, "dynamic guidance expansion budget exhausted");

    GuidanceField field;
    field.requested_mode = GuidanceMode::Dynamic;
    field.effective_mode = GuidanceMode::Dynamic;
    field.target = target;
    field.distance = std::move(dist);
    field.available = !field.distance.empty() && map_.passable(target);
    if (!field.available) field.fallback_reason = "dynamic guidance target is not passable or map is invalid";
    return field;
}

GuidanceField DynamicGuidanceProvider::fallbackField(int target, const std::string& reason)
{
    GuidanceField field;
    if (fallback_) field = fallback_->getGuidance(target);
    field.requested_mode = GuidanceMode::Dynamic;
    if (!field.available) field.effective_mode = GuidanceMode::Unavailable;
    field.fallback = true;
    field.fallback_reason = reason;
    return field;
}

std::string DynamicGuidanceProvider::makeKey(int target) const
{
    return std::to_string(target) + "@" + std::to_string(traffic_epoch_);
}

const GuidanceField* DynamicGuidanceProvider::find(const std::string& key)
{
    auto it = cache_.find(key);
    if (it == cache_.end()) return nullptr;
    lru_.splice(lru_.begin(), lru_, it->second.it);
    ++stats_.hits;
    return &it->second.field;
}

void DynamicGuidanceProvider::put(const std::string& key, GuidanceField field)
{
    auto it = cache_.find(key);
    if (it != cache_.end())
    {
        it->second.field = std::move(field);
        lru_.splice(lru_.begin(), lru_, it->second.it);
        stats_.size = cache_.size();
        return;
    }
    lru_.push_front(key);
    cache_.emplace(key, CacheEntry{std::move(field), lru_.begin()});
    while (cache_.size() > capacity_)
    {
        std::string victim = lru_.back();
        lru_.pop_back();
        cache_.erase(victim);
        ++stats_.evictions;
    }
    stats_.size = cache_.size();
}

GuidanceCacheStats DynamicGuidanceProvider::cacheStats() const
{
    GuidanceCacheStats s = stats_;
    s.size = cache_.size();
    return s;
}

void DynamicGuidanceProvider::clearCache()
{
    cache_.clear();
    lru_.clear();
    stats_.size = 0;
}

} // namespace sillm
