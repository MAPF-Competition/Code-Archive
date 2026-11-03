#pragma once

#include <cstddef>
#include <list>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "map_adapter.h"
#include "types.h"

namespace sillm {

struct GuidanceField {
    GuidanceMode requested_mode = GuidanceMode::Unavailable;
    GuidanceMode effective_mode = GuidanceMode::Unavailable;
    int target = -1;
    std::vector<double> distance;
    bool available = false;
    bool fallback = false;
    std::string fallback_reason;

    double at(int loc) const;
};

struct GuidanceCacheStats {
    std::size_t hits = 0;
    std::size_t misses = 0;
    std::size_t evictions = 0;
    std::size_t size = 0;
};

class GuidanceProvider {
public:
    virtual ~GuidanceProvider() = default;
    virtual GuidanceField getGuidance(int target,
                                      const std::vector<double>* traffic = nullptr,
                                      std::size_t expansion_budget = 0) = 0;
    virtual GuidanceMode mode() const = 0;
    virtual GuidanceCacheStats cacheStats() const { return {}; }
    virtual void clearCache() {}
};

class NullGuidanceProvider final : public GuidanceProvider {
public:
    GuidanceField getGuidance(int target,
                              const std::vector<double>* traffic = nullptr,
                              std::size_t expansion_budget = 0) override;
    GuidanceMode mode() const override { return GuidanceMode::Unavailable; }
};

class BackwardDijkstraGuidance final : public GuidanceProvider {
public:
    explicit BackwardDijkstraGuidance(const MapAdapter& map, std::size_t cache_capacity = 64);

    GuidanceField getGuidance(int target,
                              const std::vector<double>* traffic = nullptr,
                              std::size_t expansion_budget = 0) override;
    GuidanceMode mode() const override { return GuidanceMode::BackwardDijkstra; }
    GuidanceCacheStats cacheStats() const override;
    void clearCache() override;

private:
    GuidanceField compute(int target) const;
    void put(int target, GuidanceField field);
    const GuidanceField* find(int target);

    const MapAdapter& map_;
    std::size_t capacity_ = 64;
    std::list<int> lru_;
    struct CacheEntry {
        GuidanceField field;
        std::list<int>::iterator it;
    };
    std::unordered_map<int, CacheEntry> cache_;
    mutable GuidanceCacheStats stats_;
};

class StaticGuidanceProvider final : public GuidanceProvider {
public:
    StaticGuidanceProvider(const MapAdapter& map,
                           std::shared_ptr<GuidanceProvider> fallback,
                           std::size_t cache_capacity = 64);

    bool setCellWeights(const std::vector<double>& cell_weights);
    bool loadCellWeightsCsv(const std::string& path, std::string* error = nullptr);
    bool hasStaticWeights() const { return weights_.has_value(); }

    GuidanceField getGuidance(int target,
                              const std::vector<double>* traffic = nullptr,
                              std::size_t expansion_budget = 0) override;
    GuidanceMode mode() const override { return GuidanceMode::Static; }
    GuidanceCacheStats cacheStats() const override;
    void clearCache() override;

private:
    GuidanceField computeWeighted(int target) const;
    GuidanceField fallbackField(int target, const std::string& reason);
    void put(int target, GuidanceField field);
    const GuidanceField* find(int target);

    const MapAdapter& map_;
    std::shared_ptr<GuidanceProvider> fallback_;
    std::optional<std::vector<double>> weights_;
    std::size_t capacity_ = 64;
    std::list<int> lru_;
    struct CacheEntry {
        GuidanceField field;
        std::list<int>::iterator it;
    };
    std::unordered_map<int, CacheEntry> cache_;
    mutable GuidanceCacheStats stats_;
};

class DynamicGuidanceProvider final : public GuidanceProvider {
public:
    DynamicGuidanceProvider(const MapAdapter& map,
                            std::shared_ptr<GuidanceProvider> fallback,
                            std::size_t cache_capacity = 32);

    void updateTraffic(const std::vector<double>& traffic);
    void setCongestionAlpha(double alpha) { congestion_alpha_ = alpha; }

    GuidanceField getGuidance(int target,
                              const std::vector<double>* traffic = nullptr,
                              std::size_t expansion_budget = 0) override;
    GuidanceMode mode() const override { return GuidanceMode::Dynamic; }
    GuidanceCacheStats cacheStats() const override;
    void clearCache() override;

private:
    GuidanceField computeDynamic(int target, const std::vector<double>& traffic, std::size_t expansion_budget) const;
    GuidanceField fallbackField(int target, const std::string& reason);
    std::string makeKey(int target) const;
    void put(const std::string& key, GuidanceField field);
    const GuidanceField* find(const std::string& key);

    const MapAdapter& map_;
    std::shared_ptr<GuidanceProvider> fallback_;
    std::vector<double> traffic_;
    std::size_t traffic_epoch_ = 0;
    double congestion_alpha_ = 1.0;
    std::size_t capacity_ = 32;
    std::list<std::string> lru_;
    struct CacheEntry {
        GuidanceField field;
        std::list<std::string>::iterator it;
    };
    std::unordered_map<std::string, CacheEntry> cache_;
    mutable GuidanceCacheStats stats_;
};

} // namespace sillm
