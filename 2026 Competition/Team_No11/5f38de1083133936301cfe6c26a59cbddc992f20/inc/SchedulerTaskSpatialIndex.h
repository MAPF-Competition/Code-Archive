#pragma once

#include <chrono>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// Mutable spatial index over currently available task pickup locations.
//
// Each task lives in exactly one coarse grid bucket. Removal is O(1) through
// a task -> (bucket, slot) table and swap-remove, so completed task history
// never accumulates in the hot-path bucket scans. The index only proposes a
// geometric candidate set; the scheduler still evaluates its real objective
// (distance, task tail and optional penalties) before matching.
class SchedulerTaskSpatialIndex
{
public:
    struct GatherStats
    {
        int buckets_scanned = 0;
        int tasks_scanned = 0;
    };

    void initialize(int rows, int cols, int bucket_size);
    void clear();

    bool insert(int task_id, int pickup_location);
    bool erase(int task_id);
    bool contains(int task_id) const;

    std::vector<int> gather_nearest(
        int agent_location,
        int wanted,
        const std::unordered_set<int> & active_tasks,
        const std::chrono::steady_clock::time_point & deadline,
        GatherStats * stats = nullptr) const;

    int size() const { return (int)slot_of_task_.size(); }
    int bucket_size() const { return bucket_size_; }
    int bucket_count() const { return (int)buckets_.size(); }
    long long entry_capacity() const;
    long long approximate_bytes() const;

private:
    struct Entry
    {
        int task_id = -1;
        int pickup = -1;
    };

    struct Slot
    {
        int bucket = -1;
        int offset = -1;
    };

    int rows_ = 0;
    int cols_ = 0;
    int bucket_size_ = 12;
    int bucket_rows_ = 0;
    int bucket_cols_ = 0;
    std::vector<std::vector<Entry>> buckets_;
    std::unordered_map<int, Slot> slot_of_task_;

    int bucket_of_location(int location) const;
};
