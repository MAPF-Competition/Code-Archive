#include "SchedulerTaskSpatialIndex.h"

#include <algorithm>
#include <cmath>
#include <queue>

namespace
{
    using Clock = std::chrono::steady_clock;
}

void SchedulerTaskSpatialIndex::initialize(int rows, int cols, int bucket_size)
{
    clear();
    rows_ = std::max(0, rows);
    cols_ = std::max(0, cols);
    bucket_size_ = std::max(1, bucket_size);
    bucket_rows_ = rows_ > 0 ? (rows_ + bucket_size_ - 1) / bucket_size_ : 0;
    bucket_cols_ = cols_ > 0 ? (cols_ + bucket_size_ - 1) / bucket_size_ : 0;
    buckets_.resize((size_t)bucket_rows_ * bucket_cols_);
}

void SchedulerTaskSpatialIndex::clear()
{
    rows_ = 0;
    cols_ = 0;
    bucket_rows_ = 0;
    bucket_cols_ = 0;
    buckets_.clear();
    slot_of_task_.clear();
}

int SchedulerTaskSpatialIndex::bucket_of_location(int location) const
{
    if (location < 0 || cols_ <= 0 || location >= rows_ * cols_)
        return -1;
    int row = location / cols_;
    int col = location % cols_;
    return (row / bucket_size_) * bucket_cols_ + col / bucket_size_;
}

bool SchedulerTaskSpatialIndex::insert(int task_id, int pickup_location)
{
    if (slot_of_task_.find(task_id) != slot_of_task_.end())
        return false;
    int bucket = bucket_of_location(pickup_location);
    if (bucket < 0 || bucket >= (int)buckets_.size())
        return false;
    std::vector<Entry> & values = buckets_[bucket];
    Slot slot;
    slot.bucket = bucket;
    slot.offset = (int)values.size();
    values.push_back(Entry{task_id, pickup_location});
    slot_of_task_.emplace(task_id, slot);
    return true;
}

bool SchedulerTaskSpatialIndex::erase(int task_id)
{
    auto it = slot_of_task_.find(task_id);
    if (it == slot_of_task_.end())
        return false;
    const Slot slot = it->second;
    std::vector<Entry> & values = buckets_[slot.bucket];
    const Entry moved = values.back();
    values[slot.offset] = moved;
    values.pop_back();
    if (moved.task_id != task_id)
        slot_of_task_.at(moved.task_id).offset = slot.offset;
    slot_of_task_.erase(it);
    return true;
}

bool SchedulerTaskSpatialIndex::contains(int task_id) const
{
    return slot_of_task_.find(task_id) != slot_of_task_.end();
}

std::vector<int> SchedulerTaskSpatialIndex::gather_nearest(
    int agent_location,
    int wanted,
    const std::unordered_set<int> & active_tasks,
    const Clock::time_point & deadline,
    GatherStats * stats) const
{
    std::vector<int> result;
    if (wanted <= 0 || active_tasks.empty() || buckets_.empty()
        || agent_location < 0 || agent_location >= rows_ * cols_)
        return result;

    wanted = std::min(wanted, (int)active_tasks.size());
    typedef std::pair<int, int> DistanceTask;
    std::priority_queue<DistanceTask> nearest;

    const int agent_row = agent_location / cols_;
    const int agent_col = agent_location % cols_;
    const int center_row = agent_row / bucket_size_;
    const int center_col = agent_col / bucket_size_;
    int checks = 0;

    auto scan_bucket = [&](int bucket_row, int bucket_col) -> bool
    {
        if (bucket_row < 0 || bucket_row >= bucket_rows_
            || bucket_col < 0 || bucket_col >= bucket_cols_)
            return true;
        if (stats != nullptr)
            ++stats->buckets_scanned;
        const std::vector<Entry> & values = buckets_[(size_t)bucket_row * bucket_cols_ + bucket_col];
        for (const Entry & entry : values)
        {
            if (((++checks) & 255) == 0 && Clock::now() >= deadline)
                return false;
            if (active_tasks.find(entry.task_id) == active_tasks.end())
                continue; // defensive: index and availability are separate contracts
            if (stats != nullptr)
                ++stats->tasks_scanned;
            auto slot_it = slot_of_task_.find(entry.task_id);
            if (slot_it == slot_of_task_.end())
                continue;
            int distance = std::abs(entry.pickup / cols_ - agent_row)
                         + std::abs(entry.pickup % cols_ - agent_col);
            DistanceTask item(distance, entry.task_id);
            if ((int)nearest.size() < wanted)
                nearest.push(item);
            else if (item < nearest.top())
            {
                nearest.pop();
                nearest.push(item);
            }
        }
        return true;
    };

    for (int radius = 0;; ++radius)
    {
        int rlo = center_row - radius, rhi = center_row + radius;
        int clo = center_col - radius, chi = center_col + radius;
        bool ok = true;
        if (radius == 0)
            ok = scan_bucket(center_row, center_col);
        else
        {
            for (int c = std::max(0, clo); ok && c <= std::min(bucket_cols_ - 1, chi); ++c)
            {
                if (rlo >= 0) ok = scan_bucket(rlo, c);
                if (ok && rhi < bucket_rows_) ok = scan_bucket(rhi, c);
            }
            for (int r = std::max(0, rlo + 1); ok && r <= std::min(bucket_rows_ - 1, rhi - 1); ++r)
            {
                if (clo >= 0) ok = scan_bucket(r, clo);
                if (ok && chi < bucket_cols_) ok = scan_bucket(r, chi);
            }
        }
        if (!ok || Clock::now() >= deadline)
            break;
        // Any pickup in the next ring is at least radius*bucket_size+1 away
        // along one axis. Once even the current worst retained task beats that
        // lower bound, no unseen ring can enter the geometric top-K.
        if ((int)nearest.size() >= wanted
            && radius * bucket_size_ + 1 > nearest.top().first)
            break;
        if (rlo < 0 && clo < 0 && rhi >= bucket_rows_ && chi >= bucket_cols_)
            break;
    }

    result.reserve(nearest.size());
    while (!nearest.empty())
    {
        result.push_back(nearest.top().second);
        nearest.pop();
    }
    std::reverse(result.begin(), result.end());
    return result;
}

long long SchedulerTaskSpatialIndex::entry_capacity() const
{
    long long capacity = 0;
    for (const std::vector<Entry> & bucket : buckets_)
        capacity += (long long)bucket.capacity();
    return capacity;
}

long long SchedulerTaskSpatialIndex::approximate_bytes() const
{
    // unordered_map node overhead is implementation-dependent; two pointers
    // plus key/value gives a useful stable estimate for A/B telemetry.
    const long long bucket_bytes = (long long)buckets_.capacity() * sizeof(std::vector<int>)
                                 + entry_capacity() * sizeof(Entry);
    const long long slot_bytes = (long long)slot_of_task_.size()
                               * (sizeof(int) * 3 + sizeof(void*) * 2);
    return bucket_bytes + slot_bytes;
}
