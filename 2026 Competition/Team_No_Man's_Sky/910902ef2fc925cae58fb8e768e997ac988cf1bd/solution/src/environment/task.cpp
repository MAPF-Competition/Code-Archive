#include <environment/task.hpp>

#include <environment/map.hpp>
#include <utils/assert.hpp>
#include <utils/tools.hpp>


namespace straple {

bool TaskPool::contains(uint32_t task_id) const {
    return pool.contains(task_id);
}

Task &TaskPool::at(uint32_t task_id) {
    ASSERT(pool.contains(task_id), 210, "no contains");
    return pool.at(task_id);
}

const Task &TaskPool::at(uint32_t task_id) const {
    ASSERT(pool.contains(task_id), 211, "no contains");
    return pool.at(task_id);
}

void TaskPool::insert(const Task &task) {
    ASSERT(!pool.contains(task.task_id), 212, "already contains");
    pool.emplace(task.task_id, task);
}

void TaskPool::erase(uint32_t task_id) {
    ASSERT(pool.contains(task_id), 213, "no contains");
    pool.erase(task_id);
}

[[nodiscard]] uint32_t TaskPool::size() const {
    return pool.size();
}

std::unordered_map<uint32_t, Task>::iterator TaskPool::begin() {
    return pool.begin();
}

std::unordered_map<uint32_t, Task>::iterator TaskPool::end() {
    return pool.end();
}

std::unordered_map<uint32_t, Task>::const_iterator TaskPool::begin() const {
    return pool.begin();
}

std::unordered_map<uint32_t, Task>::const_iterator TaskPool::end() const {
    return pool.end();
}

uint32_t TaskPool::gen_const_next_task(uint32_t r, uint32_t agents_num) {
    if (task_counter.size() <= r) {
        task_counter.resize(agents_num);
    }
    Task task{next_task, static_cast<uint32_t>(-1), task_targets[(task_counter[r] * static_cast<uint64_t>(agents_num) + r) % task_targets.size()]};
    task.targets.resize(1);
    task_counter[r]++;
    next_task++;
    insert(task);
    return task.task_id;
}

std::istream &operator>>(std::istream &input, TaskPool &pool) {
    ASSERT(input, 214, "invalid input");
    std::string line;
    std::getline(input, line);
    ASSERT(line == "targets", 215, "invalid header");
    while (std::getline(input, line)) {
        auto strs = split(line, ',');
        pool.task_targets.emplace_back();
        for (auto &s: strs) {
            const uint32_t pos = std::stoll(s) + 1;
            pool.task_targets.back().push_back(pos);
            ASSERT(get_map().is_free(pos), 216, "is not free");
        }
    }
    return input;
}

} // namespace straple
