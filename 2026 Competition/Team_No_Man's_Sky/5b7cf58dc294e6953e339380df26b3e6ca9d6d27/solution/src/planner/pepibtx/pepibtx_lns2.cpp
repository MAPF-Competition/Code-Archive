#include <planner/pepibtx/pepibtx_lns2.hpp>

#include <environment/graph.hpp>
#include <planner/epibt/operations.hpp>
#include <planner/epibt/operations_map.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>
#include <utils/time.hpp>
#include <utils/tools.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>


namespace straple {

namespace {

[[nodiscard]] bool env_flag(const char *name) {
    const char *p = std::getenv(name);
    return (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
}

[[nodiscard]] bool lns_strict_consider() {
    static const bool v = env_flag("LORR_LNS_STRICT_CONSIDER");
    return v;
}

[[nodiscard]] bool lns_priority_gate() {
    static const bool v = env_flag("LORR_LNS_PRIORITY_GATE");
    return v;
}

[[nodiscard]] bool stats_enabled() {
    static const bool v = env_flag("LORR_PEPIBTX_LNS2_STATS");
    return v;
}

[[nodiscard]] bool verify_enabled() {
    static const bool v = env_flag("LORR_PEPIBTX_LNS2_VERIFY");
    return v;
}

// Порог (ms) на остаток budget'а после master EPIBTX::solve(), ниже которого
// worker-фаза пропускается: спавн потоков на крохотном остатке не окупается.
[[nodiscard]] int64_t min_worker_budget_ms() {
    static const int64_t value = []() {
        int64_t parsed_value = 5;
        const char *p = std::getenv("LORR_PEPIBTX_LNS2_MIN_BUDGET_MS");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const long parsed = std::strtol(p, &end_ptr, 10);
            if (end_ptr != p && parsed >= 0) {
                parsed_value = static_cast<int64_t>(parsed);
            }
        }
        return parsed_value;
    }();
    return value;
}

[[nodiscard]] constexpr uint64_t make_slot_key(uint32_t kind, uint64_t linear_index) {
    return (linear_index << 2) | kind;
}

[[nodiscard]] constexpr uint32_t slot_key_kind(uint64_t key) {
    return static_cast<uint32_t>(key & 3);
}

[[nodiscard]] constexpr uint64_t slot_key_linear(uint64_t key) {
    return key >> 2;
}

} // namespace

PEPIBTX_LNS2::ChainOverlay::ChainOverlay() : table_(kCapacity) {
    touched_.reserve(kMaxTouched);
}

void PEPIBTX_LNS2::ChainOverlay::begin_chain() {
    epoch_++;
    touched_.clear();
    overflowed_ = false;
}

bool PEPIBTX_LNS2::ChainOverlay::overflowed() const {
    return overflowed_;
}

template<typename BaseLoader_t>
PEPIBTX_LNS2::ChainOverlay::Entry *PEPIBTX_LNS2::ChainOverlay::touch(uint64_t key,
                                                                       BaseLoader_t &&base_loader) {
    if (overflowed_) {
        return nullptr;
    }
    uint32_t index = static_cast<uint32_t>((key * 0x9E3779B97F4A7C15ULL) >> 32) & (kCapacity - 1);
    while (true) {
        Entry &entry = table_[index];
        if (entry.epoch == epoch_) {
            if (entry.key == key) {
                return &entry;
            }
            index = (index + 1) & (kCapacity - 1);
            continue;
        }
        if (touched_.size() >= kMaxTouched) {
            overflowed_ = true;
            return nullptr;
        }
        entry.key = key;
        entry.epoch = epoch_;
        entry.base_value = base_loader();
        entry.cur_value = entry.base_value;
        touched_.push_back(index);
        return &entry;
    }
}

const std::vector<uint32_t> &PEPIBTX_LNS2::ChainOverlay::touched_indices() const {
    return touched_;
}

const PEPIBTX_LNS2::ChainOverlay::Entry &PEPIBTX_LNS2::ChainOverlay::entry_at(uint32_t index) const {
    return table_[index];
}

uint32_t PEPIBTX_LNS2::shared_slot_load(uint32_t kind, uint64_t linear_index) const {
    if (kind == kSlotKindPos) {
        return std::atomic_ref<uint32_t>(shared_used_pos_[linear_index]).load(std::memory_order_relaxed);
    }
    if (kind == kSlotKindEdge) {
        return std::atomic_ref<uint32_t>(shared_used_edge_[linear_index]).load(std::memory_order_relaxed);
    }
    return std::atomic_ref<uint32_t>(shared_desires_[linear_index]).load(std::memory_order_relaxed);
}

uint32_t PEPIBTX_LNS2::chain_slot_load(WorkerContext &ctx, uint32_t kind, uint64_t linear_index) {
    const uint64_t key = make_slot_key(kind, linear_index);
    ChainOverlay::Entry *entry = ctx.overlay.touch(key, [&]() {
        return shared_slot_load(kind, linear_index);
    });
    if (entry == nullptr) {
        return shared_slot_load(kind, linear_index);
    }
    return entry->cur_value;
}

bool PEPIBTX_LNS2::chain_slot_store(WorkerContext &ctx, uint32_t kind, uint64_t linear_index,
                                     uint32_t expected_value, uint32_t new_value) {
    const uint64_t key = make_slot_key(kind, linear_index);
    ChainOverlay::Entry *entry = ctx.overlay.touch(key, [&]() {
        return shared_slot_load(kind, linear_index);
    });
    if (entry == nullptr) {
        return false;
    }
    if (entry->cur_value != expected_value) {
        // Ожидаемая optimistic-гонка, НЕ инвариант: overlay мог запинить
        // pre-commit значение слота (probe до чужого commit'а), а агент
        // после claim читается уже в post-commit состоянии. Такая цепочка
        // выбрасывается; на commit её всё равно срезала бы валидация.
        ctx.stale_aborts++;
        return false;
    }
    entry->cur_value = new_value;
    return true;
}

uint32_t PEPIBTX_LNS2::chain_load_desires(WorkerContext &ctx, uint32_t r) {
    return chain_slot_load(ctx, kSlotKindDesires, r);
}

bool PEPIBTX_LNS2::chain_store_desires(WorkerContext &ctx, uint32_t r, uint32_t desired) {
    const uint64_t key = make_slot_key(kSlotKindDesires, r);
    ChainOverlay::Entry *entry = ctx.overlay.touch(key, [&]() {
        return shared_slot_load(kSlotKindDesires, r);
    });
    if (entry == nullptr) {
        return false;
    }
    entry->cur_value = desired;
    return true;
}

uint32_t PEPIBTX_LNS2::chain_get_used(WorkerContext &ctx, uint32_t r) {
    uint32_t answer = static_cast<uint32_t>(-1);

    const uint32_t desired = chain_load_desires(ctx, r);
    const auto &op = get_operations()[desired];
    const auto &nodes_path = op_nodes_path(r, desired);
    const auto &poses_path = op_poses_path(r, desired);

    uint32_t prev_node = robots[r].node;

    for (uint32_t depth = 0; depth < get_config().planner.epibt.depth; depth++) {
        const uint32_t to_pos = poses_path[depth];
        const uint32_t to_node = nodes_path[depth];

        if (to_pos != 0) {
            const uint64_t pos_linear = static_cast<uint64_t>(to_pos) * used_pos_cols_ + depth;
            const uint32_t other = chain_slot_load(ctx, kSlotKindPos, pos_linear);
            if (other != static_cast<uint32_t>(-1)) {
                if (answer == static_cast<uint32_t>(-1)) {
                    answer = other;
                } else if (answer != other) {
                    return static_cast<uint32_t>(-2);
                }
            }
        }

        if (op[depth] == ActionType::FORWARD) {
            const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id: dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                const uint64_t edge_linear = static_cast<uint64_t>(edge_id) * used_edge_cols_ + depth;
                const uint32_t other = chain_slot_load(ctx, kSlotKindEdge, edge_linear);
                if (other != static_cast<uint32_t>(-1)) {
                    if (answer == static_cast<uint32_t>(-1)) {
                        answer = other;
                    } else if (answer != other) {
                        return static_cast<uint32_t>(-2);
                    }
                }
            }
        }

        prev_node = to_node;
    }
    return answer;
}

bool PEPIBTX_LNS2::chain_add_path(WorkerContext &ctx, uint32_t r) {
    const uint32_t desired = chain_load_desires(ctx, r);
    ASSERT(r < robots.size(), 312, "invalid r");
    ASSERT(desired < get_operations().size(), 313, "invalid desired");

    const auto &op = get_operations()[desired];
    const auto &nodes_path = op_nodes_path(r, desired);
    const auto &poses_path = op_poses_path(r, desired);

    uint32_t prev_node = robots[r].node;

    for (uint32_t depth = 0; depth < get_config().planner.epibt.depth; depth++) {
        const uint32_t to_pos = poses_path[depth];
        const uint32_t to_node = nodes_path[depth];
        if (to_pos == 0) {
            prev_node = to_node;
            continue;
        }
        const uint64_t pos_linear = static_cast<uint64_t>(to_pos) * used_pos_cols_ + depth;
        if (!chain_slot_store(ctx, kSlotKindPos, pos_linear, static_cast<uint32_t>(-1), r)) {
            return false;
        }

        if (op[depth] == ActionType::FORWARD) {
            const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id: dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                const uint64_t edge_linear = static_cast<uint64_t>(edge_id) * used_edge_cols_ + depth;
                if (!chain_slot_store(ctx, kSlotKindEdge, edge_linear, static_cast<uint32_t>(-1), r)) {
                    return false;
                }
            }
        }

        prev_node = to_node;
    }

    const int64_t score_diff = smart_dist_dp[r][0] - smart_dist_dp[r][desired];
    ctx.score_delta += static_cast<double>(score_diff) * robot_power[r];
    return true;
}

bool PEPIBTX_LNS2::chain_remove_path(WorkerContext &ctx, uint32_t r) {
    const uint32_t desired = chain_load_desires(ctx, r);
    ASSERT(r < robots.size(), 318, "invalid r");
    ASSERT(desired < get_operations().size(), 319, "invalid desired");

    const auto &op = get_operations()[desired];
    const auto &nodes_path = op_nodes_path(r, desired);
    const auto &poses_path = op_poses_path(r, desired);

    uint32_t prev_node = robots[r].node;

    for (uint32_t depth = 0; depth < get_config().planner.epibt.depth; depth++) {
        const uint32_t to_pos = poses_path[depth];
        const uint32_t to_node = nodes_path[depth];
        if (to_pos == 0) {
            prev_node = to_node;
            continue;
        }
        const uint64_t pos_linear = static_cast<uint64_t>(to_pos) * used_pos_cols_ + depth;
        if (!chain_slot_store(ctx, kSlotKindPos, pos_linear, r, static_cast<uint32_t>(-1))) {
            return false;
        }

        if (op[depth] == ActionType::FORWARD) {
            const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id: dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                const uint64_t edge_linear = static_cast<uint64_t>(edge_id) * used_edge_cols_ + depth;
                if (!chain_slot_store(ctx, kSlotKindEdge, edge_linear, r, static_cast<uint32_t>(-1))) {
                    return false;
                }
            }
        }

        prev_node = to_node;
    }

    const int64_t score_diff = smart_dist_dp[r][0] - smart_dist_dp[r][desired];
    ctx.score_delta -= static_cast<double>(score_diff) * robot_power[r];
    return true;
}

bool PEPIBTX_LNS2::chain_consider(const WorkerContext &ctx) const {
    if (lns_strict_consider()) {
        return ctx.score_delta >= 0.0;
    }
    return ctx.score_delta >= -1e-6;
}

bool PEPIBTX_LNS2::try_claim_agent(WorkerContext &ctx, uint32_t r) {
    std::atomic<uint32_t> &claim = agent_claims_[r];
    const uint32_t current_owner = claim.load(std::memory_order_relaxed);
    if (current_owner == ctx.worker_id) {
        return true;
    }
    if (current_owner != kClaimFree) {
        return false;
    }
    uint32_t expected = kClaimFree;
    // acquire синхронизируется с release в release_claimed_agents: новый
    // владелец агента видит все commit-записи предыдущего владельца.
    if (claim.compare_exchange_strong(expected, ctx.worker_id,
                                      std::memory_order_acquire, std::memory_order_relaxed)) {
        ctx.claimed_agents.push_back(r);
        return true;
    }
    return false;
}

void PEPIBTX_LNS2::release_claimed_agents(WorkerContext &ctx) {
    for (const uint32_t r: ctx.claimed_agents) {
        agent_claims_[r].store(kClaimFree, std::memory_order_release);
    }
    ctx.claimed_agents.clear();
}

PEPIBTX_LNS2::RetType PEPIBTX_LNS2::try_build_chain(WorkerContext &ctx, uint32_t r,
                                                      uint32_t &counter) {
    if (ctx.overlay.overflowed()) {
        return RetType::REJECTED;
    }
    if (counter % 4 == 0 && get_now() >= end_time) {
        return RetType::REJECTED;
    }

    if (ctx.visited[r] != ctx.visited_counter) {
        ctx.visited_num[r] = 0;
    }
    ctx.visited_num[r]++;
    ctx.visited[r] = ctx.visited_counter;
    ctx.curr_visited[r] = ctx.visited_counter;

    const uint32_t old_desired = chain_load_desires(ctx, r);
    for (const uint32_t desired: robot_desires[r]) {
        if (!chain_store_desires(ctx, r, desired)) {
            return RetType::REJECTED;
        }
        const uint32_t to_r = chain_get_used(ctx, r);
        if (to_r == static_cast<uint32_t>(-1)) {
            if (!chain_add_path(ctx, r)) {
                return RetType::REJECTED;
            }
            // Фаза постройки: feasibility-accept (как EPIBTX::build_impl) — берём
            // первый ДОСТИЖИМЫЙ op, разрешая sacrificial/neutral push-цепочки.
            // Consider-gate (score_delta>=0) их запрещает → агенты в tunnel не
            // координируются через узкий проход → стоят в WAIT → throughput ~0
            // (см. project_epibtx_score_gate: tunnels −99%). LNS-фаза: consider.
            if (construction_active_ || chain_consider(ctx)) {
                return RetType::ACCEPTED;
            } else {
                chain_remove_path(ctx, r);
                chain_store_desires(ctx, r, old_desired);
                return RetType::REJECTED;
            }
        } else if (to_r != static_cast<uint32_t>(-2)) {
            ASSERT(to_r < robots.size(), 350, "invalid to_r");

            // Skipped agents имеют partial reservation (force-or-skip) — см.
            // одноимённый guard в EPIBTX_LNS::try_build.
            if (to_r < skipped_init_.size() && skipped_init_[to_r]) {
                continue;
            }

            if (ctx.curr_visited[to_r] == ctx.visited_counter ||
                (ctx.visited[to_r] == ctx.visited_counter &&
                 ctx.visited_num[to_r] >= get_config().planner.epibt.revisit) ||
                (lns_priority_gate() && robots[to_r].priority <= ctx.inheritance_priority)) {
                continue;
            }

            if (!try_claim_agent(ctx, to_r)) {
                ctx.claim_busy++;
                continue;
            }

            if (!chain_remove_path(ctx, to_r)) {
                return RetType::REJECTED;
            }
            if (!chain_add_path(ctx, r)) {
                return RetType::REJECTED;
            }

            const RetType result = try_build_chain(ctx, to_r, ++counter);
            if (result == RetType::ACCEPTED) {
                return result;
            } else if (result == RetType::REJECTED) {
                chain_remove_path(ctx, r);
                chain_add_path(ctx, to_r);
                chain_store_desires(ctx, r, old_desired);
                return result;
            }

            if (!chain_remove_path(ctx, r) || !chain_add_path(ctx, to_r)) {
                return RetType::REJECTED;
            }
        }
    }

    chain_store_desires(ctx, r, old_desired);
    ctx.curr_visited[r] = 0;
    return RetType::FAILED;
}

void PEPIBTX_LNS2::run_chain(WorkerContext &ctx, uint32_t r) {
    ctx.overlay.begin_chain();
    ctx.score_delta = 0.0;
    ctx.visited_counter++;
    if (lns_priority_gate()) {
        ctx.inheritance_priority = robots[r].priority;
    }

    if (!chain_remove_path(ctx, r)) {
        return;
    }
    uint32_t counter = 0;
    const RetType result = try_build_chain(ctx, r, counter);
    if (result != RetType::ACCEPTED || ctx.overlay.overflowed()) {
        if (ctx.overlay.overflowed()) {
            ctx.overlay_overflows++;
        }
        return;
    }

    ctx.chains_accepted++;
    // Фаза постройки коммитит ЛЮБУЮ feasibility-цепочку (feasibility-accept выше).
    // Сигнал раунда — реально ли цепочка ИЗМЕНИЛА общее состояние (commit_chain
    // выставляет ctx.last_commit_wrote): re-place в тот же op ничего не пишет.
    // Раунд с 0 записей = fixpoint (никто больше не сдвигается). В LNS-фазе
    // construction_active_=false → ветка байт-в-байт прежняя.
    if (commit_chain(ctx)) {
        ctx.commits_ok++;
        ctx.committed_delta += ctx.score_delta;
        if (construction_active_ && ctx.last_commit_wrote) {
            round_progress_.fetch_add(1, std::memory_order_relaxed);
        }
    } else {
        ctx.commits_failed++;
    }
}

bool PEPIBTX_LNS2::commit_chain(WorkerContext &ctx) {
    std::lock_guard<std::mutex> lock(commit_mutex_);

    for (const uint32_t index: ctx.overlay.touched_indices()) {
        const ChainOverlay::Entry &entry = ctx.overlay.entry_at(index);
        if (entry.cur_value == entry.base_value) {
            continue;
        }
        if (shared_slot_load(slot_key_kind(entry.key), slot_key_linear(entry.key)) != entry.base_value) {
            return false;
        }
    }

    bool wrote = false;
    for (const uint32_t index: ctx.overlay.touched_indices()) {
        const ChainOverlay::Entry &entry = ctx.overlay.entry_at(index);
        if (entry.cur_value == entry.base_value) {
            continue;
        }
        wrote = true;
        const uint32_t kind = slot_key_kind(entry.key);
        const uint64_t linear_index = slot_key_linear(entry.key);
        if (kind == kSlotKindPos) {
            std::atomic_ref<uint32_t>(shared_used_pos_[linear_index])
                    .store(entry.cur_value, std::memory_order_relaxed);
        } else if (kind == kSlotKindEdge) {
            std::atomic_ref<uint32_t>(shared_used_edge_[linear_index])
                    .store(entry.cur_value, std::memory_order_relaxed);
        } else {
            std::atomic_ref<uint32_t>(shared_desires_[linear_index])
                    .store(entry.cur_value, std::memory_order_relaxed);
        }
    }

    ctx.last_commit_wrote = wrote;
    cur_score += ctx.score_delta;
    return true;
}

void PEPIBTX_LNS2::worker_loop_mt(WorkerContext &ctx) {
    const uint32_t robot_count = static_cast<uint32_t>(robots.size());

    while (get_now() < end_time) {
        ctx.iterations++;
        const uint32_t r = static_cast<uint32_t>(
                ctx.rnd.get(0, static_cast<int64_t>(robot_count) - 1));
        if (r < skipped_init_.size() && skipped_init_[r]) {
            continue;
        }
        if (!try_claim_agent(ctx, r)) {
            ctx.claim_busy++;
            continue;
        }
        run_chain(ctx, r);
        release_claimed_agents(ctx);
    }
}

// Фаза постройки: воркер тянет агентов из общего atomic-курсора round_cursor_ по
// priority-порядку order, пока курсор не пройдёт order целиком (раунд) или не
// истечёт end_time. На каждого — claim + run_chain (коммитит лишь строгие
// улучшения, см. run_chain под construction_active_). claim-busy агент
// пропускается в этом раунде (получит шанс в следующем).
void PEPIBTX_LNS2::construct_worker_loop(WorkerContext &ctx) {
    const uint32_t order_size = static_cast<uint32_t>(order.size());
    while (get_now() < end_time) {
        const uint32_t i = round_cursor_.fetch_add(1, std::memory_order_relaxed);
        if (i >= order_size) {
            return;
        }
        const uint32_t r = order[i];
        if (robots[r].is_disable()) {
            continue;
        }
        if (r < skipped_init_.size() && skipped_init_[r]) {
            continue;
        }
        ctx.iterations++;
        if (!try_claim_agent(ctx, r)) {
            ctx.claim_busy++;
            continue;
        }
        run_chain(ctx, r);
        release_claimed_agents(ctx);
    }
}

void PEPIBTX_LNS2::ensure_worker_infra(uint32_t worker_count) {
    const uint32_t robot_count = static_cast<uint32_t>(robots.size());

    if (agent_claims_ == nullptr || agent_claims_size_ != robot_count) {
        agent_claims_ = std::make_unique<std::atomic<uint32_t>[]>(robot_count);
        agent_claims_size_ = robot_count;
    }
    for (uint32_t r = 0; r < robot_count; r++) {
        agent_claims_[r].store(kClaimFree, std::memory_order_relaxed);
    }

    if (worker_contexts_.size() != worker_count) {
        worker_contexts_.clear();
        worker_contexts_.reserve(worker_count);
        for (uint32_t i = 0; i < worker_count; i++) {
            worker_contexts_.emplace_back(std::make_unique<WorkerContext>());
        }
    }

    for (uint32_t i = 0; i < worker_count; i++) {
        WorkerContext &ctx = *worker_contexts_[i];
        ctx.worker_id = i;
        ctx.visited.assign(robot_count, 0);
        ctx.visited_num.assign(robot_count, 0);
        ctx.curr_visited.assign(robot_count, 0);
        ctx.visited_counter = 0;
        ctx.inheritance_priority = 0;
        ctx.score_delta = 0.0;
        ctx.claimed_agents.clear();
        ctx.rnd = Randomizer(0xC0FFEEULL ^ (0x9E3779B97F4A7C15ULL * (i + 1)));
        ctx.iterations = 0;
        ctx.chains_accepted = 0;
        ctx.commits_ok = 0;
        ctx.commits_failed = 0;
        ctx.claim_busy = 0;
        ctx.overlay_overflows = 0;
        ctx.stale_aborts = 0;
        ctx.committed_delta = 0.0;
        ctx.last_commit_wrote = false;
    }
}

void PEPIBTX_LNS2::verify_consistency() const {
    const uint32_t depth_total = get_config().planner.epibt.depth;
    const uint32_t ops_size = static_cast<uint32_t>(get_operations().size());
    uint32_t pos_mismatch = 0;
    uint32_t edge_mismatch = 0;
    uint32_t bad_desired = 0;
    for (uint32_t r = 0; r < robots.size(); r++) {
        if ((r < skipped_init_.size() && skipped_init_[r]) || robots[r].is_disable()) {
            continue;
        }
        const uint32_t desired = desires[r];
        if (desired >= ops_size) {
            bad_desired++;
            continue;
        }
        const auto &op = get_operations()[desired];
        const auto &nodes_path = op_nodes_path(r, desired);
        const auto &poses_path = op_poses_path(r, desired);
        uint32_t prev_node = robots[r].node;
        for (uint32_t depth = 0; depth < depth_total; depth++) {
            const uint32_t to_pos = poses_path[depth];
            const uint32_t to_node = nodes_path[depth];
            if (to_pos != 0 && used_pos(to_pos, depth) != r) {
                pos_mismatch++;
            }
            if (op[depth] == ActionType::FORWARD) {
                const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
                for (const uint32_t edge_id: dir_edges) {
                    if (edge_id != 0 && used_edge(edge_id, depth) != r) {
                        edge_mismatch++;
                    }
                }
            }
            prev_node = to_node;
        }
    }
    LOG(PLAN, DEBUG,
        "[pepibtx_lns2] verify: pos_mismatch=", pos_mismatch,
        " edge_mismatch=", edge_mismatch, " bad_desired=", bad_desired,
        " (non-zero => infeasible committed MT plan)");
}

void PEPIBTX_LNS2::solve_mt() {
    const uint32_t K_threads = std::min<uint32_t>(threads_, kMaxWorkerThreads);
    // reservation_mode==1 (per-tick) расширяет used_pos/used_edge до depth×action_cost
    // колонок, а MT-chain ниже линеаризует used_pos по фикс. used_pos_cols_=depth
    // (to_pos*cols+depth) → несовместимо. K<=1 → воркеры не нужны. Оба случая →
    // single-thread fallback: EPIBTX_LNS::solve (постройка+LNS) при do_lns_phase_,
    // иначе EPIBTX::solve (только постройка).
    if (K_threads <= 1 || get_config().planner.epibtx.reservation_mode == 1u) {
        if (do_lns_phase_) {
            EPIBTX_LNS::solve(0xC0FFEEULL);
        } else {
            EPIBTX::solve();
        }
        return;
    }

    if (robots.size() == 0) {
        return;
    }

    const TimePoint solve_start = get_now();
    const int64_t window_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                      end_time - solve_start)
                                      .count();

    // SEED уже выставлен clear()/ctor: forced-агенты размещены через add_path
    // (их вклад уже в cur_score), free-агенты на WAIT (вклад 0). НЕ зовём
    // однопоточный EPIBTX::solve() — постройку ведут воркеры. Указатели на общее
    // состояние для chain-overlay:
    ensure_worker_infra(K_threads);
    shared_used_pos_ = used_pos.data();
    used_pos_cols_ = used_pos.cols();
    shared_used_edge_ = used_edge.data();
    used_edge_cols_ = used_edge.cols();
    shared_desires_ = desires.data();

    const double seed_score = cur_score;

    // ── Фаза 1: MT-постройка раундами по priority-order до СХОДИМОСТИ. ──
    // Раунд = полный проход order K воркерами (общий atomic-курсор round_cursor_).
    // Стоп — раунд с 0 строго-улучшающих коммитов (fixpoint: никого больше не
    // улучшить). cur_score монотонно растёт дискретными шагами ⇒ число раундов
    // конечно; max_rounds — safety от микро-осцилляций у eps. end_time — жёсткий
    // потолок (проверяется в каждом воркер-цикле и в try_build_chain).
    construction_active_ = true;
    round_count_ = 0;
    // Постройка ОГРАНИЧЕНА малым числом раундов (как 1 main-pass + retry у
    // EPIBTX::solve), НЕ до полного fixpoint: feasibility-accept на открытых картах
    // (rand) осциллирует и без капа гоняет десятки раундов → съедает бюджет →
    // LNS-фазе (главная ниша rand: ~29k→~72k) ничего не остаётся. Раунд 1 =
    // priority-проход (разблокирует tunnel/maze), 2..k = wait-retry; дальше отдаём
    // бюджет LNS. 0-write early-stop срабатывает раньше на сходящихся картах.
    const uint32_t max_rounds = 4u;
    while (get_now() < end_time) {
        round_cursor_.store(0, std::memory_order_relaxed);
        round_progress_.store(0, std::memory_order_relaxed);
        launch_threads(K_threads, [this](uint32_t thread_index) {
            construct_worker_loop(*worker_contexts_[thread_index]);
        });
        round_count_++;
        if (round_progress_.load(std::memory_order_relaxed) == 0 ||
            round_count_ >= max_rounds) {
            break;
        }
    }
    construction_active_ = false;

    const double built_score = cur_score;
    const int64_t build_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                     get_now() - solve_start)
                                     .count();

    // Зеркало EPIBTX_LNS::solve: warm-start выставил inherit_bias_active_ перед
    // clear() (async_step_planner). Снимаем bias после постройки — (а) LNS-фаза
    // оптимизирует чистый objective, (б) recompute сбрасывает inherit_bias_active_,
    // иначе для construct-only bias накапливался бы между boundary. Для construct-
    // only desires не меняются (recompute сохраняет план) → влияет только на флаг.
    if (get_config().planner.epibtx.op_inherit && inherit_bias_active_) {
        recompute_objective_unbiased();
    }

    // ── Фаза 2: MT-LNS до end_time (только PEPIBTX_LNS, do_lns_phase_). ──
    const int64_t remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                         end_time - get_now())
                                         .count();
    if (do_lns_phase_ && remaining_ms >= min_worker_budget_ms()) {
        launch_threads(K_threads, [this](uint32_t thread_index) {
            worker_loop_mt(*worker_contexts_[thread_index]);
        });
    }

    if (verify_enabled()) {
        verify_consistency();
    }

    if (stats_enabled()) {
        uint64_t total_iterations = 0;
        uint64_t total_accepted = 0;
        uint64_t total_commits_ok = 0;
        uint64_t total_commits_failed = 0;
        uint64_t total_claim_busy = 0;
        uint64_t total_overflows = 0;
        uint64_t total_stale_aborts = 0;
        double total_committed_delta = 0.0;
        for (uint32_t i = 0; i < K_threads; i++) {
            const WorkerContext &ctx = *worker_contexts_[i];
            LOG(PLAN, DEBUG,
                "[pepibtx_lns2] thr=", i,
                " iter=", static_cast<unsigned long long>(ctx.iterations),
                " accepted=", static_cast<unsigned long long>(ctx.chains_accepted),
                " commit_ok=", static_cast<unsigned long long>(ctx.commits_ok),
                " commit_fail=", static_cast<unsigned long long>(ctx.commits_failed),
                " claim_busy=", static_cast<unsigned long long>(ctx.claim_busy),
                " overflow=", static_cast<unsigned long long>(ctx.overlay_overflows),
                " stale=", static_cast<unsigned long long>(ctx.stale_aborts),
                " delta=", ctx.committed_delta);
            total_iterations += ctx.iterations;
            total_accepted += ctx.chains_accepted;
            total_commits_ok += ctx.commits_ok;
            total_commits_failed += ctx.commits_failed;
            total_claim_busy += ctx.claim_busy;
            total_overflows += ctx.overlay_overflows;
            total_stale_aborts += ctx.stale_aborts;
            total_committed_delta += ctx.committed_delta;
        }
        LOG(PLAN, DEBUG,
            "[pepibtx_lns2] TOTAL K=", K_threads,
            " do_lns_phase=", (do_lns_phase_ ? 1 : 0),
            " window_ms=", static_cast<long long>(window_ms),
            " build_ms=", static_cast<long long>(build_ms),
            " rounds=", round_count_,
            " lns_budget_ms=", static_cast<long long>(remaining_ms),
            " iter=", static_cast<unsigned long long>(total_iterations),
            " accepted=", static_cast<unsigned long long>(total_accepted),
            " commit_ok=", static_cast<unsigned long long>(total_commits_ok),
            " commit_fail=", static_cast<unsigned long long>(total_commits_failed),
            " claim_busy=", static_cast<unsigned long long>(total_claim_busy),
            " overflow=", static_cast<unsigned long long>(total_overflows),
            " stale=", static_cast<unsigned long long>(total_stale_aborts),
            " seed=", seed_score, " built=", built_score, " final=", cur_score,
            " delta=", total_committed_delta);
    }
}

} // namespace straple
