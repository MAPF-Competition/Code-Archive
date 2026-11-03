#include <planner/pepibtx/pepibtx_lns2.hpp>

#include <environment/graph.hpp>
#include <planner/epibt/operations.hpp>
#include <planner/epibt/operations_map.hpp>
#include <planner/epibtx/epibtx_internal.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>
#include <utils/time.hpp>
#include <utils/tools.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>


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

// Regret-селектор LNS-фазы: воркеры тянут агентов НЕ на лучшем op из общего
// списка кандидатов (только у них цепочка может улучшить score) вместо
// uniform random по всему флоту. default-off.
[[nodiscard]] bool lns_selector_enabled() {
    static const bool v = env_flag("LORR_PEPIBTX_LNS_SELECTOR");
    return v;
}

// Каждая N-я итерация селектора — uniform random (exploration, чтобы плато-walk
// нейтральных перестановок не умер). 0 → без exploration.
[[nodiscard]] uint64_t lns_selector_explore_period() {
    static const uint64_t value = []() {
        uint64_t parsed_value = 8;
        const char *p = std::getenv("LORR_PEPIBTX_LNS_EXPLORE_PERIOD");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const long parsed = std::strtol(p, &end_ptr, 10);
            if (end_ptr != p && parsed >= 0) {
                parsed_value = static_cast<uint64_t>(parsed);
            }
        }
        return parsed_value;
    }();
    return value;
}

// Каскад: вытесненные закоммиченной цепочкой агенты — первые кандидаты
// на следующий run_chain этого воркера. default-off.
[[nodiscard]] bool lns_followup_enabled() {
    static const bool v = env_flag("LORR_PEPIBTX_LNS_FOLLOWUP");
    return v;
}

// Construction: раунды 2+ обрабатывают только агентов с WAIT-первым действием
// (wait-retry, как в EPIBTX::solve), вместо полного priority-прохода. default-off.
[[nodiscard]] bool construct_wait_retry_enabled() {
    static const bool v = env_flag("LORR_PEPIBTX_CONSTRUCT_WAIT_RETRY");
    return v;
}

// Стоп construction по score-приросту раунда < eps (wrote-fixpoint на open-картах
// не срабатывает — feasibility-цепочки всегда что-то пишут). 0 → off.
[[nodiscard]] double construct_score_eps() {
    static const double value = []() {
        double parsed_value = 0.0;
        const char *p = std::getenv("LORR_PEPIBTX_CONSTRUCT_SCORE_EPS");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const double parsed = std::strtod(p, &end_ptr);
            if (end_ptr != p && parsed >= 0.0) {
                parsed_value = parsed;
            }
        }
        return parsed_value;
    }();
    return value;
}

// Однопоточная постройка вместо MT-раундов: EPIBTX::solve_multipass() (main-pass +
// wait-retry + score-early-stop) строит решение КАЧЕСТВЕННО, затем K воркеров
// крутят только MT-LNS-фазу. Шипнут default-on (config.hpp, 2-run fulfill-A
// +8.17%, dense чист); env LORR_PEPIBTX_ST_CONSTRUCT=0 — откат на MT-раунды.
[[nodiscard]] bool st_construct_enabled() {
    return get_config().planner.pepibtx_lns2.st_construct;
}

// Anneal-acceptance MT-LNS-фазы: chain_consider принимает score_delta >= -tol
// (плато-walk с спуском), best-incumbent снапшот/restore страхует финал.
// 0 (default) → прежний порог -1e-6, снапшоты выключены.
[[nodiscard]] double lns_anneal_tol() {
    static const double value = []() {
        double parsed_value = 0.0;
        const char *p = std::getenv("LORR_PEPIBTX_LNS_ANNEAL_TOL");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const double parsed = std::strtod(p, &end_ptr);
            if (end_ptr != p && parsed >= 0.0) {
                parsed_value = parsed;
            }
        }
        return parsed_value;
    }();
    return value;
}

// ALNS-режим MT-LNS-фазы: адаптивный пул destroy-операторов вместо
// uniform-random re-place (см. enum AlnsOperator в pepibtx_lns2.hpp).
// Config-backed (default-on с 2026-07-03); LORR_PEPIBTX_ALNS=0 →
// worker_loop_mt байт-в-байт прежний.
[[nodiscard]] bool alns_enabled() {
    return get_config().planner.pepibtx_lns2.alns;
}

// База лестницы acceptance-температур: воркер i получает
// accept_tol = base * i / (K-1) (i=0 — strict hill-climb). 0 → все strict.
[[nodiscard]] double alns_base_tol() {
    static const double value = []() {
        double parsed_value = 0.0;
        const char *p = std::getenv("LORR_PEPIBTX_ALNS_TOL");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const double parsed = std::strtod(p, &end_ptr);
            if (end_ptr != p && parsed >= 0.0) {
                parsed_value = parsed;
            }
        }
        return parsed_value;
    }();
    return value;
}

// Максимальный размер destroy-набора совместных операторов (stuck/hot/cluster).
[[nodiscard]] uint32_t alns_set_cap() {
    static const uint32_t value = []() {
        uint32_t parsed_value = 6;
        const char *p = std::getenv("LORR_PEPIBTX_ALNS_SET_CAP");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const long parsed = std::strtol(p, &end_ptr, 10);
            if (end_ptr != p && parsed > 1) {
                parsed_value = static_cast<uint32_t>(parsed);
            }
        }
        return parsed_value;
    }();
    return value;
}

// Число вариантов порядка вставки в multi-order repair (run_set_chain).
[[nodiscard]] uint32_t alns_orders() {
    static const uint32_t value = []() {
        uint32_t parsed_value = 3;
        const char *p = std::getenv("LORR_PEPIBTX_ALNS_ORDERS");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const long parsed = std::strtol(p, &end_ptr, 10);
            if (end_ptr != p && parsed > 0) {
                parsed_value = static_cast<uint32_t>(parsed);
            }
        }
        return parsed_value;
    }();
    return value;
}

// Regret-порядок re-insert в multi-order repair (run_set_chain), задача 44 / MAPF-LNS
// reevaluation 2407.09451. Вместо произвольного natural-order на variant v=0 — вставлять
// агентов набора по УБЫВАНИЮ regret (gap smart_dist между лучшим и 2-м op): самый
// «привередливый» первым, пока ему ещё доступен лучший op. v>0 остаются random shuffle,
// best-of-V коммитится → замена v=0 бюджет-нейтральна. default off → v=0 natural (байт-в-байт).
[[nodiscard]] bool lns_regret_order() {
    static const bool value = []() {
        const char *p = std::getenv("LORR_PEPIBTX_LNS_REGRET_ORDER");
        return p != nullptr && (p[0] == '1' || p[0] == 't' || p[0] == 'T');
    }();
    return value;
}

// RandomWalkProb destroy-seed (задача 45 / MAPF-LNS reevaluation 2407.09451): вместо
// детерминированного top-K по weighted_gap семплировать кандидатов ВЕРОЯТНОСТНО Pr∝gap
// (roulette, Efraimidis-Spirakis без повторов). Диверсифицирует destroy-цели (иногда
// не-топ агент) + без строгого tracking-set (across rebuild'ов высокий-gap повторяем).
// default off → детерминированный top-K (байт-в-байт). Env LORR_PEPIBTX_LNS_RANDWALK.
[[nodiscard]] bool lns_randwalk() {
    static const bool value = []() {
        const char *p = std::getenv("LORR_PEPIBTX_LNS_RANDWALK");
        return p != nullptr && (p[0] == '1' || p[0] == 't' || p[0] == 'T');
    }();
    return value;
}

// LNS-02 skip-on-best (задача 29): в worker_loop_mt пропускать single-agent-итерацию,
// если агент уже на своём лучшем op — такой destroy/repair = гарантированный no-op
// (noop_share≈0.998 диагноз). O(1) relaxed-чек ДО дорогого claim+overlay → бюджет
// движимым агентам. default off → байт-в-байт. Env LORR_PEPIBTX_LNS_SKIP_ON_BEST.
[[nodiscard]] bool lns_skip_on_best() {
    static const bool value = []() {
        const char *p = std::getenv("LORR_PEPIBTX_LNS_SKIP_ON_BEST");
        return p != nullptr && (p[0] == '1' || p[0] == 't' || p[0] == 'T');
    }();
    return value;
}

// LNS-03 wake-queue (задача 29): после ЗАПИСАВШЕЙ коммит цепочки будить агентов —
// depth-0 occupant'ов клеток, СОСЕДНИХ по 4-связности с ОСВОБОЖДЁННЫМИ (POS-слот, у
// которого base был реальным агентом, а cur изменился). У такого соседа рядом только
// что появилась свободная клетка → его re-place теперь может улучшить: прямая атака
// диагноза noop_share≈0.998 («улучшение возможно только когда рядом освободилось»).
// Хинты кладутся в ту же per-worker follow_up-очередь, что и push-вытесненные агенты
// (её разбирают операторы replace/gap) — без разделяемого MPMC-кольца: интенсификация
// локальна к коммитам воркера. default ON (задача 29, юзер-директива 2026-07-13:
// fulfill-A STEP +2.2% avg, commits_ok +11%). Env LORR_PEPIBTX_LNS_WAKE_QUEUE=0 → off.
[[nodiscard]] bool lns_wake_queue() {
    static const bool value = []() {
        const char *p = std::getenv("LORR_PEPIBTX_LNS_WAKE_QUEUE");
        return p == nullptr || (p[0] != '0' && p[0] != 'f' && p[0] != 'F');
    }();
    return value;
}

// LNS-05 WAIT-якорь ALNS-кластера (задача 29): D4 alns_run_cluster якорит окно на
// gap-агенте (next_lns_agent). С флагом — якорь берётся из WAIT-пула (next_wait_agent):
// совместная перестройка Chebyshev-окна вокруг ЗАСТРЯВШЕГО агента, где joint-repair
// платит сильнее всего. Фоллбэк на gap/random при пустом WAIT-пуле. default off →
// байт-в-байт. Env LORR_PEPIBTX_ALNS_CLUSTER_WAIT_ANCHOR.
[[nodiscard]] bool alns_cluster_wait_anchor() {
    static const bool value = []() {
        const char *p = std::getenv("LORR_PEPIBTX_ALNS_CLUSTER_WAIT_ANCHOR");
        return p != nullptr && (p[0] == '1' || p[0] == 't' || p[0] == 'T');
    }();
    return value;
}

// Радиус Chebyshev-окна hotspot-оператора.
[[nodiscard]] uint32_t alns_hot_radius() {
    static const uint32_t value = []() {
        uint32_t parsed_value = 2;
        const char *p = std::getenv("LORR_PEPIBTX_ALNS_HOT_RADIUS");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const long parsed = std::strtol(p, &end_ptr, 10);
            if (end_ptr != p && parsed > 0) {
                parsed_value = static_cast<uint32_t>(parsed);
            }
        }
        return parsed_value;
    }();
    return value;
}

// Сколько горячих клеток congestion-EMA держать в hotspot-пуле.
[[nodiscard]] uint32_t alns_hot_top() {
    static const uint32_t value = []() {
        uint32_t parsed_value = 64;
        const char *p = std::getenv("LORR_PEPIBTX_ALNS_HOT_TOP");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const long parsed = std::strtol(p, &end_ptr, 10);
            if (end_ptr != p && parsed > 0) {
                parsed_value = static_cast<uint32_t>(parsed);
            }
        }
        return parsed_value;
    }();
    return value;
}

// Warmup: минимум попыток на оператор до включения roulette (форсированная
// uniform-разведка). На МАЛОМ бюджете (lifelong per-boundary) 32×5=160 форс-итераций
// на воркер могут съесть весь бюджет до эксплуатации — тюним через env для свипа.
// Default 32 → байт-в-байт.
[[nodiscard]] uint32_t alns_warmup_attempts() {
    static const uint32_t value = []() {
        uint32_t parsed_value = 32;
        const char *p = std::getenv("LORR_PEPIBTX_ALNS_WARMUP");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const long parsed = std::strtol(p, &end_ptr, 10);
            if (end_ptr != p && parsed >= 0) {
                parsed_value = static_cast<uint32_t>(parsed);
            }
        }
        return parsed_value;
    }();
    return value;
}

// eps-greedy: процент чисто случайных выборов оператора (exploration поверх
// roulette). Default 10 → байт-в-байт.
[[nodiscard]] int64_t alns_explore_percent() {
    static const int64_t value = []() {
        int64_t parsed_value = 10;
        const char *p = std::getenv("LORR_PEPIBTX_ALNS_EXPLORE_PCT");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const long parsed = std::strtol(p, &end_ptr, 10);
            if (end_ptr != p && parsed >= 0 && parsed <= 100) {
                parsed_value = static_cast<int64_t>(parsed);
            }
        }
        return parsed_value;
    }();
    return value;
}

// Запрет «нового WAIT» в set-repair: двигавшийся агент набора не может быть
// посажен в WAIT fallback'ом (вариант бросается). Защита от sacrificial-lock
// на структурных картах: score-положительный коммит «остановить соседей ради
// дорогого агента» глушит поток в узких проходах (tunnel −23..−30% без
// запрета, +1.25% с запретом; A/B 2026-07-03 — та же механика, что
// consider-gate tunnels −99%). Default ON; LORR_PEPIBTX_ALNS_NO_NEW_WAIT=0 —
// откат на разрешённый WAIT-fallback.
[[nodiscard]] bool alns_no_new_wait() {
    static const bool v = []() {
        const char *p = std::getenv("LORR_PEPIBTX_ALNS_NO_NEW_WAIT");
        if (p != nullptr && p[0] == '0' && p[1] == '\0') {
            return false;
        }
        return true;
    }();
    return v;
}

// Best-инкумбент снапшоты нужны всегда, когда acceptance допускает спуски:
// глобальный anneal-tol (прежний режим) ЛИБО ALNS-лестница температур.
[[nodiscard]] bool best_snapshot_active() {
    return lns_anneal_tol() > 0.0 || (alns_enabled() && alns_base_tol() > 0.0);
}

// MT-cluster-destroy: каждая (1/prob_inv)-я итерация воркера вместо одиночного
// re-place перестраивает кластер (якорь + соседи по Chebyshev-окну) целиком.
// 0 (default) → off.
[[nodiscard]] uint32_t mt_cluster_prob_inv() {
    static const uint32_t value = []() {
        uint32_t parsed_value = 0;
        const char *p = std::getenv("LORR_PEPIBTX_MT_CLUSTER_PROB_INV");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const long parsed = std::strtol(p, &end_ptr, 10);
            if (end_ptr != p && parsed >= 0) {
                parsed_value = static_cast<uint32_t>(parsed);
            }
        }
        return parsed_value;
    }();
    return value;
}

[[nodiscard]] uint32_t mt_cluster_radius() {
    static const uint32_t value = []() {
        uint32_t parsed_value = 2;
        const char *p = std::getenv("LORR_PEPIBTX_MT_CLUSTER_RADIUS");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const long parsed = std::strtol(p, &end_ptr, 10);
            if (end_ptr != p && parsed > 0) {
                parsed_value = static_cast<uint32_t>(parsed);
            }
        }
        return parsed_value;
    }();
    return value;
}

[[nodiscard]] uint32_t mt_cluster_k() {
    static const uint32_t value = []() {
        uint32_t parsed_value = 4;
        const char *p = std::getenv("LORR_PEPIBTX_MT_CLUSTER_K");
        if (p != nullptr && p[0] != '\0') {
            char *end_ptr = nullptr;
            const long parsed = std::strtol(p, &end_ptr, 10);
            if (end_ptr != p && parsed > 1) {
                parsed_value = static_cast<uint32_t>(parsed);
            }
        }
        return parsed_value;
    }();
    return value;
}

constexpr uint32_t kNoCandidate = static_cast<uint32_t>(-1);
constexpr int64_t kCandidateRebuildCooldownUs = 2000;
constexpr int64_t kBestSnapshotCooldownUs = 2000;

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
    ctx.score_delta += static_cast<double>(score_diff) * objective_power[r];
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
    ctx.score_delta -= static_cast<double>(score_diff) * objective_power[r];
    return true;
}

bool PEPIBTX_LNS2::chain_consider(const WorkerContext &ctx) const {
    if (lns_strict_consider()) {
        return ctx.score_delta >= 0.0;
    }
    if (ctx.accept_tol > 0.0) {
        return ctx.score_delta >= -ctx.accept_tol;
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
    if (counter % 4 == 0 && planner_deadline_reached(end_time)) {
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
            // suppress_consider: вставка внутри run_set_chain — accept решается
            // один раз по суммарной дельте набора, не по промежуточной.
            if (construction_active_ || ctx.suppress_consider || chain_consider(ctx)) {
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
        if (!ctx.last_commit_wrote) {
            ctx.commits_noop++;
        }
        if (construction_active_ && ctx.last_commit_wrote) {
            round_progress_.fetch_add(1, std::memory_order_relaxed);
        }
        if (!construction_active_ && ctx.last_commit_wrote &&
            (lns_followup_enabled() || alns_enabled() || lns_wake_queue())) {
            if (lns_followup_enabled() || alns_enabled()) {
                for (const uint32_t moved: ctx.claimed_agents) {
                    if (moved != r) {
                        ctx.follow_up.push_back(moved);
                    }
                }
            }
            if (lns_wake_queue()) {
                enqueue_wake_neighbors(ctx);
            }
            if (ctx.follow_up.size() > 256) {
                ctx.follow_up.erase(ctx.follow_up.begin(),
                                    ctx.follow_up.begin() + static_cast<long>(ctx.follow_up.size()) - 128);
            }
        }
    } else {
        ctx.commits_failed++;
    }
}

bool PEPIBTX_LNS2::commit_chain(WorkerContext &ctx) {
    // No-op цепочка (re-place в тот же op: все слоты cur==base, delta==0) —
    // нечего валидировать и писать, commit_mutex_ не нужен.
    bool any_change = false;
    for (const uint32_t index: ctx.overlay.touched_indices()) {
        const ChainOverlay::Entry &entry = ctx.overlay.entry_at(index);
        if (entry.cur_value != entry.base_value) {
            any_change = true;
            break;
        }
    }
    if (!any_change && ctx.score_delta == 0.0) {
        ctx.last_commit_wrote = false;
        return true;
    }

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
    if (best_snapshot_active() && !construction_active_) {
        snapshot_best_if_due_locked();
    }
    return true;
}

// Снапшот лучшего committed-состояния. Вызывается ПОД commit_mutex_ (desires
// согласован: все мутации применяются только под этим мьютексом). Throttle по
// времени: пик между снапшотами можем упустить, но restore всё равно
// гарантирует «не хуже лучшего снятого».
void PEPIBTX_LNS2::snapshot_best_if_due_locked() {
    if (best_valid_ && cur_score <= best_score_) {
        return;
    }
    const int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(
                                   get_now().time_since_epoch())
                                   .count();
    if (best_valid_ && now_us < next_best_snapshot_us_) {
        return;
    }
    best_desires_.assign(desires.begin(), desires.end());
    best_score_ = cur_score;
    best_valid_ = true;
    next_best_snapshot_us_ = now_us + kBestSnapshotCooldownUs;
}

// После джойна LNS-воркеров (однопоточно): если финал хуже лучшего снапшота —
// откат. Полная переустановка: снять все пути, вернуть desires, поставить все
// (снапшот был согласован → конфликтов при повторной установке нет). Гейт
// РОВНО skipped_init_ — тот же набор, который LNS-цепочки не трогают (disable-
// агенты выселяются push-chain'ом как обычные, их desires меняются → restore
// обязан их покрывать, иначе рассинхрон best-снапшота с их путями).
void PEPIBTX_LNS2::restore_best_after_lns() {
    if (!best_valid_ || best_score_ <= cur_score + 1e-9) {
        return;
    }
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (r < skipped_init_.size() && skipped_init_[r]) {
            continue;
        }
        remove_path(r);
    }
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (r < skipped_init_.size() && skipped_init_[r]) {
            continue;
        }
        desires[r] = best_desires_[r];
        add_path(r);
    }
    LOG(PLAN, DEBUG, "[pepibtx_lns2] restore best incumbent: score ", cur_score,
        " (was worse than snapshot ", best_score_, ")");
}

// Пересборка списка кандидатов LNS-фазы: агенты НЕ на лучшем op. Читает
// shared_desires_ атомарно — воркеры в этот момент продолжают коммитить и
// читать список по старым индексам, список приблизительный (устаревший
// кандидат даст дешёвую no-op цепочку). Вызывается под candidates_rebuild_mutex_.
void PEPIBTX_LNS2::rebuild_lns_candidates() {
    if (alns_enabled()) {
        rebuild_alns_candidates();
        return;
    }
    uint32_t count = 0;
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (robots[r].is_disable()) {
            continue;
        }
        if (r < skipped_init_.size() && skipped_init_[r]) {
            continue;
        }
        if (robot_desires[r].empty()) {
            continue;
        }
        const uint32_t desired =
                std::atomic_ref<uint32_t>(shared_desires_[r]).load(std::memory_order_relaxed);
        if (desired != robot_desires[r][0]) {
            lns_candidates_[count].store(r, std::memory_order_relaxed);
            count++;
        }
    }
    candidates_count_.store(count, std::memory_order_release);
    candidate_cursor_.store(0, std::memory_order_release);
}

// ALNS-версия пересборки: gap-РАНЖИРОВАННЫЙ список (взвешенная потеря против
// лучшего op по убыванию — воркеры разбирают курсором с головы) + WAIT-список
// для stuck/hotspot-операторов. Тот же протокол atomic-перезаписи, что и у
// бинарного селектора выше.
void PEPIBTX_LNS2::rebuild_alns_candidates() {
    gap_scratch_.clear();
    uint32_t wait_count = 0;
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (robots[r].is_disable()) {
            continue;
        }
        if (r < skipped_init_.size() && skipped_init_[r]) {
            continue;
        }
        if (robot_desires[r].empty()) {
            continue;
        }
        const uint32_t desired =
                std::atomic_ref<uint32_t>(shared_desires_[r]).load(std::memory_order_relaxed);
        if (desired == 0 && wait_count < wait_candidates_capacity_) {
            wait_candidates_[wait_count].store(r, std::memory_order_relaxed);
            wait_count++;
        }
        const uint32_t best = robot_desires[r][0];
        if (desired == best) {
            continue;
        }
        const int64_t raw_gap = smart_dist_dp[r][desired] - smart_dist_dp[r][best];
        if (raw_gap <= 0) {
            continue;
        }
        const double weighted_gap = static_cast<double>(raw_gap) * objective_power[r];
        gap_scratch_.emplace_back(static_cast<int64_t>(weighted_gap * 256.0), r);
    }
    if (lns_randwalk() && !gap_scratch_.empty()) {
        // RandomWalkProb: вес-семплирование Pr∝weighted_gap (Efraimidis-Spirakis без
        // повторов): key = log(u)/w, top-K по key = семпл без повторов. rebuild под
        // candidates_rebuild_mutex_ (сериализован) → static-local RNG безопасен.
        static Randomizer randwalk_rng(0x5A1AD7C0FFEEULL);
        std::vector<std::pair<double, uint32_t>> keyed;
        keyed.reserve(gap_scratch_.size());
        for (const auto &entry: gap_scratch_) {
            const double weight = static_cast<double>(entry.first) / 256.0;
            const double u = static_cast<double>(randwalk_rng.get() >> 11)
                             * (1.0 / 9007199254740992.0);
            const double safe_u = u <= 0.0 ? 1e-12 : u;
            const double key = std::log(safe_u) / std::max(weight, 1e-9);
            keyed.emplace_back(key, entry.second);
        }
        const uint32_t count = std::min(static_cast<uint32_t>(keyed.size()),
                                        lns_candidates_capacity_);
        std::partial_sort(keyed.begin(), keyed.begin() + count, keyed.end(),
                          [](const auto &lhs, const auto &rhs) { return lhs.first > rhs.first; });
        for (uint32_t i = 0; i < count; i++) {
            lns_candidates_[i].store(keyed[i].second, std::memory_order_relaxed);
        }
        wait_count_.store(wait_count, std::memory_order_release);
        candidates_count_.store(count, std::memory_order_release);
        candidate_cursor_.store(0, std::memory_order_release);
        return;
    }
    std::sort(gap_scratch_.begin(), gap_scratch_.end(), std::greater<>());
    const uint32_t count = std::min(static_cast<uint32_t>(gap_scratch_.size()),
                                    lns_candidates_capacity_);
    for (uint32_t i = 0; i < count; i++) {
        lns_candidates_[i].store(gap_scratch_[i].second, std::memory_order_relaxed);
    }
    wait_count_.store(wait_count, std::memory_order_release);
    candidates_count_.store(count, std::memory_order_release);
    candidate_cursor_.store(0, std::memory_order_release);
}

// Hotspot-пул: топ клеток congestion-EMA (g_epibtx_congestion, живёт при
// congestion_lambda > 0). Собирается single-thread ПЕРЕД запуском воркеров,
// воркеры читают const. Пустой пул → hotspot-оператор работает от WAIT-якорей.
void PEPIBTX_LNS2::collect_hotspot_cells() {
    hotspot_cells_.clear();
    if (g_epibtx_congestion.empty()) {
        return;
    }
    std::vector<std::pair<float, uint32_t>> heated_cells;
    heated_cells.reserve(4096);
    for (uint32_t cell = 0; cell < g_epibtx_congestion.size(); cell++) {
        if (g_epibtx_congestion[cell] > 0.0f) {
            heated_cells.emplace_back(g_epibtx_congestion[cell], cell);
        }
    }
    if (heated_cells.empty()) {
        return;
    }
    const uint32_t keep = std::min<uint32_t>(alns_hot_top(),
                                             static_cast<uint32_t>(heated_cells.size()));
    std::partial_sort(heated_cells.begin(), heated_cells.begin() + keep, heated_cells.end(),
                      std::greater<>());
    hotspot_cells_.reserve(keep);
    for (uint32_t i = 0; i < keep; i++) {
        hotspot_cells_.push_back(heated_cells[i].second);
    }
}

uint32_t PEPIBTX_LNS2::next_wait_agent(WorkerContext &ctx) const {
    const uint32_t count = wait_count_.load(std::memory_order_acquire);
    if (count == 0) {
        return kNoCandidate;
    }
    const uint32_t i = static_cast<uint32_t>(ctx.rnd.get(0, static_cast<int64_t>(count) - 1));
    return wait_candidates_[i].load(std::memory_order_relaxed);
}

// Владельцы ресурсов ГИПОТЕТИЧЕСКОГО op'а агента r (кто блокирует этот op) —
// сырое atomic-чтение общих таблиц, без overlay и без побочных эффектов.
void PEPIBTX_LNS2::collect_blockers_shared(const uint32_t r, const uint32_t desired,
                                           std::vector<uint32_t> &out, const uint32_t cap) const {
    const auto &op = get_operations()[desired];
    const auto &nodes_path = op_nodes_path(r, desired);
    const auto &poses_path = op_poses_path(r, desired);

    const auto add_unique = [&](const uint32_t owner) {
        if (owner == static_cast<uint32_t>(-1) || owner == r || owner >= robots.size()) {
            return;
        }
        if (robots[owner].is_disable()) {
            return;
        }
        if (owner < skipped_init_.size() && skipped_init_[owner]) {
            return;
        }
        if (out.size() >= cap) {
            return;
        }
        if (std::find(out.begin(), out.end(), owner) != out.end()) {
            return;
        }
        out.push_back(owner);
    };

    uint32_t prev_node = robots[r].node;
    for (uint32_t depth = 0; depth < get_config().planner.epibt.depth; depth++) {
        const uint32_t to_pos = poses_path[depth];
        const uint32_t to_node = nodes_path[depth];
        if (to_pos != 0) {
            add_unique(shared_slot_load(kSlotKindPos,
                                        static_cast<uint64_t>(to_pos) * used_pos_cols_ + depth));
        }
        if (op[depth] == ActionType::FORWARD) {
            const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id: dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                add_unique(shared_slot_load(
                        kSlotKindEdge, static_cast<uint64_t>(edge_id) * used_edge_cols_ + depth));
            }
        }
        prev_node = to_node;
    }
}

// Дополняет ctx.set_agents агентами Chebyshev-окна (владельцы used_pos по ВСЕМ
// depth-слоям, в отличие от depth-0 у run_cluster_chain) с claim'ом каждого.
void PEPIBTX_LNS2::collect_window_agents(WorkerContext &ctx, const uint32_t center_row,
                                         const uint32_t center_col, const uint32_t radius,
                                         const uint32_t cap) {
    const uint32_t map_rows = get_map().get_rows();
    const uint32_t map_cols = get_map().get_cols();
    const uint32_t depth_total = get_config().planner.epibt.depth;
    for (int32_t dx = -static_cast<int32_t>(radius);
         dx <= static_cast<int32_t>(radius) && ctx.set_agents.size() < cap; dx++) {
        for (int32_t dy = -static_cast<int32_t>(radius);
             dy <= static_cast<int32_t>(radius) && ctx.set_agents.size() < cap; dy++) {
            const int32_t x = static_cast<int32_t>(center_row) + dx;
            const int32_t y = static_cast<int32_t>(center_col) + dy;
            if (x < 0 || x >= static_cast<int32_t>(map_rows) ||
                y < 0 || y >= static_cast<int32_t>(map_cols)) {
                continue;
            }
            const uint32_t pos = static_cast<uint32_t>(x) * map_cols + static_cast<uint32_t>(y) + 1;
            for (uint32_t depth = 0; depth < depth_total && ctx.set_agents.size() < cap; depth++) {
                const uint32_t occupant = shared_slot_load(
                        kSlotKindPos, static_cast<uint64_t>(pos) * used_pos_cols_ + depth);
                if (occupant == static_cast<uint32_t>(-1) || occupant >= robots.size()) {
                    continue;
                }
                if (robots[occupant].is_disable()) {
                    continue;
                }
                if (occupant < skipped_init_.size() && skipped_init_[occupant]) {
                    continue;
                }
                if (std::find(ctx.set_agents.begin(), ctx.set_agents.end(), occupant) !=
                    ctx.set_agents.end()) {
                    continue;
                }
                if (!try_claim_agent(ctx, occupant)) {
                    ctx.claim_busy++;
                    continue;
                }
                ctx.set_agents.push_back(occupant);
            }
        }
    }
}

// Выбор оператора. Warm-up: каждый оператор получает минимум попыток, чтобы
// накопить статистику. Дальше вес = закоммиченная дельта на микросекунду
// суммарной стоимости оператора (E[value]/E[cost] по накопленной за solve
// статистике — устойчиво к редким wrote-событиям, в отличие от бинарного
// EMA-reward, который гаснет к floor'у между всплесками). eps-greedy держит
// exploration: условия меняются по ходу solve (WAIT-агенты появляются позже).
uint32_t PEPIBTX_LNS2::pick_alns_operator(WorkerContext &ctx) const {
    const uint32_t warmup_attempts = alns_warmup_attempts();
    uint32_t warmup_candidates[kAlnsOperatorCount];
    uint32_t warmup_count = 0;
    for (uint32_t op = 0; op < kAlnsOperatorCount; op++) {
        if (ctx.op_attempts[op] < warmup_attempts) {
            warmup_candidates[warmup_count] = op;
            warmup_count++;
        }
    }
    if (warmup_count > 0) {
        return warmup_candidates[ctx.rnd.get(0, static_cast<int64_t>(warmup_count) - 1)];
    }
    if (ctx.rnd.get(1, 100) <= alns_explore_percent()) {
        return static_cast<uint32_t>(ctx.rnd.get(0, kAlnsOperatorCount - 1));
    }
    double total_weight = 0.0;
    for (uint32_t op = 0; op < kAlnsOperatorCount; op++) {
        const double weight =
                ctx.op_delta[op] > 0.0
                        ? ctx.op_delta[op] / std::max(ctx.op_time_us[op], 1.0)
                        : 0.0;
        ctx.op_weight[op] = weight;
        total_weight += weight;
    }
    if (total_weight <= 0.0) {
        return static_cast<uint32_t>(ctx.rnd.get(0, kAlnsOperatorCount - 1));
    }
    double u = static_cast<double>(ctx.rnd.get(0, 1'000'000'000)) / 1e9 * total_weight;
    for (uint32_t op = 0; op < kAlnsOperatorCount; op++) {
        u -= ctx.op_weight[op];
        if (u <= 0.0) {
            return op;
        }
    }
    return kAlnsReplace;
}

PEPIBTX_LNS2::AlnsOutcome PEPIBTX_LNS2::outcome_after_commit(
        const WorkerContext &ctx, const uint64_t commits_ok_before) const {
    AlnsOutcome outcome;
    outcome.committed = ctx.commits_ok > commits_ok_before;
    outcome.wrote = outcome.committed && ctx.last_commit_wrote;
    outcome.delta = outcome.wrote ? ctx.score_delta : 0.0;
    return outcome;
}

// D5 (targeted=false): прежний re-place случайного агента. D1 (targeted=true):
// жертва из gap-ранжированного списка. Оба сперва разбирают followup-очередь
// (агенты, только что вытесненные нашей же закоммиченной цепочкой). Random-
// выбор пропускает агентов, уже стоящих на своём лучшем op: их re-place
// гарантированно завершается тем же op'ом (перебор стартует с лучшего, он
// свободен после снятия собственных резерваций) — пустой noop-коммит.
PEPIBTX_LNS2::AlnsOutcome PEPIBTX_LNS2::alns_run_replace(WorkerContext &ctx,
                                                         const bool targeted) {
    uint32_t r = kNoCandidate;
    if (!ctx.follow_up.empty()) {
        r = ctx.follow_up.back();
        ctx.follow_up.pop_back();
    } else if (targeted) {
        r = next_lns_agent();
    }
    if (r == kNoCandidate) {
        for (uint32_t probe = 0; probe < 4; probe++) {
            const uint32_t candidate = static_cast<uint32_t>(
                    ctx.rnd.get(0, static_cast<int64_t>(robots.size()) - 1));
            if (robot_desires[candidate].empty()) {
                continue;
            }
            const uint32_t desired = std::atomic_ref<uint32_t>(shared_desires_[candidate])
                                             .load(std::memory_order_relaxed);
            if (desired == robot_desires[candidate][0]) {
                continue;
            }
            r = candidate;
            break;
        }
        if (r == kNoCandidate) {
            return {};
        }
    }
    if (r < skipped_init_.size() && skipped_init_[r]) {
        return {};
    }
    if (!try_claim_agent(ctx, r)) {
        ctx.claim_busy++;
        return {};
    }
    const uint64_t commits_ok_before = ctx.commits_ok;
    run_chain(ctx, r);
    return outcome_after_commit(ctx, commits_ok_before);
}

// D2: WAIT-якорь + владельцы ресурсов его лучших op'ов — совместная
// перестройка того, что реально держит застрявшего агента.
PEPIBTX_LNS2::AlnsOutcome PEPIBTX_LNS2::alns_run_stuck_chain(WorkerContext &ctx) {
    const uint32_t anchor = next_wait_agent(ctx);
    if (anchor == kNoCandidate || anchor >= robots.size()) {
        return {};
    }
    if (anchor < skipped_init_.size() && skipped_init_[anchor]) {
        return {};
    }
    if (robot_desires[anchor].empty()) {
        return {};
    }
    if (!try_claim_agent(ctx, anchor)) {
        ctx.claim_busy++;
        return {};
    }
    const uint32_t cap = alns_set_cap();
    ctx.blockers.clear();
    const uint32_t top_ops =
            std::min<uint32_t>(3, static_cast<uint32_t>(robot_desires[anchor].size()));
    for (uint32_t j = 0; j < top_ops && ctx.blockers.size() + 1 < cap; j++) {
        collect_blockers_shared(anchor, robot_desires[anchor][j], ctx.blockers, cap - 1);
    }
    ctx.set_agents.clear();
    ctx.set_agents.push_back(anchor);
    for (const uint32_t blocker: ctx.blockers) {
        if (!try_claim_agent(ctx, blocker)) {
            ctx.claim_busy++;
            continue;
        }
        ctx.set_agents.push_back(blocker);
    }
    if (ctx.set_agents.size() < 2) {
        return {};
    }
    return run_set_chain(ctx);
}

// D3: совместная перестройка окна вокруг горячей клетки congestion-EMA;
// без EMA (congestion_lambda=0) — окно вокруг случайного WAIT-агента.
PEPIBTX_LNS2::AlnsOutcome PEPIBTX_LNS2::alns_run_hotspot(WorkerContext &ctx) {
    uint32_t center_row = 0;
    uint32_t center_col = 0;
    if (!hotspot_cells_.empty()) {
        const uint32_t i = static_cast<uint32_t>(
                ctx.rnd.get(0, static_cast<int64_t>(hotspot_cells_.size()) - 1));
        const uint32_t cell = hotspot_cells_[i];
        if (cell == 0) {
            return {};
        }
        const uint32_t map_cols = get_map().get_cols();
        center_row = (cell - 1) / map_cols;
        center_col = (cell - 1) % map_cols;
    } else {
        const uint32_t anchor = next_wait_agent(ctx);
        if (anchor == kNoCandidate || anchor >= robots.size()) {
            return {};
        }
        const Position anchor_pos = get_graph().get_pos(robots[anchor].node);
        center_row = anchor_pos.get_row();
        center_col = anchor_pos.get_col();
    }
    ctx.set_agents.clear();
    collect_window_agents(ctx, center_row, center_col, alns_hot_radius(), alns_set_cap());
    if (ctx.set_agents.size() < 2) {
        return {};
    }
    return run_set_chain(ctx);
}

// D4: окно вокруг gap-якоря (все depth-слои). Отличие от run_cluster_chain —
// multi-order repair с push-chain'ами вместо first-fit greedy.
PEPIBTX_LNS2::AlnsOutcome PEPIBTX_LNS2::alns_run_cluster(WorkerContext &ctx) {
    uint32_t anchor = alns_cluster_wait_anchor() ? next_wait_agent(ctx) : kNoCandidate;
    if (anchor == kNoCandidate) {
        anchor = next_lns_agent();
    }
    if (anchor == kNoCandidate) {
        anchor = static_cast<uint32_t>(ctx.rnd.get(0, static_cast<int64_t>(robots.size()) - 1));
    }
    if (anchor < skipped_init_.size() && skipped_init_[anchor]) {
        return {};
    }
    if (!try_claim_agent(ctx, anchor)) {
        ctx.claim_busy++;
        return {};
    }
    const Position anchor_pos = get_graph().get_pos(robots[anchor].node);
    ctx.set_agents.clear();
    ctx.set_agents.push_back(anchor);
    collect_window_agents(ctx, anchor_pos.get_row(), anchor_pos.get_col(), mt_cluster_radius(),
                          alns_set_cap());
    if (ctx.set_agents.size() < 2) {
        return {};
    }
    return run_set_chain(ctx);
}

// Один вариант совместной перестройки: снять пути всего набора, вставить в
// заданном порядке (push-chain'ы разрешены — try_build_chain с suppress_
// consider принимает первый достижимый op), непоместившиеся — WAIT-fallback.
bool PEPIBTX_LNS2::build_set_variant(WorkerContext &ctx,
                                     const std::vector<uint32_t> &order_agents) {
    ctx.overlay.begin_chain();
    ctx.score_delta = 0.0;
    ctx.visited_counter++;
    for (const uint32_t r: order_agents) {
        if (!chain_remove_path(ctx, r)) {
            return false;
        }
    }
    for (const uint32_t r: order_agents) {
        uint32_t counter = 0;
        const RetType result = try_build_chain(ctx, r, counter);
        if (result == RetType::ACCEPTED) {
            continue;
        }
        // WAIT-fallback допустим ТОЛЬКО после FAILED: op не нашёлся, но все
        // push-откаты прошли и overlay целостен. REJECTED — цепочка внутренне
        // сломана (stale-store на полу-откате / end_time из глубины рекурсии),
        // достраивать вариант поверх — коммит infeasible-плана.
        if (result != RetType::FAILED) {
            return false;
        }
        if (ctx.overlay.overflowed()) {
            ctx.overlay_overflows++;
            return false;
        }
        if (alns_no_new_wait() && chain_load_desires(ctx, r) != 0) {
            return false;
        }
        if (!chain_store_desires(ctx, r, 0)) {
            return false;
        }
        if (chain_get_used(ctx, r) != static_cast<uint32_t>(-1)) {
            return false;
        }
        if (!chain_add_path(ctx, r)) {
            return false;
        }
    }
    if (ctx.overlay.overflowed()) {
        ctx.overlay_overflows++;
        return false;
    }
    return true;
}

// Multi-order repair набора ctx.set_agents: V вариантов порядка вставки,
// каждый строится в свежем overlay поверх текущего shared-состояния; лучший
// по дельте вариант проигрывается заново (если он не последний собранный) и
// коммитится через общий validate-путь. Гонки с соседними коммитами ловит
// base-валидация commit_chain.
PEPIBTX_LNS2::AlnsOutcome PEPIBTX_LNS2::run_set_chain(WorkerContext &ctx) {
    const uint32_t variants = std::max<uint32_t>(1, alns_orders());
    const bool regret_order = lns_regret_order();
    ctx.suppress_consider = true;
    bool have_best = false;
    bool last_built_is_best = false;
    double best_delta = 0.0;
    ctx.best_order.clear();
    for (uint32_t v = 0; v < variants; v++) {
        if (planner_deadline_reached(end_time)) {
            break;
        }
        ctx.set_order.assign(ctx.set_agents.begin(), ctx.set_agents.end());
        if (v == 0 && regret_order) {
            // regret(r) = smart_dist(2-й лучший op) − smart_dist(лучший op) ≥ 0: цена
            // недополучения лучшего op. Максимальный regret вставляем первым. robot_desires
            // отсортирован по smart_dist asc ([0]=лучший). <2 кандидатов → regret 0.
            const auto set_regret = [&](uint32_t r) -> int64_t {
                const auto &desires_pool = robot_desires[r];
                if (desires_pool.size() < 2) {
                    return 0;
                }
                return get_smart_dist(r, desires_pool[1]) - get_smart_dist(r, desires_pool[0]);
            };
            std::stable_sort(ctx.set_order.begin(), ctx.set_order.end(),
                             [&](uint32_t a, uint32_t b) { return set_regret(a) > set_regret(b); });
        } else if (v > 0) {
            std::shuffle(ctx.set_order.begin(), ctx.set_order.end(), ctx.rnd.generator);
        }
        last_built_is_best = false;
        if (!build_set_variant(ctx, ctx.set_order)) {
            continue;
        }
        if (!have_best || ctx.score_delta > best_delta) {
            have_best = true;
            best_delta = ctx.score_delta;
            ctx.best_order.assign(ctx.set_order.begin(), ctx.set_order.end());
            last_built_is_best = true;
        }
    }
    if (have_best && !last_built_is_best) {
        have_best = build_set_variant(ctx, ctx.best_order);
    }
    ctx.suppress_consider = false;
    if (!have_best || !chain_consider(ctx)) {
        return {};
    }
    ctx.chains_accepted++;
    const uint64_t commits_ok_before = ctx.commits_ok;
    if (commit_chain(ctx)) {
        ctx.commits_ok++;
        ctx.committed_delta += ctx.score_delta;
        if (!ctx.last_commit_wrote) {
            ctx.commits_noop++;
        } else {
            for (const uint32_t moved: ctx.claimed_agents) {
                if (std::find(ctx.set_agents.begin(), ctx.set_agents.end(), moved) ==
                    ctx.set_agents.end()) {
                    ctx.follow_up.push_back(moved);
                }
            }
            if (lns_wake_queue()) {
                enqueue_wake_neighbors(ctx);
            }
            if (ctx.follow_up.size() > 256) {
                ctx.follow_up.erase(ctx.follow_up.begin(),
                                    ctx.follow_up.begin() +
                                            static_cast<long>(ctx.follow_up.size()) - 128);
            }
        }
    } else {
        ctx.commits_failed++;
    }
    return outcome_after_commit(ctx, commits_ok_before);
}

// ALNS-цикл воркера: roulette-выбор оператора по адаптивным весам → исполнение
// → обновление веса по фактической пользе на миллисекунду. Замер времени
// включает release claim'ов — это честная стоимость попытки.
void PEPIBTX_LNS2::worker_loop_alns(WorkerContext &ctx) {
    while (!planner_deadline_reached(end_time)) {
        ctx.iterations++;
        const uint32_t op = pick_alns_operator(ctx);
        Timer op_timer;
        AlnsOutcome outcome;
        switch (op) {
            case kAlnsReplace:
                outcome = alns_run_replace(ctx, false);
                break;
            case kAlnsGapTarget:
                outcome = alns_run_replace(ctx, true);
                break;
            case kAlnsStuckChain:
                outcome = alns_run_stuck_chain(ctx);
                break;
            case kAlnsHotspot:
                outcome = alns_run_hotspot(ctx);
                break;
            default:
                outcome = alns_run_cluster(ctx);
                break;
        }
        release_claimed_agents(ctx);
        const double elapsed_us = static_cast<double>(op_timer.get_ns()) / 1000.0;
        ctx.op_attempts[op]++;
        ctx.op_time_us[op] += elapsed_us;
        if (outcome.wrote) {
            ctx.op_wrote[op]++;
            ctx.op_delta[op] += outcome.delta;
        }
    }
}

uint32_t PEPIBTX_LNS2::next_lns_agent() {
    const uint32_t i = candidate_cursor_.fetch_add(1, std::memory_order_relaxed);
    if (i < candidates_count_.load(std::memory_order_acquire)) {
        return lns_candidates_[i].load(std::memory_order_relaxed);
    }
    const int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(
                                   get_now().time_since_epoch())
                                   .count();
    if (now_us < next_rebuild_allowed_us_.load(std::memory_order_relaxed)) {
        return kNoCandidate;
    }
    std::unique_lock<std::mutex> lock(candidates_rebuild_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
        return kNoCandidate;
    }
    if (candidate_cursor_.load(std::memory_order_relaxed) <
        candidates_count_.load(std::memory_order_relaxed)) {
        return kNoCandidate;
    }
    rebuild_lns_candidates();
    next_rebuild_allowed_us_.store(now_us + kCandidateRebuildCooldownUs,
                                   std::memory_order_relaxed);
    return kNoCandidate;
}

// LNS-03 wake-queue: пройти touched POS-слоты только что закоммиченного overlay,
// найти освобождённые клетки (base — реальный агент, cur != base) и разбудить
// depth-0 occupant'ов их 4-связных соседей (если сосед не на своём лучшем op —
// иначе re-place гарантированный no-op). Хинты идут в LIFO ctx.follow_up: разбираются
// операторами replace/gap следующими. Читает shared used_pos сырым atomic'ом —
// вне commit_mutex_ допустимо, устаревший occupant даст лишь дешёвую no-op цепочку.
void PEPIBTX_LNS2::enqueue_wake_neighbors(WorkerContext &ctx) {
    const uint32_t robot_count = static_cast<uint32_t>(robots.size());
    const uint32_t map_rows = get_map().get_rows();
    const uint32_t map_cols = get_map().get_cols();
    static constexpr int32_t kNeighborRow[4] = {-1, 1, 0, 0};
    static constexpr int32_t kNeighborCol[4] = {0, 0, -1, 1};
    for (const uint32_t index: ctx.overlay.touched_indices()) {
        const ChainOverlay::Entry &entry = ctx.overlay.entry_at(index);
        if (slot_key_kind(entry.key) != kSlotKindPos) {
            continue;
        }
        if (entry.cur_value == entry.base_value) {
            continue;
        }
        if (entry.base_value == static_cast<uint32_t>(-1) || entry.base_value >= robot_count) {
            continue;
        }
        const uint32_t pos = static_cast<uint32_t>(slot_key_linear(entry.key) / used_pos_cols_);
        if (pos == 0) {
            continue;
        }
        const int32_t row = static_cast<int32_t>((pos - 1) / map_cols);
        const int32_t col = static_cast<int32_t>((pos - 1) % map_cols);
        for (uint32_t dir = 0; dir < 4; dir++) {
            const int32_t neighbor_row = row + kNeighborRow[dir];
            const int32_t neighbor_col = col + kNeighborCol[dir];
            if (neighbor_row < 0 || neighbor_row >= static_cast<int32_t>(map_rows) ||
                neighbor_col < 0 || neighbor_col >= static_cast<int32_t>(map_cols)) {
                continue;
            }
            const uint32_t neighbor_pos = static_cast<uint32_t>(neighbor_row) * map_cols +
                                          static_cast<uint32_t>(neighbor_col) + 1;
            const uint32_t occupant = shared_slot_load(
                    kSlotKindPos, static_cast<uint64_t>(neighbor_pos) * used_pos_cols_ + 0);
            if (occupant == static_cast<uint32_t>(-1) || occupant >= robot_count) {
                continue;
            }
            if (robots[occupant].is_disable() || robot_desires[occupant].empty()) {
                continue;
            }
            if (occupant < skipped_init_.size() && skipped_init_[occupant]) {
                continue;
            }
            const uint32_t occupant_desired = std::atomic_ref<uint32_t>(shared_desires_[occupant])
                                                      .load(std::memory_order_relaxed);
            if (occupant_desired == robot_desires[occupant][0]) {
                continue;
            }
            ctx.follow_up.push_back(occupant);
        }
    }
}

// Кластерная перестройка в ОДНОМ chain-оверлее: claim якоря и соседей
// (владельцы depth-0 клеток Chebyshev-окна — O(окна) атомарных чтений),
// совместный remove, затем greedy-repair каждого (первый свободный op из
// robot_desires, иначе WAIT-op 0; без push-chain — свобода появляется от
// снятия всего кластера). Accept — суммарная дельта через chain_consider.
// Неуспех любого шага → отброс оверлея (общее состояние не тронуто).
void PEPIBTX_LNS2::run_cluster_chain(WorkerContext &ctx, uint32_t anchor) {
    ctx.cluster_attempts++;
    ctx.overlay.begin_chain();
    ctx.score_delta = 0.0;

    const uint32_t radius = mt_cluster_radius();
    const uint32_t cluster_k = mt_cluster_k();
    const Position anchor_pos = get_graph().get_pos(robots[anchor].node);
    const uint32_t map_rows = get_map().get_rows();
    const uint32_t map_cols = get_map().get_cols();

    std::vector<uint32_t> cluster;
    cluster.reserve(cluster_k);
    cluster.push_back(anchor);
    for (int32_t dx = -static_cast<int32_t>(radius);
         dx <= static_cast<int32_t>(radius) && cluster.size() < cluster_k; dx++) {
        for (int32_t dy = -static_cast<int32_t>(radius);
             dy <= static_cast<int32_t>(radius) && cluster.size() < cluster_k; dy++) {
            if (dx == 0 && dy == 0) {
                continue;
            }
            const int32_t x = static_cast<int32_t>(anchor_pos.get_row()) + dx;
            const int32_t y = static_cast<int32_t>(anchor_pos.get_col()) + dy;
            if (x < 0 || x >= static_cast<int32_t>(map_rows) ||
                y < 0 || y >= static_cast<int32_t>(map_cols)) {
                continue;
            }
            const uint32_t pos = static_cast<uint32_t>(x) * map_cols + static_cast<uint32_t>(y) + 1;
            const uint64_t linear = static_cast<uint64_t>(pos) * used_pos_cols_ + 0;
            const uint32_t occupant = shared_slot_load(kSlotKindPos, linear);
            if (occupant == static_cast<uint32_t>(-1) || occupant == anchor ||
                occupant >= robots.size()) {
                continue;
            }
            if (occupant < skipped_init_.size() && skipped_init_[occupant]) {
                continue;
            }
            if (std::find(cluster.begin(), cluster.end(), occupant) != cluster.end()) {
                continue;
            }
            if (!try_claim_agent(ctx, occupant)) {
                ctx.claim_busy++;
                continue;
            }
            cluster.push_back(occupant);
        }
    }
    if (cluster.size() < 2) {
        return;
    }

    for (const uint32_t a: cluster) {
        if (!chain_remove_path(ctx, a)) {
            return;
        }
    }
    for (const uint32_t a: cluster) {
        bool placed = false;
        for (const uint32_t cand: robot_desires[a]) {
            if (!chain_store_desires(ctx, a, cand)) {
                return;
            }
            if (chain_get_used(ctx, a) == static_cast<uint32_t>(-1)) {
                if (!chain_add_path(ctx, a)) {
                    return;
                }
                placed = true;
                break;
            }
        }
        if (!placed) {
            if (!chain_store_desires(ctx, a, 0)) {
                return;
            }
            if (chain_get_used(ctx, a) != static_cast<uint32_t>(-1) ||
                !chain_add_path(ctx, a)) {
                return;
            }
        }
    }
    if (ctx.overlay.overflowed()) {
        ctx.overlay_overflows++;
        return;
    }
    if (!chain_consider(ctx)) {
        return;
    }
    ctx.chains_accepted++;
    if (commit_chain(ctx)) {
        ctx.commits_ok++;
        ctx.committed_delta += ctx.score_delta;
        if (!ctx.last_commit_wrote) {
            ctx.commits_noop++;
        } else {
            ctx.cluster_commits++;
        }
    } else {
        ctx.commits_failed++;
    }
}

void PEPIBTX_LNS2::worker_loop_mt(WorkerContext &ctx) {
    const uint32_t robot_count = static_cast<uint32_t>(robots.size());
    const bool use_selector = lns_selector_enabled();
    const bool use_followup = lns_followup_enabled();
    const uint64_t explore_period = lns_selector_explore_period();
    const uint32_t cluster_prob_inv = mt_cluster_prob_inv();
    const bool skip_on_best = lns_skip_on_best();

    while (!planner_deadline_reached(end_time)) {
        ctx.iterations++;
        uint32_t r = kNoCandidate;
        if (use_followup && !ctx.follow_up.empty()) {
            r = ctx.follow_up.back();
            ctx.follow_up.pop_back();
        } else if (use_selector &&
                   (explore_period == 0 || ctx.iterations % explore_period != 0)) {
            r = next_lns_agent();
        }
        if (r == kNoCandidate) {
            r = static_cast<uint32_t>(
                    ctx.rnd.get(0, static_cast<int64_t>(robot_count) - 1));
        }
        if (r < skipped_init_.size() && skipped_init_[r]) {
            continue;
        }
        const bool cluster_iter =
                cluster_prob_inv > 0 && ctx.iterations % cluster_prob_inv == 0;
        // LNS-02 skip-on-best: агент уже на лучшем op → single-agent run_chain =
        // гарантированный no-op (снять путь → op свободен → вернуть тот же op, delta 0).
        // O(1) relaxed-чтение shared_desires_ ДО дорогого claim+overlay экономит бюджет.
        // Disable/пустой пул — тоже гарантированный no-op. cluster-итерации НЕ скипаем
        // (destroy соседей может помочь при on-best якоре).
        if (skip_on_best && !cluster_iter) {
            if (robots[r].is_disable() || robot_desires[r].empty()) {
                continue;
            }
            const uint32_t current_op = std::atomic_ref<uint32_t>(shared_desires_[r])
                                                .load(std::memory_order_relaxed);
            if (current_op == robot_desires[r][0]) {
                continue;
            }
        }
        if (!try_claim_agent(ctx, r)) {
            ctx.claim_busy++;
            continue;
        }
        if (cluster_iter) {
            run_cluster_chain(ctx, r);
        } else {
            run_chain(ctx, r);
        }
        release_claimed_agents(ctx);
    }
}

// Фаза постройки: воркер тянет агентов из общего atomic-курсора round_cursor_ по
// priority-порядку order, пока курсор не пройдёт order целиком (раунд) или не
// истечёт end_time. На каждого — claim + run_chain (коммитит лишь строгие
// улучшения, см. run_chain под construction_active_). claim-busy агент
// пропускается в этом раунде (получит шанс в следующем). wait_retry_round
// (LORR_PEPIBTX_CONSTRUCT_WAIT_RETRY, раунды 2+): обрабатываются только агенты
// с WAIT-первым действием — остальные уже размещены, полный проход по ним
// стоит O(N) и почти не двигает score.
void PEPIBTX_LNS2::construct_worker_loop(WorkerContext &ctx, const bool wait_retry_round) {
    const uint32_t order_size = static_cast<uint32_t>(order.size());
    while (!planner_deadline_reached(end_time)) {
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
        if (wait_retry_round) {
            const uint32_t desired =
                    std::atomic_ref<uint32_t>(shared_desires_[r]).load(std::memory_order_relaxed);
            if (get_operations()[desired][0] != ActionType::WAIT) {
                continue;
            }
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

    if (lns_candidates_ == nullptr || lns_candidates_capacity_ != robot_count) {
        lns_candidates_ = std::make_unique<std::atomic<uint32_t>[]>(robot_count);
        lns_candidates_capacity_ = robot_count;
    }
    candidates_count_.store(0, std::memory_order_relaxed);
    candidate_cursor_.store(0, std::memory_order_relaxed);
    next_rebuild_allowed_us_.store(0, std::memory_order_relaxed);

    if (wait_candidates_ == nullptr || wait_candidates_capacity_ != robot_count) {
        wait_candidates_ = std::make_unique<std::atomic<uint32_t>[]>(robot_count);
        wait_candidates_capacity_ = robot_count;
    }
    wait_count_.store(0, std::memory_order_relaxed);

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
        ctx.commits_noop = 0;
        ctx.claim_busy = 0;
        ctx.overlay_overflows = 0;
        ctx.stale_aborts = 0;
        ctx.cluster_attempts = 0;
        ctx.cluster_commits = 0;
        ctx.committed_delta = 0.0;
        ctx.last_commit_wrote = false;
        ctx.follow_up.clear();

        // Лестница acceptance-температур ALNS: воркер 0 — strict hill-climb,
        // дальше линейный рост до base-tol. Не-ALNS: единый глобальный tol
        // (прежнее поведение chain_consider).
        const double ladder_base = alns_enabled() ? alns_base_tol() : lns_anneal_tol();
        ctx.accept_tol = (alns_enabled() && worker_count > 1)
                                 ? ladder_base * i / (worker_count - 1)
                                 : ladder_base;
        ctx.op_weight.fill(0.0);
        ctx.op_attempts.fill(0);
        ctx.op_wrote.fill(0);
        ctx.op_delta.fill(0.0);
        ctx.op_time_us.fill(0.0);
        ctx.set_agents.clear();
        ctx.set_order.clear();
        ctx.best_order.clear();
        ctx.blockers.clear();
        ctx.suppress_consider = false;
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
    reset_recursion_total();
    const uint32_t K_threads = threads_;
    // reservation_mode!=0 (per-tick/tick-true) расширяет used_pos/used_edge до
    // time_slots колонок, а MT-chain ниже линеаризует used_pos по фикс.
    // used_pos_cols_=depth (to_pos*cols+depth) → несовместимо. K<=1 → воркеры не
    // нужны. Оба случая → single-thread fallback: EPIBTX_LNS::solve
    // (постройка+LNS) при do_lns_phase_, иначе EPIBTX::solve (только постройка).
    if (K_threads <= 1 || get_config().planner.epibtx.reservation_mode != 0u) {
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

    // MT-путь не проходит через EPIBTX::solve → его фазовый таймер solve-loop
    // не меряется и не сбрасывается (persistent-инстанс копил бы старое значение).
    // Меряем оба MT-этапа (construction + LNS) в тот же счётчик.
    LORR_STAT(phase_solve_loop_us_ = 0);
    Timer solve_mt_timer;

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
    mt_construct_time_ms_ = 0.0;
    mt_lns_time_ms_ = 0.0;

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
    // priority-проход (разблокирует tunnel/maze), 2..k = wait-retry
    // (LORR_PEPIBTX_CONSTRUCT_WAIT_RETRY: только WAIT-агенты, иначе полный проход);
    // дальше отдаём бюджет LNS. 0-write early-stop срабатывает раньше на
    // сходящихся картах; LORR_PEPIBTX_CONSTRUCT_SCORE_EPS дополнительно
    // останавливает раунды, переставшие двигать score.
    const uint32_t max_rounds = 4u;
    Timer construct_timer;
    if (st_construct_enabled()) {
        // Серийная постройка (multi-pass + wait-retry внутри EPIBTX::solve) —
        // качественнее MT-feasibility-раундов на плотных картах; воркеры дальше
        // получают только LNS-фазу. round_count_ остаётся 0 (маркер режима в mt_rounds).
        construction_active_ = false;
        EPIBTX::solve_multipass();
    } else {
        while (!planner_deadline_reached(end_time)) {
            round_cursor_.store(0, std::memory_order_relaxed);
            round_progress_.store(0, std::memory_order_relaxed);
            const double round_score_before = cur_score;
            const bool wait_retry_round = construct_wait_retry_enabled() && round_count_ > 0;
            launch_threads(K_threads, [this, wait_retry_round](uint32_t thread_index) {
                construct_worker_loop(*worker_contexts_[thread_index], wait_retry_round);
            });
            round_count_++;
            if (round_progress_.load(std::memory_order_relaxed) == 0 ||
                round_count_ >= max_rounds) {
                break;
            }
            const double score_eps = construct_score_eps();
            if (score_eps > 0.0 && cur_score - round_score_before < score_eps) {
                break;
            }
        }
    }
    construction_active_ = false;
    mt_construct_time_ms_ = static_cast<double>(construct_timer.get_ns()) / 1e6;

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
        if (lns_selector_enabled() || alns_enabled()) {
            std::lock_guard<std::mutex> lock(candidates_rebuild_mutex_);
            rebuild_lns_candidates();
            next_rebuild_allowed_us_.store(0, std::memory_order_relaxed);
        }
        if (alns_enabled()) {
            collect_hotspot_cells();
        }
        best_valid_ = false;
        if (best_snapshot_active()) {
            // Стартовый снапшот = построенное состояние: anneal не может
            // финишировать хуже базы даже при неудачном блуждании.
            std::lock_guard<std::mutex> lock(commit_mutex_);
            next_best_snapshot_us_ = 0;
            snapshot_best_if_due_locked();
        }
        Timer lns_timer;
        launch_threads(K_threads, [this](uint32_t thread_index) {
            if (alns_enabled()) {
                worker_loop_alns(*worker_contexts_[thread_index]);
            } else {
                worker_loop_mt(*worker_contexts_[thread_index]);
            }
        });
        if (best_snapshot_active()) {
            restore_best_after_lns();
        }
        mt_lns_time_ms_ = static_cast<double>(lns_timer.get_ns()) / 1e6;
    }

    LORR_STAT(phase_solve_loop_us_ += solve_mt_timer.get_ns() / 1000);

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
        if (alns_enabled()) {
            static const char *kOpNames[kAlnsOperatorCount] = {"replace", "gap", "stuck",
                                                               "hot", "cluster"};
            for (uint32_t op = 0; op < kAlnsOperatorCount; op++) {
                uint64_t attempts = 0;
                uint64_t wrote = 0;
                double delta = 0.0;
                double time_us = 0.0;
                for (uint32_t i = 0; i < K_threads; i++) {
                    const WorkerContext &ctx = *worker_contexts_[i];
                    attempts += ctx.op_attempts[op];
                    wrote += ctx.op_wrote[op];
                    delta += ctx.op_delta[op];
                    time_us += ctx.op_time_us[op];
                }
                double weight_min = std::numeric_limits<double>::max();
                double weight_max = 0.0;
                double weight_sum = 0.0;
                for (uint32_t i = 0; i < K_threads; i++) {
                    const double weight = worker_contexts_[i]->op_weight[op];
                    weight_min = std::min(weight_min, weight);
                    weight_max = std::max(weight_max, weight);
                    weight_sum += weight;
                }
                LOG(PLAN, DEBUG,
                    "[pepibtx_lns2] alns op=", kOpNames[op],
                    " attempts=", static_cast<unsigned long long>(attempts),
                    " wrote=", static_cast<unsigned long long>(wrote),
                    " delta=", delta,
                    " time_ms=", time_us / 1000.0,
                    " w_avg=", weight_sum / K_threads,
                    " w_min=", weight_min, " w_max=", weight_max);
            }
        }
    }
}

} // namespace straple
