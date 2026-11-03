#include <planner/epibt/operations.hpp>

#include <environment/position.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>

#include <algorithm>
#include <fstream>
#include <set>
#include <sstream>
#include <tuple>
#include <vector>


namespace straple {

// EPIBT depth берётся напрямую из get_config().planner.epibt.depth
// (см. utils/config.hpp).

class OperationsGenerator {
    std::vector<Operation> pool;

    void generate(Operation &op, uint32_t i);

public:
    std::vector<Operation> get();
};

static bool verify_operation(const Operation &op) {
    // не нужно, чтобы на конце операции были повороты
    // грамотный подсчет веса операции это увидит
    // allow_trailing_turns (research): снять этот фильтр → в пуле появляются
    // спекулятивные trailing-turn операции (CWW/CCW/RRW/FRR/FCW).
    if (!get_config().planner.epibtx.allow_trailing_turns) {
        for (int i = op.size() - 1; i >= 0 && op[i] != ActionType::FORWARD; i--) {
            if (op[i] == ActionType::ROTATE || op[i] == ActionType::COUNTER_ROTATE) {
                return false;
            }
        }
    }
    // операции вида CWR плохие, потому что мы повернулись, прошло пашу шагов и мы повернулись обратно
    for (int i = 0; i < op.size(); i++) {
        for (int j = i + 1; j < op.size() && op[j] != ActionType::FORWARD; j++) {
            if (op[i] == ActionType::ROTATE && op[j] == ActionType::COUNTER_ROTATE) {
                return false;
            }
            if (op[i] == ActionType::COUNTER_ROTATE && op[j] == ActionType::ROTATE) {
                return false;
            }
        }
    }
    // операции вида CWC / RWR (поворот → wait → ещё поворот) теоретически
    // отсекаемые: повороты можно сразу слить, wait не нужен. Но мы их не
    // фильтруем — на практике solver сам выбирает better-scoring альтернативу,
    // и явный фильтр здесь только усложнит generator без выгоды (см. выше
    // фильтр RC/CR — тот критичен из-за противоположных направлений, тут
    // одинаковые направления).

    // операции вида RRR плохие, потому что мы 3 раза крутимся, когда могли 1: CWW
    for (int i = 0; i < op.size(); i++) {
        for (int j = i + 1; j < op.size() && op[j] != ActionType::FORWARD; j++) {
            for (int k = j + 1; k < op.size() && op[k] != ActionType::FORWARD; k++) {
                if ((op[i] == ActionType::ROTATE || op[i] == ActionType::COUNTER_ROTATE) && op[i] == op[j] &&
                    op[j] == op[k]) {
                    return false;
                }
            }
        }
    }

    // операции вида WC плохие, так как мы могли сразу повернуться — отсекаем в
    // обычном режиме. При delay_wait_prefix>0 ИЛИ delay_wait_prefix_adaptive
    // РАЗРЕШАЕМ их (нужны WCF/WRF: агент in_delay форсит W-префикс, но должен
    // доворачиваться к цели во время delay, иначе после X waits остались бы только
    // WWW/WWF без разворота к цели). Adaptive гейтит X per-agent, но пул общий —
    // открываем его так же, как при fixed X>0 (shift-closure сохранён: WCF→CFW,
    // WRF→RFW уже в пуле).
    if (get_config().planner.epibtx.delay_wait_prefix == 0 &&
        !get_config().planner.epibtx.delay_wait_prefix_adaptive) {
        for(int i = 0; i + 1 < op.size(); i++){
            if(op[i] == ActionType::WAIT && (op[i + 1] == ActionType::ROTATE || op[i + 1] == ActionType::COUNTER_ROTATE)){
                return false;
            }
        }
    }
    return true;
}

void OperationsGenerator::generate(Operation &op, uint32_t i) {
    if (i == op.size()) {
        if (verify_operation(op)) {
            pool.push_back(op);
        }
    } else {
        for (int32_t action = 0; action < ACTIONS_NUM; action++) {
            op[i] = static_cast<ActionType>(action);
            generate(op, i + 1);
        }
    }
}

std::vector<Operation> OperationsGenerator::get() {
    Operation op(get_config().planner.epibt.depth, ActionType::WAIT);
    generate(op, 0);

    // planning-39: op_type_neutral убирает ранжирование операций по типу их
    // содержимого. Возврат 0 → stable_sort ниже становится no-op (пул остаётся в
    // порядке генерации), поэтому dedup-репрезентанты и арбитражный `−desired`
    // тай-брейк перестают систематически предпочитать движение/повороты WAIT'у.
    // Default off → байт-в-байт flagship. op0=WWW сохраняется блоком «add WWW» ниже.
    const bool op_type_neutral = get_config().planner.epibtx.op_type_neutral;
    auto get_operation_weight = [&](const Operation &op) {
        if (op_type_neutral) {
            return int64_t{0};
        }
        int64_t score = 0;
        for (uint32_t d = 0; d < op.size(); d++) {
            score += (op[d] == ActionType::FORWARD) * static_cast<int64_t>(op.size() - d + 1) * 10;
            score -= (op[d] == ActionType::WAIT) * static_cast<int64_t>(op.size() - d) * 3;
            score -= (op[d] == ActionType::ROTATE) * static_cast<int64_t>(op.size() - d) * 2;
            score -= (op[d] == ActionType::COUNTER_ROTATE) * static_cast<int64_t>(op.size() - d) * 2;
        }

        return score;
    };
    std::stable_sort(pool.begin(), pool.end(), [&](const auto &lhs, const auto &rhs) {
        return get_operation_weight(lhs) < get_operation_weight(rhs);
    });

    // add WWW
    {
        Operation op(get_config().planner.epibt.depth, ActionType::WAIT);
        auto it = std::find(pool.begin(), pool.end(), op);
        if (it != pool.end()) {
            pool.erase(it);
        }
        pool.insert(pool.begin(), op);
    }

    std::vector<Operation> result;

    using PositionsKey = std::vector<std::pair<uint32_t, uint32_t>>;
    std::set<std::tuple<uint32_t, PositionsKey>> visited;
    for (const auto &operation: pool) {
        PositionsKey positions(get_config().planner.epibt.depth);
        Position p;
        std::set<std::pair<uint32_t, uint32_t>> visited_poses;
        visited_poses.insert({p.get_row(), p.get_col()});
        for (uint32_t d = 0; d < get_config().planner.epibt.depth; d++) {
            p = p.simulate(operation[d]);
            positions[d] = {p.get_row(), p.get_col()};
            visited_poses.insert(positions[d]);
        }
        std::tuple<uint32_t, PositionsKey> kek = {p.get_dir(), positions};
        if (!visited.count(kek)) {
            visited.insert(kek);
            result.push_back(operation);
        }
    }

    return result;
}

std::vector<Operation> &get_operations() {
    static std::vector<Operation> operations;
    return operations;
}

std::vector<std::vector<ActionType>> expand_desires_to_action_horizon(const std::vector<uint32_t> &desires) {
    std::vector<std::vector<ActionType>> out(desires.size());
    const auto &ops = get_operations();
    for (size_t r = 0; r < desires.size(); r++) {
        const uint32_t idx = desires[r];
        ASSERT(idx < ops.size(), 17, "expand_desires_to_action_horizon: invalid desire index");
        const Operation &op = ops[idx];
        uint32_t d = get_operation_depth(idx);
        if (d == 0) {
            out[r].push_back(ActionType::WAIT);
            continue;
        }
        out[r].reserve(static_cast<size_t>(d));
        for (uint32_t t = 0; t < d; t++) {
            out[r].push_back(op[t]);
        }
    }
    return out;
}

static inline std::vector<uint32_t> operation_depth;

uint32_t get_operation_depth(uint32_t index) {
    ASSERT(index < operation_depth.size(), 18, "invalid index");
    ASSERT(operation_depth.size() == get_operations().size(), 19, "unmatch sizes");
    return operation_depth[index];
}

static inline std::vector<uint32_t> operation_next;

uint32_t get_operation_next(uint32_t index) {
    ASSERT(index < operation_next.size(), 20, "invalid index");
    ASSERT(operation_next.size() == get_operations().size(), 21, "unmatch sizes");
    return operation_next[index];
}

void init_operations() {
    get_operations() = OperationsGenerator().get();

    auto get_operation_depth = [&](const Operation &op) {
        uint32_t d = op.size();
        for (; d > 0 && op[d - 1] == ActionType::WAIT; d--) {
        }
        return d;
    };

    const uint32_t op_depth = get_config().planner.epibt.depth;
    using PositionsKey = std::vector<std::pair<uint32_t, uint32_t>>;
    auto state_of = [&](const Operation &o) {
        PositionsKey positions(op_depth);
        Position p;
        for (uint32_t d = 0; d < op_depth; d++) {
            p = p.simulate(o[d]);
            positions[d] = {p.get_row(), p.get_col()};
        }
        return std::make_tuple(p.get_dir(), positions);
    };

    auto get_operation_next = [&](Operation original) {
        // ABC -> BCW

        Operation op = original;
        for (uint32_t i = 0; i + 1 < op_depth; i++) {
            op[i] = op[i + 1];
        }
        op.back() = ActionType::WAIT;
        for (uint32_t i = 0; i < get_operations().size(); i++) {
            if (get_operations()[i] == op) {
                return i;
            }
        }
        // dedup (в get()) оставляет ОДНУ операцию на состояние (final_dir,
        // positions). При allow_trailing_turns разные op делят состояние (RRW ≡
        // CCW — «разворот 180° стоя»), и точный shifted-op мог быть вытеснен
        // эквивалентом. Ищем по состоянию — семантически next = состояние после
        // сдвига, конкретная строка действий неважна.
        const auto target_state = state_of(op);
        for (uint32_t i = 0; i < get_operations().size(); i++) {
            if (state_of(get_operations()[i]) == target_state) {
                return i;
            }
        }
        std::string original_str;
        std::string shifted_str;
        for (const ActionType action: original) {
            original_str += action_to_char(action);
        }
        for (const ActionType action: op) {
            shifted_str += action_to_char(action);
        }
        FAILED_ASSERT(25, "init_operations: shift closure broken: op " + original_str +
                                  " has no shifted version " + shifted_str +
                                  " in pool (verify_operation likely changed)");
        return uint32_t();
    };

    operation_depth.resize(get_operations().size());
    operation_next.resize(get_operations().size());
    for (uint32_t i = 0; i < get_operations().size(); i++) {
        operation_next[i] = get_operation_next(get_operations()[i]);
        uint32_t d = get_operation_depth(get_operations()[i]);
        operation_depth[i] = d;
    }
}

std::ostream &operator<<(std::ostream &output, const Operation &op) {
    for (auto action: op) {
        output << action_to_char(action);
    }
    return output;
}

std::istream &operator>>(std::istream &input, Operation &op) {
    for (auto &action: op) {
        char symbol;
        input >> symbol;
        action = char_to_action(symbol);
    }
    return input;
}

} // namespace straple
