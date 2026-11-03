// Юнит-тест для solution/src/environment/heuristic_matrix.*.
//
// Что проверяем:
//   1. HeuristicMatrixPrecomputed и HeuristicMatrixLazy выдают одинаковые
//      расстояния как между собой, так и относительно эталонной heap-Дейкстры,
//      написанной прямо здесь в файле.
//   2. Корректность как BFS-ветки (max_weight == 1), так и Dial-ветки
//      (max_weight > 1) в build_row().
//   3. Инкрементальный API HeuristicMatrixLazy: add_target / remove_target /
//      sync_targets() оставляют матрицу в том же состоянии, что и полная
//      пересборка с нуля.
//
// Карты задаются руками, через Map::load_from_lorr_grid (0 = free, 1 = obstacle).
// GraphGuidance строится либо с равными весами (uniform, max_weight == 1),
// либо через set_grid() (max_weight посчитается в конструкторе HM через
// compute_max_weight(graph) и окажется равным наибольшему весу ребра в
// graph_guidance.cpp — порядка сотен).

#include <environment/action_model.hpp>
#include <environment/graph.hpp>
#include <environment/graph_guidance.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/map.hpp>
#include <environment/position.hpp>

#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <queue>
#include <random>
#include <string>
#include <utility>
#include <vector>


namespace {

using namespace straple;

constexpr uint32_t kInvalid = std::numeric_limits<uint32_t>::max();

// Эталонная Дейкстра на heap'е поверх того же обращённого графа, который
// обходит HeuristicMatrixBase::build_row. Сравнительный базис для unit-теста:
// если bucket-версия начнёт расходиться с этим референсом — ассерт упадёт.
std::vector<uint32_t> reference_dijkstra(uint32_t source_pos, const Graph &graph) {
    std::vector<uint32_t> dists(graph.get_nodes_size(), kInvalid);

    std::priority_queue<std::pair<uint32_t, uint32_t>,
                        std::vector<std::pair<uint32_t, uint32_t>>,
                        std::greater<>>
            heap;

    std::vector<bool> visited(graph.get_nodes_size());

    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
        heap.push({0, graph.get_node(Position(source_pos, dir))});
    }

    while (!heap.empty()) {
        auto [dist, node] = heap.top();
        heap.pop();

        if (visited[node]) {
            continue;
        }
        visited[node] = true;
        dists[node] = dist;

        for (uint32_t action = 0; action < ACTIONS_NUM - 1; action++) {
            uint32_t to = 0;
            if (action == 0) {
                to = graph.get_to_node(node, 1);
                to = graph.get_to_node(to, 1);
                to = graph.get_to_node(to, 0);
                if (to) {
                    to = graph.get_to_node(to, 1);
                    to = graph.get_to_node(to, 1);
                }
            } else if (action == 1) {
                to = graph.get_to_node(node, 2);
            } else if (action == 2) {
                to = graph.get_to_node(node, 1);
            }

            if (!to) {
                continue;
            }

            if (!visited[to]) {
                const uint32_t to_dist = dist + graph.get_weight(to, action);
                if (dists[to] > to_dist) {
                    dists[to] = to_dist;
                    heap.push({to_dist, to});
                }
            }
        }
    }

    return dists;
}

// Собирает список всех свободных клеток (1-based pos) — это те же
// кандидаты, что и у HeuristicMatrixPrecomputed.
std::vector<uint32_t> collect_free_positions() {
    std::vector<uint32_t> result;
    for (uint32_t pos = 1; pos < get_map().get_size(); pos++) {
        if (Position(pos, 0).is_valid()) {
            result.push_back(pos);
        }
    }
    return result;
}

// Проверяет `hm.get(node, target)` против `reference[node]` для всех
// валидных узлов графа. На первой ошибке — печать контекста и abort через
// assert(false).
void check_row_against_reference(const char *label,
                                 const HeuristicMatrix &hm,
                                 uint32_t target,
                                 const std::vector<uint32_t> &reference) {
    for (uint32_t node = 1; node < get_graph().get_nodes_size(); node++) {
        const uint32_t got = hm.get(node, target);
        const uint32_t expected = reference[node];
        if (got != expected) {
            std::cerr << "[hm_test] MISMATCH " << label
                      << " target=" << target << " node=" << node
                      << " got=" << got << " expected=" << expected << "\n";
            assert(false && "HeuristicMatrix diverged from reference Dijkstra");
        }
    }
}

enum class GuidanceMode {
    UNIFORM,// все веса = 1, max_weight == 1, активна BFS-ветка
    GRID,   // PENALTY_WEIGHT + OK_WEIGHT из graph_guidance.cpp,
            // max_weight := compute_max_weight(graph) (сотни), активна Dial-ветка
};

void init_globals(uint32_t rows, uint32_t cols,
                  const std::vector<int> &lorr_map,
                  GuidanceMode mode) {
    get_map().load_from_lorr_grid(static_cast<int>(rows), static_cast<int>(cols), lorr_map);
    get_gg() = GraphGuidance(rows, cols);
    if (mode == GuidanceMode::GRID) {
        get_gg().set_grid();
    }
    get_graph() = Graph(get_map(), get_gg());
}

// Основной прогон: строит оба режима HM (Precomputed и Lazy), сравнивает с
// эталоном для каждой свободной клетки карты.
void run_full_check(const char *scenario, GuidanceMode mode) {
    std::cerr << "[hm_test] scenario: " << scenario
              << ", rows=" << get_map().get_rows()
              << ", cols=" << get_map().get_cols()
              << ", mode=" << (mode == GuidanceMode::UNIFORM ? "uniform" : "grid")
              << "\n";

    HeuristicMatrix pre(get_graph(), HeuristicMatrix::Kind::Precomputed);
    HeuristicMatrix lazy(get_graph(), HeuristicMatrix::Kind::Lazy);

    const std::vector<uint32_t> targets = collect_free_positions();
    lazy.sync_targets(targets);

    for (uint32_t target : targets) {
        const std::vector<uint32_t> reference = reference_dijkstra(target, get_graph());
        check_row_against_reference("Precomputed", pre, target, reference);
        check_row_against_reference("Lazy.sync", lazy, target, reference);
    }

    std::cerr << "[hm_test] scenario " << scenario << ": "
              << targets.size() << " targets matched against reference ✓\n";
}

// Проверка инкрементального API в режиме Lazy. Хитрость: после чередования
// add_target / remove_target / sync_targets состояние должно совпадать с
// результатом «свежего» sync_targets(active_final).
void run_lazy_incremental_check(const std::vector<uint32_t> &initial,
                                const std::vector<uint32_t> &after_add,
                                const std::vector<uint32_t> &after_remove,
                                const std::vector<uint32_t> &final_active) {
    HeuristicMatrix lazy(get_graph(), HeuristicMatrix::Kind::Lazy);
    lazy.sync_targets(initial);
    for (uint32_t t : after_add) {
        lazy.add_target(t);
    }
    for (uint32_t t : after_remove) {
        lazy.remove_target(t);
    }
    lazy.sync_targets(final_active);

    // Сверяем с эталоном для каждой клетки из final_active.
    for (uint32_t target : final_active) {
        const std::vector<uint32_t> reference = reference_dijkstra(target, get_graph());
        check_row_against_reference("Lazy.incremental", lazy, target, reference);
    }
    std::cerr << "[hm_test] incremental API check ✓ ("
              << final_active.size() << " targets)\n";
}

} // namespace

int main() {
    // Сценарий 1: 3x3 без препятствий, uniform weights (max_weight == 1 → BFS).
    {
        std::vector<int> m = {
                0, 0, 0,
                0, 0, 0,
                0, 0, 0,
        };
        init_globals(3, 3, m, GuidanceMode::UNIFORM);
        run_full_check("3x3 open uniform", GuidanceMode::UNIFORM);
    }

    // Сценарий 2: 5x5 со стенами, uniform — частный случай BFS с отсечениями.
    {
        std::vector<int> m = {
                0, 0, 0, 0, 0,
                0, 1, 1, 0, 0,
                0, 0, 0, 0, 0,
                0, 0, 1, 1, 0,
                0, 0, 0, 0, 0,
        };
        init_globals(5, 5, m, GuidanceMode::UNIFORM);
        run_full_check("5x5 walls uniform", GuidanceMode::UNIFORM);
    }

    // Сценарий 3: 6x6 grid guidance (max_weight из compute_max_weight → Dial).
    {
        std::vector<int> m = {
                0, 0, 0, 0, 0, 0,
                0, 0, 0, 0, 0, 0,
                0, 0, 0, 0, 0, 0,
                0, 0, 0, 0, 0, 0,
                0, 0, 0, 0, 0, 0,
                0, 0, 0, 0, 0, 0,
        };
        init_globals(6, 6, m, GuidanceMode::GRID);
        run_full_check("6x6 grid guidance", GuidanceMode::GRID);
    }

    // Сценарий 4: 7x7 grid guidance со стенами — смешанные направления +
    // штрафы одновременно.
    {
        std::vector<int> m = {
                0, 0, 0, 0, 0, 0, 0,
                0, 0, 1, 0, 0, 1, 0,
                0, 0, 0, 0, 0, 0, 0,
                0, 1, 1, 0, 1, 0, 0,
                0, 0, 0, 0, 0, 0, 0,
                0, 0, 1, 0, 0, 0, 0,
                0, 0, 0, 0, 0, 0, 0,
        };
        init_globals(7, 7, m, GuidanceMode::GRID);
        run_full_check("7x7 walls + grid guidance", GuidanceMode::GRID);
    }

    // Сценарий 4b: большая разреженная карта 30x30 со случайными стенами
    // (40%, фиксированный seed → детерминизм). Эмулирует боевой кейс orz900d,
    // где F << matrix_size_: pos_to_row_ должен корректно отображать только
    // валидные клетки в компактные строки matrix_flat_, без коллизий и без
    // сдвигов индексации. Если бы pos→row была сломана — мы получили бы
    // неверные дистанции для target_pos, идущих после первой стены.
    //
    // Защитное наполнение: BFS из левого-верхнего угла маркирует connected
    // component, остальные клетки делаем стенами — иначе reference Dijkstra
    // и HM могут нарваться на недостижимые пары (kInvalid != kInvalidDist).
    {
        constexpr uint32_t kRows = 30;
        constexpr uint32_t kCols = 30;
        std::vector<int> m(kRows * kCols, 0);
        std::mt19937 rng(0xC0FFEEu);
        for (size_t i = 0; i < m.size(); i++) {
            m[i] = (rng() % 10 < 2) ? 1 : 0;  // ~20% walls — большой connected component
        }
        m[0] = 0;  // гарантируем стартовую свободную клетку

        // Flood-fill от (0,0): всё, что не достижимо, заполняем стенами.
        std::vector<int> reached(m.size(), 0);
        std::queue<std::pair<int, int>> bfs;
        bfs.push({0, 0});
        reached[0] = 1;
        const int dr[4] = {1, -1, 0, 0};
        const int dc[4] = {0, 0, 1, -1};
        while (!bfs.empty()) {
            auto [r, c] = bfs.front();
            bfs.pop();
            for (int k = 0; k < 4; k++) {
                int nr = r + dr[k];
                int nc = c + dc[k];
                if (nr < 0 || nr >= static_cast<int>(kRows) ||
                    nc < 0 || nc >= static_cast<int>(kCols)) {
                    continue;
                }
                int idx = nr * static_cast<int>(kCols) + nc;
                if (m[idx] == 0 && !reached[idx]) {
                    reached[idx] = 1;
                    bfs.push({nr, nc});
                }
            }
        }
        for (size_t i = 0; i < m.size(); i++) {
            if (m[i] == 0 && !reached[i]) {
                m[i] = 1;
            }
        }
        init_globals(kRows, kCols, m, GuidanceMode::GRID);
        run_full_check("30x30 sparse walls + grid (orz-style: F << map_size)", GuidanceMode::GRID);
    }

    // Сценарий 5: Lazy incremental API. Раскладываем карту 5x5, прогоняем
    // series добавлений/удалений, сверяем финальное состояние с эталоном.
    {
        std::vector<int> m = {
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
        };
        init_globals(5, 5, m, GuidanceMode::UNIFORM);
        const std::vector<uint32_t> initial = {1, 5, 13, 25};
        const std::vector<uint32_t> after_add = {7, 19, 22};
        const std::vector<uint32_t> after_remove = {5, 13};
        const std::vector<uint32_t> final_active = {1, 7, 19, 22, 25};
        run_lazy_incremental_check(initial, after_add, after_remove, final_active);
    }

    // Сценарий 6: тот же API, но на grid guidance — важно, чтобы Dial
    // корректно переиспользовал max_weight_ из конструктора.
    {
        std::vector<int> m = {
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
        };
        init_globals(5, 5, m, GuidanceMode::GRID);
        const std::vector<uint32_t> initial = {1, 13, 25};
        const std::vector<uint32_t> after_add = {5, 10};
        const std::vector<uint32_t> after_remove = {1};
        const std::vector<uint32_t> final_active = {5, 10, 13, 25};
        run_lazy_incremental_check(initial, after_add, after_remove, final_active);
    }

    // Сценарий 7: Manhattan-ветка. get() должен возвращать |dr|+|dc|
    // по координатам без обращения к матрице. Тестируем на чистой 5x5
    // (без guidance): проверяем несколько known пар.
    {
        std::vector<int> m = {
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
                0, 0, 0, 0, 0,
        };
        init_globals(5, 5, m, GuidanceMode::UNIFORM);
        HeuristicMatrix hm(get_graph(), HeuristicMatrix::Kind::Manhattan);

        // Pos = row * cols + col + 1. Map 5x5: pos=1 → (0,0), pos=25 → (4,4).
        // (0,0) → (4,4): Manhattan = 8.
        // (0,0) → (2,3): pos=2*5+3+1=14, Manhattan = 5.
        // (1,2) → (3,4): pos_src = 1*5+2+1=8, pos_dst = 3*5+4+1=20, Manhattan = 4.
        struct Case {
            uint32_t source_pos;
            uint32_t target_pos;
            uint32_t expected;
        };
        const std::vector<Case> cases = {
                {1, 25, 8},
                {1, 14, 5},
                {8, 20, 4},
                {13, 13, 0},// сам в себя — 0
                {1, 5, 4}, // (0,0) → (0,4)
                {1, 21, 4},// (0,0) → (4,0)
        };
        for (const Case &c : cases) {
            const uint32_t node = get_graph().get_node(Position(c.source_pos, 0));
            const uint32_t got = hm.get(node, c.target_pos);
            if (got != c.expected) {
                std::cerr << "[hm_test] Manhattan MISMATCH src_pos=" << c.source_pos
                          << " tgt_pos=" << c.target_pos
                          << " got=" << got << " expected=" << c.expected << "\n";
                assert(false && "Manhattan get() returned wrong distance");
            }
        }
        // sync_targets / add_target / remove_target — no-op, не падают.
        hm.sync_targets({1, 5, 25});
        hm.add_target(13);
        hm.remove_target(13);
        std::cerr << "[hm_test] Manhattan branch: " << cases.size() << " cases OK ✓\n";
    }

    // Сценарий 8: ALT-ветка — sanity на разреженной карте.
    // Семантика ALT: get() возвращает |dist(src→l) − min_dir dist(tgt@dir→l)| —
    // нижняя граница только для одного из направлений (src→tgt или tgt→src,
    // в зависимости от знака разности). На направленном графе с рассинхронными
    // forward/backward путями строгий lower bound на конкретное направление
    // сформулировать тонко (см. heuristic_matrix.cpp).
    //
    // Что реально проверить после унификации pos_to_row_:
    //   1. Build не падает (включая landmark_target_min_dist_ компактного размера).
    //   2. ALT детерминирован: повторная сборка даёт идентичный результат (нет
    //      выхода за границы row при индексации pos_to_row_[cell]).
    //   3. Self-pair `get(node, target) == 0` для каждой клетки и dir = ориентация
    //      того же узла node, который сам сидит в landmark — недостоверно
    //      (ALT здесь даёт ε ≥ 0). Но ALT.get(node, target) <= F * max_weight
    //      — заведомо не мусор, не overflow.
    {
        std::vector<int> m = {
                0, 0, 0, 0, 0, 0, 0,
                0, 0, 1, 0, 0, 1, 0,
                0, 0, 0, 0, 0, 0, 0,
                0, 1, 1, 0, 1, 0, 0,
                0, 0, 0, 0, 0, 0, 0,
                0, 0, 1, 0, 0, 0, 0,
                0, 0, 0, 0, 0, 0, 0,
        };
        init_globals(7, 7, m, GuidanceMode::UNIFORM);
        HeuristicMatrix alt1(get_graph(), HeuristicMatrix::Kind::ALT);
        HeuristicMatrix alt2(get_graph(), HeuristicMatrix::Kind::ALT);
        const std::vector<uint32_t> targets = collect_free_positions();
        const uint32_t F = static_cast<uint32_t>(targets.size());
        size_t pairs = 0;
        for (uint32_t target : targets) {
            for (uint32_t node = 1; node < get_graph().get_nodes_size(); node++) {
                const uint32_t a = alt1.get(node, target);
                const uint32_t b = alt2.get(node, target);
                if (a != b) {
                    std::cerr << "[hm_test] ALT non-deterministic: target=" << target
                              << " node=" << node << " a=" << a << " b=" << b << "\n";
                    assert(false && "ALT must be deterministic across rebuilds");
                }
                if (a > 4 * F) {
                    std::cerr << "[hm_test] ALT garbage value: target=" << target
                              << " node=" << node << " got=" << a << "\n";
                    assert(false && "ALT returned out-of-range value (likely pos_to_row index bug)");
                }
                pairs++;
            }
        }
        std::cerr << "[hm_test] ALT branch: " << pairs << " (det+range) checks ✓\n";
    }

    std::cerr << "[hm_test] ALL TESTS PASSED\n";
    return 0;
}
