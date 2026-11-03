#pragma once

#include <environment/guidance_map.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/position.hpp>

#include <array>
#include <cstdint>
#include <iostream>
#include <limits>
#include <vector>


namespace straple {

// Sentinel-вес: «действие в этой клетке полностью заблокировано». В .txt-дампе
// сериализуется как символ "x", в graph.cpp при построении графа ребро для
// такого (pos,dir,action) не создаётся (to_node остаётся 0).
constexpr uint32_t BLOCKED_WEIGHT = std::numeric_limits<uint32_t>::max();

// Веса зональной программной раскраски warehouse-карты (fulfill). Дефолты = "v9"
// (жёсткий contraflow бывшего ручного файлового GG) — используются для fulfill-B;
// для fulfill-A/C поверх накатывается apply_v2 (см. warehouse_zone_weights_for_test).
// Любое *_against может быть BLOCKED_WEIGHT — полный запрет движения против потока
// (env-значение 0 маппится в BLOCKED_WEIGHT). Env-оверрайды каждого поля — LORR_GG_WH_*.
struct WarehouseZoneWeights {
    uint32_t ok = 10;
    uint32_t h_tunnel_against = 100;
    uint32_t v_tunnel_against = 100;
    uint32_t cross_against = 100;
    uint32_t highway_against = 100;
    uint32_t bay_against = 100;
    uint32_t h_tunnel_rotate_along = 500;
    uint32_t h_tunnel_rotate_across = 100;
    uint32_t v_tunnel_rotate = 100;
    uint32_t cross_rotate = 100;
    uint32_t open_rotate = 10;
    uint32_t tunnel_wait = 1;
    uint32_t cross_wait = 1;
    uint32_t highway_wait = 1;
    uint32_t bay_wait = 1;
    uint32_t pocket_wait = 1;
    // База along-FW (0 = как ok): outside_ok — для внешних зон склада (highway/bay/
    // pocket); v/h_tunnel_along — along-FW внутри верт./гориз. туннеля. Позволяет
    // задать разную «стоимость проезда» внутри/снаружи и по потоку туннеля.
    uint32_t outside_ok = 0;
    uint32_t v_tunnel_along = 0;
    uint32_t h_tunnel_along = 0;
    uint32_t corridor_flow_phase = 0;
    uint32_t vtunnel_flow_phase = 0;
    uint32_t highway_row_phase = 0;
    uint32_t highway_col_phase = 0;
};

// Пресет весов раскраски для конкретного fulfill-теста (A/B/C различаются
// плотностью агентов и action_cost) + env-оверрайды LORR_GG_WH_* поверх.
WarehouseZoneWeights warehouse_zone_weights_for_test(TestType test_type);

class GraphGuidance {
    // weight[pos][dir][action]: внешний индекс — dir, внутренний — action (оба 4;
    // порядок template-аргументов выровнен под фактическую индексацию get/set).
    std::vector<std::array<std::array<uint32_t, ACTIONS_NUM>, DIRECTIONS_NUM>> graph;

    uint32_t rows = 0;
    uint32_t cols = 0;

    void set_grid(uint32_t penalty_weight, uint32_t ok_weight, uint32_t row_sections, uint32_t col_sections);

    void set(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t dir, uint32_t action, uint32_t value);

    void add(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t dir, uint32_t action, uint32_t value);

public:
    void set_default();

    void set_grid();

    // Зональная раскраска warehouse (fulfill): классифицирует клетки по
    // структуре карты (H/V-туннели, перекрёстки, магистрали, доки, карманы)
    // и красит веса по классам. Без явных weights берётся пресет теста
    // (warehouse_zone_weights_for_test). Если структура не распозналась —
    // фолбэк на set_grid. При BLOCKED-весах проверяется сильная связность
    // направленного графа; при провале блоки деградируют до penalty.
    void set_warehouse(const Map &map);

    void set_warehouse(const Map &map, const WarehouseZoneWeights &weights);

    // Flow-lane программный GG (опциональный, LORR_GG_WH_FLOWLANE=1; по дефолту
    // fulfill-C строит v2 как fulfill-A): внутри полочного поля
    // (H/V-туннели, перекрёстки) — ЖЁСТКИЙ блок против потока (движение и ротация);
    // на периметре (магистрали/доки/карманы) — ШТРАФ (100) вместо блока, мягкий
    // one-way, сохраняющий связность. Поток аисле-aware внутри, чередующиеся полосы
    // снаружи. Порт scripts/flow_lane_gg.py.
    void set_warehouse_flowlane(const Map &map);

    void set_game();

    void set_iron();

    void set_city();

    void set_random();

    void set_room();

    void set_maze();

    void set_walls();

    GraphGuidance() = default;

    GraphGuidance(uint32_t rows, uint32_t cols);

    explicit GraphGuidance(const GuidanceMap &gmap);

    // Disptach по MapType:
    //   WAREHOUSE    -> set_warehouse(map) + set_walls()
    //   GAME         -> set_game()      + set_walls()
    //   CITY         -> set_city()      + set_walls()
    //   IRON_HARVEST -> set_iron()      + set_walls()
    //   RANDOM       -> set_random()    + set_walls()
    //   ROOM/MAZE/SIMPLE -> через GuidanceMap (.txt или нейтральный)
    GraphGuidance(MapType type, const Map &map);

    [[nodiscard]] uint32_t get(const Position &p, uint32_t action) const;

    void set(const Position &p, uint32_t action, uint32_t weight);

    [[nodiscard]] uint32_t get_size() const;

    [[nodiscard]] uint32_t get_rows() const;

    [[nodiscard]] uint32_t get_cols() const;

    friend std::istream &operator>>(std::istream &input, GraphGuidance &gg);

    friend std::ostream &operator<<(std::ostream &output, const GraphGuidance &gg);
};

GraphGuidance &get_gg();

} // namespace straple
