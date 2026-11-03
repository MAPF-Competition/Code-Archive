#pragma once

#include <array>
#include <memory>
#include <vector>

#include <ash/common/Map.hpp>

#include "ash/heuristics/IHeuristic.hpp"
#include "ash/precomputation/DistanceTransform.hpp"
#include "ash/precomputation/GraphPartition.hpp"
#include "ash/traffic/CongestionMonitor.hpp"
#include "ash/traffic/TrafficMonitor.hpp"
// #include <ash/Roadmap.hpp>

namespace ash {
class TrafficMonitor;

using Color = std::array<double, 4>;

constexpr Color RED = {1, 0, 0, 1};
constexpr Color GREEN = {0, 1, 0, 1};
constexpr Color BLUE = {0, 0, 1, 1};
constexpr Color BLACK = {0, 0, 0, 1};
constexpr Color WHITE = {1, 1, 1, 1};

class Canvas
{
public:
    struct Options
    {
        static constexpr double DEFAULT_LINE_WIDTH = 1;
        static constexpr double DEFAULT_SUBGRID_WIDTH = 0.25;
        static constexpr double DEFAULT_ARROW_LINE_WIDTH = 0.5;
        static constexpr double DEFAULT_PADDING = 2;
        static constexpr double DEFAULT_CELL_SIZE = 21;
        static constexpr double DEFAULT_ARROW_SIZE = DEFAULT_CELL_SIZE / 6;
        static constexpr Color DEFAULT_TRAVERSABLE_CELL_COLOR{0.43, 0.425, 0.235, 1.0};
        static constexpr Color DEFAULT_OBSTACLE_CELL_COLOR = BLACK;
        static constexpr Color DEFAULT_BG_COLOR = WHITE;
        static constexpr Color DEFAULT_CONTOUR_COLOR = BLACK;
        static constexpr Color DEFAULT_TWO_WAY_STREET_COLOR = RED;
        static constexpr Color DEFAULT_ONE_WAY_STREET_COLOR = GREEN;
        double contourWidth = DEFAULT_LINE_WIDTH;
        double subgridWidth = DEFAULT_SUBGRID_WIDTH;
        double arrowLineWidth = DEFAULT_ARROW_LINE_WIDTH;
        double padding = DEFAULT_PADDING;
        double cellSize = DEFAULT_CELL_SIZE;
        double arrowSize = DEFAULT_ARROW_SIZE;
        Color traversableCellColor = DEFAULT_TRAVERSABLE_CELL_COLOR;
        Color obstacleCellColor = DEFAULT_OBSTACLE_CELL_COLOR;
        Color bgColor = DEFAULT_BG_COLOR;
        Color contourColor = DEFAULT_CONTOUR_COLOR;
        Color twoWayStreetColor = DEFAULT_TWO_WAY_STREET_COLOR;
        Color oneWayStreetColor = DEFAULT_ONE_WAY_STREET_COLOR;
        std::vector<Color> heatMapPalette;
        bool paintSubcells = true;

        Options();
    };

    Canvas(const Map& map, std::filesystem::path outputFile, const Options& options = Options());
    void setHeatmap(const IHeuristic& heuristic, TraversableCellIndex goal) const;
    void setHeatmap(const CongestionMonitor& congestionMonitor) const;
    void setHeatmap(const TrafficMonitor& trafficMonitor, Cost max = 100) const;
    void arrow(TraversableCellIndex cell1, TraversableCellIndex cell2, const Color& color) const;
    void arrow(const AgentPosition& position1,
               const AgentPosition& position2,
               const Color& color) const;
    void representTrajectory(const std::vector<AgentPosition>& trajectory,
                             const Color& color) const;
    void color(const AgentPosition& agentPosition, const Color& color) const;
    void color(TraversableCellIndex cell, const Color& color) const;
    void colorPartitions(const GraphPartition& sgp) const;
    void drawRoadmap(const Roadmap& roadmap) const;
    void save() const;
    ~Canvas();

private:
    class Impl;
    std::unique_ptr<Impl> _impl;
};
} // namespace ash
