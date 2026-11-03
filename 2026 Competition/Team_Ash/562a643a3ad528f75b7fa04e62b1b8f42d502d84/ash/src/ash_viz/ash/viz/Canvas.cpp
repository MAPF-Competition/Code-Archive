#include "Canvas.hpp"

#include <cassert>
#include <cmath>
#include <random>

#include <cairomm/context.h>
#include <cairomm/surface.h>

#include "ash/common/Utils.hpp"
#include "ash/precomputation/GraphPartition.hpp"

namespace {
enum class Format
{
    PNG,
    SVG,
    PDF,
    PS
};

struct Point2d
{
    double x;
    double y;
};

std::vector<ash::Color> generateColors(size_t nColors)
{
    std::mt19937_64 rng(42);
    std::vector<ash::Color> colors;
    double linSpaceSize = std::ceil(std::pow(nColors, 1.0 / 3.0));
    for (size_t r = 0; r < linSpaceSize; ++r)
    {
        for (size_t g = 0; g < linSpaceSize; ++g)
        {
            for (size_t b = 0; b < linSpaceSize; ++b)
            {
                colors.push_back(
                    {r / (linSpaceSize - 1), g / (linSpaceSize - 1), b / (linSpaceSize - 1), 1.0});
                if (colors.size() >= nColors)
                {
                    goto endloop;
                }
            }
        }
    }
endloop:
    std::shuffle(colors.begin(), colors.end(), rng);
    return colors;
}

ash::Color blend(const ash::Color& color1, const ash::Color& color2, double alpha)
{
    ash::Color blended;
    for (size_t ch = 0; ch < blended.size(); ++ch)
    {
        blended[ch] = color1[ch] * (1 - alpha) + color2[ch] * alpha;
    }
    return blended;
}

ash::Color calculateAverageColor(std::initializer_list<ash::Color> colors)
{
    double s = 1.0 / colors.size();
    ash::Color average{};
    for (size_t i = 0; i < colors.size(); ++i)
    {
        const auto& color = *(colors.begin() + i);
        for (size_t ch = 0; ch < color.size(); ++ch)
        {
            average[ch] += color[ch] * s;
        }
    }
    return average;
}

void setColor(const Cairo::RefPtr<Cairo::Context>& context, const ash::Color& color)
{
    auto [r, g, b, a] = color;
    context->set_source_rgba(r, g, b, a);
}

void drawTriangle(const Cairo::RefPtr<Cairo::Context>& cr,
                  double x0,
                  double y0,
                  double x1,
                  double y1,
                  double x2,
                  double y2,
                  const ash::Color& fillColor,
                  const ash::Color& lineColor,
                  double lineWidth = 1.0)
{
    cr->save();
    cr->move_to(x0, y0);
    cr->line_to(x1, y1);
    cr->line_to(x2, y2);
    cr->close_path();
    setColor(cr, fillColor);
    if (lineWidth > 0)
    {
        cr->fill_preserve();
        cr->set_line_width(lineWidth);
        setColor(cr, lineColor);
        cr->stroke();
    }
    else
    {
        cr->fill();
    }
    cr->restore();
}

void drawArrow(const Cairo::RefPtr<Cairo::Context>& cr,
               double x0,
               double y0,
               double x1,
               double y1,
               const ash::Color& color,
               double arrowSize = 1.0,
               double lineWidth = 1.0)
{
    double angle = atan2(y1 - y0, x1 - x0);
    double x2 = x1 - arrowSize * cos(angle - M_PI / 6);
    double y2 = y1 - arrowSize * sin(angle - M_PI / 6);
    double x3 = x1 - arrowSize * cos(angle + M_PI / 6);
    double y3 = y1 - arrowSize * sin(angle + M_PI / 6);
    cr->save();
    setColor(cr, color);
    cr->set_line_width(lineWidth);
    cr->move_to(x0, y0);
    cr->line_to(x1 - std::sqrt(3) / 2 * arrowSize * cos(angle),
                y1 - std::sqrt(3) / 2 * arrowSize * sin(angle));
    cr->stroke();
    cr->move_to(x1, y1);
    cr->line_to(x2, y2);
    cr->line_to(x3, y3);
    cr->close_path();
    cr->fill();
    cr->restore();
}

struct Arrow
{
    double x0;
    double y0;
    double x1;
    double y1;
    ash::Color color;
};

}

namespace ash {

class Canvas::Impl
{
public:
    Impl(const Map& map, std::filesystem::path outputFile, const Options& options)
        : _map(map)
        , _options(options)
        , _outputFile(std::move(outputFile))
        , _width(_map.getWidth() * options.cellSize + 2 * options.padding)
        , _height(_map.getHeight() * options.cellSize + 2 * options.padding)
        , _canvas(_map.getSize() * N_ORIENTATIONS, _options.obstacleCellColor)
        , _sameColor(_map.getSize(), true)
        , _saved(false)
    {
        std::string extension = _outputFile.extension().string();
        if (extension == ".png")
        {
            _format = Format::PNG;
            _surface = Cairo::ImageSurface::create(Cairo::Surface::Format::ARGB32, _width, _height);
        }
        else if (extension == ".svg")
        {
            _format = Format::SVG;
            _surface = Cairo::SvgSurface::create(_outputFile.string(), _width, _height);
        }
        else if (extension == ".pdf")
        {
            _format = Format::PDF;
            _surface = Cairo::PdfSurface::create(_outputFile.string(), _width, _height);
        }
        else if (extension == ".ps")
        {
            _format = Format::PS;
            _surface = Cairo::PsSurface::create(_outputFile.string(), _width, _height);
        }
        else
        {
            assert(false && "Extension must be one of: .png, .svg, .pdf or .ps");
            std::terminate();
        }
        _context = Cairo::Context::create(_surface);
        initCanvas();
    }

    void setHeatmap(const IHeuristic& heuristic, TraversableCellIndex goal)
    {
        double scaleFactor = 1.0 / (_map.getWidth() + _map.getHeight());
        for (TraversableCellIndex locationIndex = 0;
             locationIndex < _map.getNumberOfTraversableCells();
             ++locationIndex)
        {
            for (auto orientation : ALL_ORIENTATIONS)
            {
                double magnitude =
                    heuristic.calculateHeuristic({locationIndex, orientation}, goal) * scaleFactor;
                setPositionColor(_map.unravel(locationIndex),
                                 orientation,
                                 calculateHeatmapColor(magnitude));
            }
        }
        _saved = false;
    }

    void setHeatmap(const CongestionMonitor& congestionMonitor)
    {
        double scaleFactor = 1.0 / congestionMonitor.getMaxCongestion();
        for (TraversableCellIndex locationIndex = 0;
             locationIndex < _map.getNumberOfTraversableCells();
             ++locationIndex)
        {
            double magnitude = congestionMonitor[locationIndex] * scaleFactor;
            setCellColor(_map.unravel(locationIndex), calculateHeatmapColor(magnitude));
        }
    }

    void setHeatmap(const TrafficMonitor& trafficMonitor, Cost max)
    {
        double scaleFactor = 1.0 / max;
        for (TraversableCellIndex locationIndex = 0;
             locationIndex < _map.getNumberOfTraversableCells();
             ++locationIndex)
        {
            double magnitude = trafficMonitor.getCost(locationIndex) * scaleFactor;
            setCellColor(_map.unravel(locationIndex), calculateHeatmapColor(magnitude));
        }
    }

    void arrow(TraversableCellIndex cell1, TraversableCellIndex cell2, const Color& color)
    {
        auto [x0, y0] = getScreenCoordinates(cell1);
        auto [x1, y1] = getScreenCoordinates(cell2);
        _arrows.push_back({x0, y0, x1, y1, color});
        _saved = false;
    }

    void arrow(const AgentPosition& position1, const AgentPosition& position2, const Color& color)
    {
        auto [x0, y0] = getScreenCoordinates(position1);
        auto [x1, y1] = getScreenCoordinates(position2);
        _arrows.push_back({x0, y0, x1, y1, color});
        _saved = false;
    }

    void representTrajectory(const std::vector<AgentPosition>& trajectory, const Color& color)
    {
        for (size_t i = 1; i < trajectory.size(); ++i)
        {
            Orientation currentOrientation = trajectory[i - 1].orientation;
            while (currentOrientation != trajectory[i].orientation)
            {
                Orientation nextOrientation;
                if (getNumberOfTurns(currentOrientation, trajectory[i].orientation) > 0)
                {
                    nextOrientation = rotateRight(currentOrientation);
                }
                else
                {
                    nextOrientation = rotateLeft(currentOrientation);
                }
                arrow(AgentPosition{trajectory[i - 1].locationIndex, currentOrientation},
                      AgentPosition{trajectory[i - 1].locationIndex, nextOrientation},
                      color);
                currentOrientation = nextOrientation;
            }
            if (trajectory[i - 1].locationIndex != trajectory[i].locationIndex)
            {
                arrow(AgentPosition{trajectory[i - 1].locationIndex, currentOrientation},
                      trajectory[i],
                      color);
            }
        }
        _saved = false;
    }

    void drawRoadmap(const Roadmap& roadmap)
    {
        for (TraversableCellIndex cell = 0; cell < _map.getNumberOfTraversableCells(); ++cell)
        {
            for (auto orientation : ALL_ORIENTATIONS)
            {
                if (roadmap.isOutDirectionAllowed(cell, orientation))
                {
                    if (roadmap.isBidirectional(cell, orientation))
                    {
                        arrow(cell,
                              _map.getForwardLocation(cell, orientation),
                              _options.twoWayStreetColor);
                    }
                    else
                    {
                        arrow(cell,
                              _map.getForwardLocation(cell, orientation),
                              _options.oneWayStreetColor);
                    }
                }
            }
        }
        _saved = false;
    }

    void color(const AgentPosition& agentPosition, const Color& color)
    {
        setPositionColor(_map.unravel(agentPosition.locationIndex),
                         agentPosition.orientation,
                         color);
    }

    void color(TraversableCellIndex cell, const Color& color)
    {
        setCellColor(_map.unravel(cell), color);
    }

    void colorPartitions(const GraphPartition& sgp)
    {
        auto partitionColors = generateColors(sgp.getNumberOfPartitions());
        for (TraversableCellIndex cell = 0; cell < _map.getNumberOfTraversableCells(); ++cell)
        {
            auto partitionId = sgp.getPartitionLabel(cell);
            if (partitionId < sgp.getNumberOfPartitions())
            {
                color(cell, partitionColors[partitionId]);
            }
            else
            {
                color(cell, _options.obstacleCellColor);
            }
        }
    }

    void save()
    {
        paintBackground();
        drawCells();
        drawArrows();
        switch (_format)
        {
            case Format::PNG:
                _surface->write_to_png(_outputFile.string());
                break;
            case Format::SVG:
            case Format::PDF:
            case Format::PS:
                _surface->show_page();
                break;
        }
        _saved = true;
    }

    ~Impl()
    {
        if (!_saved)
        {
            save();
        }
    }

private:
    Point2d getScreenCoordinates(TraversableCellIndex locationIndex) const
    {
        auto [row, col] = _map.unravel(locationIndex);
        double x = _options.padding + (col + 0.5) * _options.cellSize;
        double y = _options.padding + (row + 0.5) * _options.cellSize;
        return {x, y};
    }

    Point2d getScreenCoordinates(const AgentPosition& position) const
    {
        auto [x, y] = getScreenCoordinates(position.locationIndex);
        switch (position.orientation)
        {
            case Orientation::EAST:
                x += 0.25 * _options.cellSize;
                break;
            case Orientation::SOUTH:
                y += 0.25 * _options.cellSize;
                break;
            case Orientation::WEST:
                x -= 0.25 * _options.cellSize;
                break;
            case Orientation::NORTH:
                y -= 0.25 * _options.cellSize;
                break;
        }
        return {x, y};
    }

    void setPositionColor(const Coordinates& coordinates,
                          Orientation orientation,
                          const Color& color)
    {
        size_t index = _map.linearize(coordinates) * N_ORIENTATIONS + static_cast<int>(orientation);
        _canvas[index] = color;
        _sameColor[_map.linearize(coordinates)] = false;
    }

    const Color& getPositionColor(const Coordinates& coordinates, Orientation orientation) const
    {
        size_t index = _map.linearize(coordinates) * N_ORIENTATIONS + static_cast<int>(orientation);
        return _canvas[index];
    }

    void setCellColor(const Coordinates& coordinates, const Color& color)
    {
        for (auto orientation : ALL_ORIENTATIONS)
        {
            setPositionColor(coordinates, orientation, color);
        }
        _sameColor[_map.linearize(coordinates)] = true;
    }

    Color calculateHeatmapColor(double magnitude) const
    {
        magnitude = std::clamp(magnitude, 0.0, 1.0);
        double realIdx = magnitude * (_options.heatMapPalette.size() - 1);
        double intIdx;
        double alpha = std::modf(realIdx, &intIdx);
        size_t idxColor1 = intIdx;
        size_t idxColor2 = std::min(idxColor1 + 1, _options.heatMapPalette.size() - 1);
        return blend(_options.heatMapPalette[idxColor1], _options.heatMapPalette[idxColor2], alpha);
    }

    void initCanvas()
    {
        for (const auto& cell : _map.getTraversableCells())
        {
            setCellColor(cell, _options.traversableCellColor);
        }
    }

    void drawSubcell(const Coordinates& coordinates, Orientation orientation) const
    {
        const auto& [row, col] = coordinates;
        double x0 = _options.padding + (col + 0.5) * _options.cellSize;
        double y0 = _options.padding + (row + 0.5) * _options.cellSize;
        double x1, y1, x2, y2;
        x1 = y1 = x2 = y2 = 0;
        switch (orientation)
        {
            case Orientation::EAST:
                x1 = x2 = _options.padding + (col + 1) * _options.cellSize;
                y1 = _options.padding + row * _options.cellSize;
                y2 = _options.padding + (row + 1) * _options.cellSize;
                break;
            case Orientation::SOUTH:
                x1 = _options.padding + col * _options.cellSize;
                x2 = _options.padding + (col + 1) * _options.cellSize;
                y1 = y2 = _options.padding + (row + 1) * _options.cellSize;
                break;
            case Orientation::WEST:
                x1 = x2 = _options.padding + col * _options.cellSize;
                y1 = _options.padding + row * _options.cellSize;
                y2 = _options.padding + (row + 1) * _options.cellSize;
                break;
            case Orientation::NORTH:
                x1 = _options.padding + col * _options.cellSize;
                x2 = _options.padding + (col + 1) * _options.cellSize;
                y1 = y2 = _options.padding + row * _options.cellSize;
                break;
        }
        drawTriangle(_context,
                     x0,
                     y0,
                     x1,
                     y1,
                     x2,
                     y2,
                     getPositionColor(coordinates, orientation),
                     _options.contourColor,
                     _options.subgridWidth);
    }

    void drawCell(const Coordinates& coordinates, bool fill) const
    {
        if (fill || _options.contourWidth > 0)
        {
            const auto& [row, col] = coordinates;
            _context->rectangle(_options.padding + col * _options.cellSize,
                                _options.padding + row * _options.cellSize,
                                _options.cellSize,
                                _options.cellSize);
            if (fill)
            {
                Color averageColor =
                    calculateAverageColor({getPositionColor(coordinates, Orientation::EAST),
                                           getPositionColor(coordinates, Orientation::NORTH),
                                           getPositionColor(coordinates, Orientation::WEST),
                                           getPositionColor(coordinates, Orientation::SOUTH)});
                setColor(_context, averageColor);

                if (_options.contourWidth > 0)
                {
                    _context->fill_preserve();
                }
                else
                {
                    _context->fill();
                }
            }

            if (_options.contourWidth > 0)
            {
                _context->set_line_width(_options.contourWidth);
                setColor(_context, _options.contourColor);
                _context->stroke();
            }
        }
    }

    void paintBackground() const
    {
        _context->save();
        setColor(_context, _options.bgColor);
        _context->paint();
        _context->restore();
    }

    void drawCells() const
    {
        _context->save();
        for (unsigned row = 0; row < _map.getHeight(); row++)
        {
            for (unsigned col = 0; col < _map.getWidth(); col++)
            {
                if (_options.paintSubcells)
                {
                    for (auto orientation : ALL_ORIENTATIONS)
                    {
                        drawSubcell({row, col}, orientation);
                    }
                }
                drawCell({row, col}, !_options.paintSubcells);
            }
        }
        _context->restore();
    }

    void drawArrows() const
    {
        for (const auto& [x0, y0, x1, y1, color] : _arrows)
        {
            drawArrow(_context, x0, y0, x1, y1, color, _options.arrowSize, _options.arrowLineWidth);
        }
    }

    const Map& _map;
    Options _options;
    std::filesystem::path _outputFile;
    Format _format;

    double _width;
    double _height;

    std::vector<Color> _canvas;
    std::vector<bool> _sameColor;
    std::vector<Arrow> _arrows;

    Cairo::RefPtr<Cairo::Surface> _surface;
    Cairo::RefPtr<Cairo::Context> _context;

    bool _saved;
};

Canvas::Options::Options() : heatMapPalette({{0, 0, 1, 1}, {1, 1, 0, 1}, {1, 0, 0, 1}}) {}

Canvas::Canvas(const Map& map, std::filesystem::path outputFile, const Options& options)
    : _impl(std::make_unique<Impl>(map, std::move(outputFile), options))
{}

void Canvas::setHeatmap(const IHeuristic& heuristic, TraversableCellIndex goal) const
{
    _impl->setHeatmap(heuristic, goal);
}

void Canvas::setHeatmap(const CongestionMonitor& congestionMonitor) const
{
    _impl->setHeatmap(congestionMonitor);
}

void Canvas::setHeatmap(const TrafficMonitor& trafficMonitor, Cost max) const
{
    _impl->setHeatmap(trafficMonitor, max);
}

void Canvas::arrow(TraversableCellIndex cell1, TraversableCellIndex cell2, const Color& color) const
{
    _impl->arrow(cell1, cell2, color);
}

void Canvas::arrow(const AgentPosition& position1,
                   const AgentPosition& position2,
                   const Color& color) const
{
    _impl->arrow(position1, position2, color);
}

void Canvas::representTrajectory(const std::vector<AgentPosition>& trajectory,
                                 const Color& color) const
{
    _impl->representTrajectory(trajectory, color);
}

void Canvas::color(const AgentPosition& agentPosition, const Color& color) const
{
    _impl->color(agentPosition, color);
}

void Canvas::color(TraversableCellIndex cell, const Color& color) const
{
    _impl->color(cell, color);
}

void Canvas::colorPartitions(const GraphPartition& sgp) const
{
    _impl->colorPartitions(sgp);
}

void Canvas::drawRoadmap(const Roadmap& roadmap) const
{
    _impl->drawRoadmap(roadmap);
}

void Canvas::save() const
{
    _impl->save();
}

Canvas::~Canvas() = default;

} // ash
