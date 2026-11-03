#include "GraphPartition.hpp"

#include <cmath>
#include <iostream>
#include <numeric>
#include <queue>
#include <random>

#include "ConnectedComponentsSearch.hpp"

using namespace ash;

namespace {

constexpr ash::GraphPartition::Label UNLABELED = ~0;

struct TileBBox
{
    const Map& map;
    Coordinate minRow, maxRow, minCol, maxCol;

    TileBBox(const Map& map, TraversableCellIndex cell, size_t edgeSize) : map(map)
    {
        auto [row, col] = map.unravel(cell);
        minRow = row - row % edgeSize;
        maxRow = minRow + edgeSize - 1;
        minCol = col - col % edgeSize;
        maxCol = minCol + edgeSize - 1;
    }

    bool contains(TraversableCellIndex cell) const
    {
        auto [row, col] = map.unravel(cell);
        return row >= minRow && row <= maxRow && col >= minCol && col <= maxCol;
    }
};

}

void internal::GraphPartitionBBox::expand(Coordinate row, Coordinate col)
{
    minRow = std::min(row, minRow);
    maxRow = std::max(row, maxRow);
    minCol = std::min(col, minCol);
    maxCol = std::max(col, maxCol);
}

internal::GraphPartitionBBox internal::GraphPartitionBBox::merge(
    const GraphPartitionBBox& other) const
{
    GraphPartitionBBox r = *this;
    r.expand(other.minRow, other.minCol);
    r.expand(other.maxRow, other.maxCol);
    return r;
}

double internal::GraphPartitionBBox::squareness() const
{
    double w = maxCol - minCol + 1;
    double h = maxRow - minRow + 1;
    return std::abs(std::log(w / h));
}

GraphPartition::GraphPartition(const Map& map,
                               size_t setSizeHint,
                               size_t minSetSize,
                               bool onlyLargestComponent)
    : _map(map)
    , _edgeSize(std::ceil(std::sqrt(setSizeHint)))
    , _minSetSize(minSetSize)
    , _setLabels(map.getNumberOfTraversableCells(), UNLABELED)
    , _memoryUsage(sizeof(GraphPartition))
    , _averagePartitionSize(0)
{
    if (onlyLargestComponent)
    {
        initOnlyLargestComponent(map);
    }
    else
    {
        initAll(map);
    }

    if (_minSetSize > 0)
    {
        mergeSmallPartitions();
    }

    _memoryUsage += _sets.capacity() * sizeof(std::vector<TraversableCellIndex>)
                  + _setLabels.capacity() * sizeof(Label);

    _averagePartitionSize = 0;
    for (auto& p : _sets)
    {
        _averagePartitionSize += p.size();
    }
    _averagePartitionSize /= _sets.size();
}

GraphPartition::Label GraphPartition::getSetLabel(TraversableCellIndex locationIndex) const
{
    return _setLabels[locationIndex];
}

const std::vector<TraversableCellIndex>& GraphPartition::getSet(Label label) const
{
    return _sets[label];
}

size_t GraphPartition::getNumberOfSets() const
{
    return _sets.size();
}

size_t GraphPartition::getMemoryUsage() const
{
    return _memoryUsage;
}

double GraphPartition::getAverageSetSize() const
{
    return _averagePartitionSize;
}

void GraphPartition::initOnlyLargestComponent(const Map& map)
{
    unsigned largestComponent = 0;
    unsigned largestComponentSize = 0;
    ConnectedComponentsSearch connectedComponentsSearch(map);
    for (unsigned component = 0;
         component < connectedComponentsSearch.getNumberOfConnectedComponents();
         ++component)
    {
        if (connectedComponentsSearch.getCapacity(component) > largestComponentSize)
        {
            largestComponentSize = connectedComponentsSearch.getCapacity(component);
            largestComponent = component;
        }
    }

    for (TraversableCellIndex locationIndex = 0; locationIndex < _map.getNumberOfTraversableCells();
         ++locationIndex)
    {
        if (_setLabels[locationIndex] == UNLABELED
            && connectedComponentsSearch.getLabel(locationIndex) == largestComponent)
        {
            _sets.emplace_back();
            _setBBoxes.emplace_back();
            bfs(locationIndex, _sets.size() - 1);
            _memoryUsage += _sets.back().capacity() * sizeof(TraversableCellIndex);
        }
    }
}

void GraphPartition::initAll(const Map& map)
{
    for (TraversableCellIndex locationIndex = 0; locationIndex < _map.getNumberOfTraversableCells();
         ++locationIndex)
    {
        if (_setLabels[locationIndex] == UNLABELED)
        {
            _sets.emplace_back();
            _setBBoxes.emplace_back();
            bfs(locationIndex, _sets.size() - 1);
            _memoryUsage += _sets.back().capacity() * sizeof(TraversableCellIndex);
        }
    }
}

void GraphPartition::bfs(TraversableCellIndex locationIndex, Label label)
{
    TileBBox tile(_map, locationIndex, _edgeSize);

    std::queue<TraversableCellIndex> open;
    _setLabels[locationIndex] = label;
    _sets[label].push_back(locationIndex);
    auto& bbox = _setBBoxes[label];
    auto [r0, c0] = _map.unravel(locationIndex);
    bbox.expand(r0, c0);
    open.push(locationIndex);
    while (!open.empty())
    {
        auto front = open.front();
        open.pop();
        for (auto orientation : ALL_ORIENTATIONS)
        {
            if (auto neighbor = _map.getForwardLocation(front, orientation);
                neighbor != Map::NON_TRAVERSABLE_CELL && _setLabels[neighbor] == UNLABELED
                && tile.contains(neighbor))
            {
                _setLabels[neighbor] = label;
                _sets[label].push_back(neighbor);
                auto [r, c] = _map.unravel(neighbor);
                bbox.expand(r, c);
                open.push(neighbor);
            }
        }
    }
}

void GraphPartition::mergeSmallPartitions()
{
    bool changed = true;
    while (changed)
    {
        changed = false;
        for (Label label = 0; label < _sets.size(); ++label)
        {
            if (_sets[label].size() >= _minSetSize || _sets[label].empty())
            {
                continue;
            }

            Label bestNeighbor = UNLABELED;
            double bestSquareness = std::numeric_limits<double>::max();
            for (auto cell : _sets[label])
            {
                for (auto orientation : ALL_ORIENTATIONS)
                {
                    auto neighbor = _map.getForwardLocation(cell, orientation);
                    if (neighbor == Map::NON_TRAVERSABLE_CELL)
                    {
                        continue;
                    }
                    Label neighborLabel = _setLabels[neighbor];
                    if (neighborLabel == label || neighborLabel == UNLABELED)
                    {
                        continue;
                    }
                    double s = _setBBoxes[label].merge(_setBBoxes[neighborLabel]).squareness();
                    if (s < bestSquareness)
                    {
                        bestSquareness = s;
                        bestNeighbor = neighborLabel;
                    }
                }
            }

            if (bestNeighbor == UNLABELED)
            {
                continue;
            }

            _setBBoxes[bestNeighbor] = _setBBoxes[label].merge(_setBBoxes[bestNeighbor]);
            for (auto cell : _sets[label])
            {
                _setLabels[cell] = bestNeighbor;
                _sets[bestNeighbor].push_back(cell);
            }
            _sets[label].clear();
            changed = true;
        }
    }

    std::vector<std::vector<TraversableCellIndex>> compacted;
    std::vector<Label> remap(_sets.size(), UNLABELED);
    for (Label label = 0; label < _sets.size(); ++label)
    {
        if (!_sets[label].empty())
        {
            remap[label] = compacted.size();
            compacted.push_back(std::move(_sets[label]));
        }
    }
    std::vector<internal::GraphPartitionBBox> compactedBBoxes;
    for (Label label = 0; label < _setBBoxes.size(); ++label)
    {
        if (remap[label] != UNLABELED)
        {
            compactedBBoxes.push_back(_setBBoxes[label]);
        }
    }
    _sets = std::move(compacted);
    _setBBoxes = std::move(compactedBBoxes);
    for (auto& l : _setLabels)
    {
        if (l != UNLABELED)
        {
            l = remap[l];
        }
    }
}
