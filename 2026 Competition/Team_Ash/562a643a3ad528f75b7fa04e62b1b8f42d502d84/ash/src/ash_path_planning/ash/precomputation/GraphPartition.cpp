#include "GraphPartition.hpp"

#include <cmath>
#include <iostream>
#include <queue>

#include "ConnectedComponentsSearch.hpp"

namespace {

constexpr ash::GraphPartition::Label UNLABELED = ~0;

size_t defaultPartitionSize(double N)
{
    double K = std::pow(N * N / 2, 1. / 3.);
    return std::max<size_t>(1, std::round(N / K));
}

}

namespace ash {

GraphPartition::GraphPartition(const Map& map, size_t partitionSizeHint, bool onlyLargestComponent)
    : _map(map)
    , _partitionSizeHint(partitionSizeHint == 0
                             ? defaultPartitionSize(map.getNumberOfTraversableCells())
                             : partitionSizeHint)
    , _partitionLabels(map.getNumberOfTraversableCells(), UNLABELED)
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

    _memoryUsage += _partitions.capacity() * sizeof(std::vector<TraversableCellIndex>)
                  + _partitionLabels.capacity() * sizeof(Label);
    _averagePartitionSize /= _partitions.size();
}

GraphPartition::Label GraphPartition::getPartitionLabel(TraversableCellIndex locationIndex) const
{
    return _partitionLabels[locationIndex];
}

const std::vector<TraversableCellIndex>& GraphPartition::getPartition(Label label) const
{
    return _partitions[label];
}

size_t GraphPartition::getNumberOfPartitions() const
{
    return _partitions.size();
}

size_t GraphPartition::getMemoryUsage() const
{
    return _memoryUsage;
}

double GraphPartition::getAveragePartitionSize() const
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

    std::cout << "largest comp size: " << largestComponentSize << std::endl;
    std::cout << "largest comp: " << largestComponent << std::endl;

    for (TraversableCellIndex locationIndex = 0; locationIndex < _map.getNumberOfTraversableCells();
         ++locationIndex)
    {
        if (_partitionLabels[locationIndex] == UNLABELED
            && connectedComponentsSearch.getLabel(locationIndex) == largestComponent)
        {
            _partitions.emplace_back();
            bfs(locationIndex, _partitions.size() - 1);
            _memoryUsage += _partitions.back().capacity() * sizeof(TraversableCellIndex);
            _averagePartitionSize += _partitions.back().size();
        }
    }
}

void GraphPartition::initAll(const Map& map)
{
    for (TraversableCellIndex locationIndex = 0; locationIndex < _map.getNumberOfTraversableCells();
         ++locationIndex)
    {
        if (_partitionLabels[locationIndex] == UNLABELED)
        {
            _partitions.emplace_back();
            bfs(locationIndex, _partitions.size() - 1);
            _memoryUsage += _partitions.back().capacity() * sizeof(TraversableCellIndex);
            _averagePartitionSize += _partitions.back().size();
        }
    }
}

void GraphPartition::bfs(TraversableCellIndex locationIndex, Label label)
{
    std::queue<TraversableCellIndex> open;
    _partitionLabels[locationIndex] = label;
    _partitions[label].push_back(locationIndex);
    size_t partitionSize = 1;
    open.push(locationIndex);
    while (!open.empty() && partitionSize < _partitionSizeHint)
    {
        auto front = open.front();
        open.pop();
        for (auto orientation : ALL_ORIENTATIONS)
        {
            if (auto neighbor = _map.getForwardLocation(front, orientation);
                neighbor != Map::NON_TRAVERSABLE_CELL && _partitionLabels[neighbor] == UNLABELED)
            {
                _partitionLabels[neighbor] = label;
                _partitions[label].push_back(neighbor);
                open.push(neighbor);
                ++partitionSize;
            }
        }
    }
}

}
