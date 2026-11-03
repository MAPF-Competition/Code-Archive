#pragma once
#include "ash/common/Map.hpp"

namespace ash {

class GraphPartition
{
public:
    using Label = size_t;

    GraphPartition(const Map& map, size_t partitionSizeHint = 0, bool onlyLargestComponent = false);
    Label getPartitionLabel(TraversableCellIndex locationIndex) const;
    const std::vector<TraversableCellIndex>& getPartition(Label label) const;
    size_t getNumberOfPartitions() const;
    size_t getMemoryUsage() const;
    double getAveragePartitionSize() const;

private:
    void initOnlyLargestComponent(const Map& map);
    void initAll(const Map& map);
    void bfs(TraversableCellIndex locationIndex, Label label);

    const Map& _map;
    size_t _partitionSizeHint;
    std::vector<Label> _partitionLabels;
    std::vector<std::vector<TraversableCellIndex>> _partitions;
    size_t _memoryUsage;
    double _averagePartitionSize;
};

}
