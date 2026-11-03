#pragma once
#include "ash/common/Map.hpp"

namespace ash {

namespace internal {
struct GraphPartitionBBox
{
    Coordinate minRow = std::numeric_limits<Coordinate>::max();
    Coordinate maxRow = 0;
    Coordinate minCol = std::numeric_limits<Coordinate>::max();
    Coordinate maxCol = 0;

    void expand(Coordinate row, Coordinate col);

    GraphPartitionBBox merge(const GraphPartitionBBox& other) const;

    double squareness() const;
};
}

class GraphPartition
{
public:
    static constexpr size_t DEFAULT_MIN_PARTITION_SIZE = 10;

    using Label = size_t;

    GraphPartition(const Map& map,
                   size_t setSizeHint = 0,
                   size_t minSetSize = DEFAULT_MIN_PARTITION_SIZE,
                   bool onlyLargestComponent = false);
    Label getSetLabel(TraversableCellIndex locationIndex) const;
    const std::vector<TraversableCellIndex>& getSet(Label label) const;
    size_t getNumberOfSets() const;
    size_t getMemoryUsage() const;
    double getAverageSetSize() const;

private:
    void initOnlyLargestComponent(const Map& map);
    void initAll(const Map& map);
    void bfs(TraversableCellIndex locationIndex, Label label);
    void mergeSmallPartitions();

    const Map& _map;
    size_t _edgeSize;
    size_t _minSetSize;
    std::vector<Label> _setLabels;
    std::vector<std::vector<TraversableCellIndex>> _sets;
    std::vector<internal::GraphPartitionBBox> _setBBoxes;
    size_t _memoryUsage;
    double _averagePartitionSize;
};

}
