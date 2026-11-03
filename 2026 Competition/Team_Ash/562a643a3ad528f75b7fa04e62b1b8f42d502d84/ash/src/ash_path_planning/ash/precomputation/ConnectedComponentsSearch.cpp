#include "ConnectedComponentsSearch.hpp"

namespace {

class Search
{
public:
    static constexpr auto INVALID_LABEL = ash::ConnectedComponentsSearch::INVALID_LABEL;

    Search(const ash::Map& map)
        : _map(map)
        , _labelMap(_map.getNumberOfTraversableCells(), INVALID_LABEL)
    {}

    void operator()(std::vector<unsigned>& labelMap, std::vector<unsigned>& zoneCapacities)
    {
        for (ash::TraversableCellIndex location = 0; location < _map.getNumberOfTraversableCells();
             ++location)
        {
            if (_labelMap[location] == INVALID_LABEL)
            {
                _zoneCapacities.push_back(dfs(location, _zoneCapacities.size()));
            }
        }
        labelMap = std::move(_labelMap);
        zoneCapacities = std::move(_zoneCapacities);
    }

private:
    unsigned dfs(ash::TraversableCellIndex root, unsigned label)
    {
        unsigned nComponentSize = 1;
        _labelMap[root] = label;
        std::vector stack{root};
        while (!stack.empty())
        {
            auto node = stack.back();
            stack.pop_back();
            for (auto orientation : ash::ALL_ORIENTATIONS)
            {
                auto neighbor = _map.getForwardLocation(node, orientation);
                if (neighbor != ash::Map::NON_TRAVERSABLE_CELL
                    && _labelMap[neighbor] == INVALID_LABEL)
                {
                    ++nComponentSize;
                    _labelMap[neighbor] = label;
                    stack.push_back(neighbor);
                }
            }
        }
        return nComponentSize;
    }

    const ash::Map& _map;
    std::vector<unsigned> _labelMap;
    std::vector<unsigned> _zoneCapacities;
};

}

namespace ash {

ConnectedComponentsSearch::ConnectedComponentsSearch(const Map& map)
{
    Search search(map);
    search(_zoneLabels, _zoneCapacities);
}

unsigned ConnectedComponentsSearch::getLabel(TraversableCellIndex locationIdx) const
{
    return _zoneLabels[locationIdx];
}

unsigned ConnectedComponentsSearch::getCapacity(unsigned label) const
{
    return _zoneCapacities[label];
}

size_t ConnectedComponentsSearch::getNumberOfConnectedComponents() const
{
    return _zoneCapacities.size();
}

}
