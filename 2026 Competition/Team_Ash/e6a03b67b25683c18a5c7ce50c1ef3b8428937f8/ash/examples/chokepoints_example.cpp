#include <iostream>

#include <ash/common/Map.hpp>

#include "ash/precomputation/BottleneckFinder.hpp"
#include "ash/precomputation/CellPriorityTable.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

int main(int argc, char* argv[])
{
    auto map = Map::fromDomainName("maze");
    BottleneckFinder chokepointFinder(map);
    std::cout << "Drawing chokepoints..." << std::endl;
    Canvas::Options options;
    options.contourWidth = 1;
    options.paintSubcells = false;
    Canvas canvas(map, "chokepoints.pdf", options);

    std::cout << chokepointFinder.getBridges().size() << " bridge(s)" << std::endl;
    for (const auto& bridge : chokepointFinder.getBridges())
    {
        std::cout << "Bridge " << map.unravel(bridge.from) << ' ' << bridge.direction
                  << ", capacityBefore = " << bridge.capacityBefore
                  << ", capacityAfter = " << bridge.capacityAfter << std::endl,
            canvas.arrow(bridge.from,
                         map.getForwardLocation(bridge.from, bridge.direction),
                         {1, 0, 0, 1});
    }

    std::cout << chokepointFinder.getAticulationVertices().size()
              << " articulation vertex (vertices)" << std::endl;
    for (auto articulationVertex : chokepointFinder.getAticulationVertices())
    {
        canvas.color(articulationVertex, {.95, .64, .39, 1});
    }

    std::cout << "Done" << std::endl;

    CellPriorityTable cellPriorityTable(map);
    for (Coordinate r = 0; r < map.getHeight(); ++r)
    {
        for (Coordinate c = 0; c < map.getWidth(); ++c)
        {
            auto cell = map.ravel({r, c});
            std::cout << std::setw(4);
            if (map.isObstacle({r, c}))
            {
                std::cout << '@';
            }
            else
            {
                std::cout << cellPriorityTable.getCellPriority(map.ravel({r, c}));
            }
        }
        std::cout << '\n';
    }
}
