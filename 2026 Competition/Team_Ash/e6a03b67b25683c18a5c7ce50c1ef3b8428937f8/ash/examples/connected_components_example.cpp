#include <iostream>
#include <random>

#include <ash/common/Map.hpp>

#include "ash/precomputation/ConnectedComponentsSearch.hpp"
#include "ash/thread_pool/ThreadPool.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

int main(int argc, char* argv[])
{
    ThreadPool::initialize();
    std::mt19937_64 rng(43);

    auto map = Map::fromDomainName("iron_harvest");

    ConnectedComponentsSearch connectedComponents(map);
    std::cout << "Drawing connected components..." << std::endl;
    Canvas::Options options;
    options.contourWidth = 0;
    options.paintSubcells = false;
    options.cellSize = 4;
    Canvas canvas(map, "connected.png", options);
    std::cout << connectedComponents.getNumberOfConnectedComponents() << " component(s)"
              << std::endl;
    for (size_t i = 0; i < connectedComponents.getNumberOfConnectedComponents(); ++i)
    {
        std::cout << "Component: " << i << " with size: " << connectedComponents.getCapacity(i)
                  << std::endl;
        std::uniform_real_distribution unif(0.0, 1.0);
        Color color{unif(rng), unif(rng), unif(rng), unif(rng)};
        for (TraversableCellIndex index = 0; index < map.getNumberOfTraversableCells(); ++index)
        {
            if (connectedComponents.getLabel(index) == i)
            {
                canvas.color(index, color);
            }
        }
    }

    std::cout << "Done" << std::endl;
}
