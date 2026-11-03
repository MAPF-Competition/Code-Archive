#include <iostream>

#include <ash/common/Map.hpp>

#include "ash/heuristics/DTHeuristic.hpp"
#include "ash/heuristics/LowMemoryHeuristic.hpp"
#include "ash/neighbor_generators/DefaultPredecessorGenerator.hpp"
#include "ash/thread_pool/ThreadPool.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

int main(int argc, char* argv[])
{
    ThreadPool::initialize();

    std::string obstacleMask =
        "..@...."
        "......."
        "..@@..."
        "..@.@.."
        "@.@....";

    // auto map = Map::fromString(7, 5, obstacleMask);
    auto map = Map::fromDomainName("iron_harvest");
    //  std::cout << map << std::endl;

    LowMemoryHeuristic heuristic2(map, 18 * 1024, nullptr, true);
    // heuristic1.printStats(std::cout);
    heuristic2.printStats(std::cout);

    //{
    //    std::cout << "Drawing oriented distance transform" << std::endl;
    //    Canvas canvas(map, "output_oriented_distance_transform.pdf");
    //    canvas.setHeatmap(heuristic1, map.getNumberOfTraversableCells() - 1);
    //}

    {
        std::cout << "Drawing distance transform..." << std::endl;
        Canvas::Options options;
        options.contourWidth = 0;
        options.paintSubcells = false;
        options.cellSize = 1;
        Canvas canvas(map, "output_distance_transform.png", options);
        canvas.setHeatmap(heuristic2, map.getNumberOfTraversableCells() / 2);
    }

    std::cout << "Done" << std::endl;
}
