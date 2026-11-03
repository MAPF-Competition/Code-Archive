#include <iostream>
#include <Types.h>

#include <ash/heuristics/DTHeuristic.hpp>

#include "ash/heuristics/LowMemoryHeuristic.hpp"
#include "ash/neighbor_generators/DefaultPredecessorGenerator.hpp"
#include "ash/thread_pool/ThreadPool.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

int main(int argc, char* argv[])
{
    ThreadPool::initialize();

    {
        auto map = Map::fromDomainName("small");
        Roadmap roadmap(map);
        roadmap.loadFromDomainName("small");

        DTHeuristic heuristic(map, &roadmap);
        heuristic.printStats(std::cout);

        Canvas::Options options;
        options.contourWidth = 0;
        options.paintSubcells = false;
        Canvas canvas(map, "small-roadmap-heuristic.pdf", options);
        canvas.setHeatmap(heuristic, map.getNumberOfTraversableCells() / 2);
    }

    {
        auto map = Map::fromDomainName("random");

        DTHeuristic heuristic(map);
        heuristic.printStats(std::cout);

        Canvas::Options options;
        options.cellSize = 4;
        options.contourWidth = 0;
        options.paintSubcells = false;
        Canvas canvas(map, "random-heuristic.png", options);
        canvas.setHeatmap(heuristic, map.getNumberOfTraversableCells() / 2);
    }

    {
        auto map = Map::fromDomainName("random");
        Roadmap roadmap(map);
        roadmap.loadFromDomainName("random");

        DTHeuristic heuristic(map, &roadmap);
        heuristic.printStats(std::cout);

        Canvas::Options options;
        options.cellSize = 4;
        options.contourWidth = 0;
        options.paintSubcells = false;
        Canvas canvas(map, "random-roadmap-heuristic.png", options);
        canvas.setHeatmap(heuristic, map.getNumberOfTraversableCells() / 2);
    }

    {
        auto map = Map::fromDomainName("warehouse");

        DTHeuristic heuristic(map);
        heuristic.printStats(std::cout);

        Canvas::Options options;
        options.cellSize = 4;
        options.contourWidth = 0;
        options.paintSubcells = false;
        Canvas canvas(map, "warehouse-heuristic.png", options);
        canvas.setHeatmap(heuristic, map.getNumberOfTraversableCells() / 2);
    }

    {
        auto map = Map::fromDomainName("warehouse");
        Roadmap roadmap(map);
        roadmap.loadFromDomainName("warehouse");

        DTHeuristic heuristic(map, &roadmap);
        heuristic.printStats(std::cout);

        Canvas::Options options;
        options.cellSize = 4;
        options.contourWidth = 0;
        options.paintSubcells = false;
        Canvas canvas(map, "warehouse-roadmap-heuristic.png", options);
        canvas.setHeatmap(heuristic, map.getNumberOfTraversableCells() / 2);
    }

    {
        auto map = Map::fromDomainName("city");

        DTHeuristic heuristic(map);
        heuristic.printStats(std::cout);

        Canvas::Options options;
        options.cellSize = 4;
        options.contourWidth = 0;
        options.paintSubcells = false;
        Canvas canvas(map, "city-heuristic.png", options);
        canvas.setHeatmap(heuristic, map.getNumberOfTraversableCells() / 2);
    }

    {
        auto map = Map::fromDomainName("city");
        Roadmap roadmap(map);
        roadmap.loadFromDomainName("city");

        DTHeuristic heuristic(map, &roadmap);
        heuristic.printStats(std::cout);

        Canvas::Options options;
        options.cellSize = 4;
        options.contourWidth = 0;
        options.paintSubcells = false;
        Canvas canvas(map, "city-roadmap-heuristic.png", options);
        canvas.setHeatmap(heuristic, map.getNumberOfTraversableCells() / 2);
    }

    {
        auto map = Map::fromDomainName("game");

        LowMemoryHeuristic heuristic(map, 1024);
        heuristic.printStats(std::cout);

        Canvas::Options options;
        options.cellSize = 4;
        options.contourWidth = 0;
        options.paintSubcells = false;
        {
            Canvas canvas(map, "game-heuristic.png", options);
            canvas.setHeatmap(heuristic, map.getNumberOfTraversableCells() / 2);
        }

        {
            Canvas canvas(map, "game-graph-partition.png", options);
            canvas.colorPartitions(heuristic.getGraphPartition());
        }
    }

    {
        auto map = Map::fromDomainName("game");
        Roadmap roadmap(map);
        roadmap.loadFromDomainName("game");

        LowMemoryHeuristic heuristic(map, 1024, &roadmap);
        heuristic.printStats(std::cout);

        Canvas::Options options;
        options.cellSize = 4;
        options.contourWidth = 0;
        options.paintSubcells = false;
        Canvas canvas(map, "game-roadmap-heuristic.png", options);
        canvas.setHeatmap(heuristic, map.getNumberOfTraversableCells() / 2);
    }

    {
        auto map = Map::fromDomainName("iron_harvest");

        LowMemoryHeuristic heuristic(map, 10 * 1024);
        heuristic.printStats(std::cout);

        Canvas::Options options;
        options.cellSize = 4;
        options.contourWidth = 0;
        options.paintSubcells = false;
        {
            Canvas canvas(map, "iron-harvest-heuristic.png", options);
            canvas.setHeatmap(heuristic, map.getNumberOfTraversableCells() / 2);
        }

        {
            Canvas canvas(map, "iron-harvest-graph-partition.png", options);
            canvas.colorPartitions(heuristic.getGraphPartition());
        }
    }

    {
        auto map = Map::fromDomainName("iron_harvest");
        Roadmap roadmap(map);
        roadmap.loadFromDomainName("iron-harvest");

        LowMemoryHeuristic heuristic(map, 10 * 1024, &roadmap);
        heuristic.printStats(std::cout);

        Canvas::Options options;
        options.cellSize = 4;
        options.contourWidth = 0;
        options.paintSubcells = false;
        Canvas canvas(map, "iron-harvest-roadmap-heuristic.png", options);
        canvas.setHeatmap(heuristic, map.getNumberOfTraversableCells() / 2);
    }
}
