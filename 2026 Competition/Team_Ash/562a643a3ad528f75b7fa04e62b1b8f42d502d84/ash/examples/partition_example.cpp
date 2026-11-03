#include <iostream>

#include "ash/common/Map.hpp"
#include "ash/common/Roadmap.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

const std::string DOMAIN_NAME = "iron_harvest";

int main()
{
    Map map = Map::fromDomainName(DOMAIN_NAME);
    // Roadmap roadmap(map);
    // roadmap.loadFromDomainName(DOMAIN_NAME);
    auto start = std::chrono::steady_clock::now();
    GraphPartition partition(map, 500, true);
    auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::cout << "Elapsed (s): " << elapsed << std::endl;
    std::cout << "#Partitions: " << partition.getNumberOfPartitions() << std::endl;
    std::cout << "Avg. partition size: " << partition.getAveragePartitionSize() << std::endl;

    Canvas::Options options;
    options.paintSubcells = false;
    options.cellSize = 4;
    options.contourWidth = 0;
    Canvas canvas(map, DOMAIN_NAME + ".png", options);
    canvas.colorPartitions(partition);
    // canvas.drawRoadmap(roadmap);
}
