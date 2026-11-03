#include <cstdlib>
#include <iostream>
#include <numeric>
#include <random>
#include <unordered_map>

#include <ash/precomputation/BottleneckFinder.hpp>
#include <ash/precomputation/DistanceTransform.hpp>

#include "ash/common/AshError.hpp"
#include "ash/common/Roadmap.hpp"
#include "ash/common/Utils.hpp"
#include "ash/cost_functions/DefaultCostFunction.hpp"
#include "ash/heuristics/HeuristicBase.hpp"
#include "ash/heuristics/ManhattanHeuristic.hpp"
#include "ash/neighbor_generators/DefaultPredecessorGenerator.hpp"
#include "ash/neighbor_generators/DefaultSuccessorGenerator.hpp"
#include "ash/search_algorithms/AStar.hpp"
#include "ash/search_algorithms/HillClimbing.hpp"
#include "ash/viz/Canvas.hpp"

using namespace ash;

using Clock = std::chrono::steady_clock;

class CustomHeuristic : public IHeuristic
{
public:
    CustomHeuristic(const Map& map) : _manhattan(map) {}

    Cost calculateHeuristic(const AgentPosition& agentPosition,
                            TraversableCellIndex goal) const override
    {
        if (_distanceTransform && goal == _goal)
        {
            return (*_distanceTransform)[agentPosition.locationIndex];
        }
        return _manhattan.calculateHeuristic(agentPosition, goal);
    }

    void switchGoal(const DistanceTransform& distanceTransform, TraversableCellIndex goal)
    {
        _distanceTransform = &distanceTransform;
        _goal = goal;
    }

    void printStats(std::ostream& out) const override
    {
        ASH_TERMINATE_UNLESS(false, "Not implemented");
    }

    size_t getMemoryUsage() const override { ASH_TERMINATE_UNLESS(false, "Not implemented"); }

    double getInitializationTimeSeconds() const override
    {
        ASH_TERMINATE_UNLESS(false, "Not implemented");
    }

private:
    ManhattanHeuristic _manhattan;
    const DistanceTransform* _distanceTransform = nullptr;
    TraversableCellIndex _goal = Map::NON_TRAVERSABLE_CELL;
};

class CustomCostFunction : public ICostFunction
{
public:
    CustomCostFunction(const Map& map, const Roadmap& roadmap) : _map(map), _roadmap(roadmap)
    {
        if (map.getName() == "warehouse_long_corridor_large")
        {
            _vStride = 2;
        }
    }

    Cost getDirectionPenalty(TraversableCellIndex cell, Orientation direction) const
    {
        auto [row, col] = _map.unravel(cell);
        switch (direction)
        {
            case Orientation::EAST:
                return ((row / _vStride) % 2) * _penalty;
            case Orientation::SOUTH:
                return ((col / _hStride) % 2) * _penalty;
            case Orientation::WEST:
                return (1 - (row / _vStride) % 2) * _penalty;
            case Orientation::NORTH:
                return (1 - (col / _hStride) % 2) * _penalty;
        }
        ASH_TERMINATE_UNLESS(false, "Unknown direction value: " << static_cast<int>(direction));
    }

    Cost getActionCost(const AgentPosition& src,
                       Action action,
                       const AgentPosition& dst) const override
    {
        auto cost = _defaultCostFunction.getActionCost(src, action, dst);
        if (src.locationIndex != dst.locationIndex
            && !_roadmap.isOutDirectionAllowed(src.locationIndex, dst.orientation))
        {
            cost += getDirectionPenalty(src.locationIndex, dst.orientation);
        }
        return cost;
    }

private:
    const Map& _map;
    const Roadmap& _roadmap;
    DefaultCostFunction _defaultCostFunction;
    unsigned _hStride = 1;
    unsigned _vStride = 1;
    Cost _penalty = 50;
};

class CustomSuccessorGenerator : public INeighborGenerator
{
public:
    CustomSuccessorGenerator(const Map& map,
                             const Roadmap& roadmap,
                             const BottleneckFinder& bottleneckFinder)
        : _successorGenerator(map)
        , _roadmap(roadmap)
        , _bottleneckFinder(bottleneckFinder)
    {}

    bool generateNeighbor(const AgentPosition& agentPosition,
                          Action action,
                          AgentPosition& neighbor) const override
    {
        if (!_successorGenerator.generateNeighbor(agentPosition, action, neighbor))
        {
            return false;
        }
        return agentPosition.locationIndex == neighbor.locationIndex
            || !_roadmap.isInDirectionAllowed(agentPosition.locationIndex,
                                              getOppositeOrientation(neighbor.orientation))
            || _bottleneckFinder.getBridge(agentPosition.locationIndex, neighbor.orientation);
    }

private:
    DefaultSuccessorGenerator _successorGenerator;
    const Roadmap& _roadmap;
    const BottleneckFinder& _bottleneckFinder;
};

class RoadmapGenerator
{
public:
    RoadmapGenerator(std::string domainName)
        : _map(Map::fromDomainName(domainName))
        , _roadmap(_map)
        , _bottleneckFinder(_map)
        , _actionModel(ActionModel::FOUR_DIRECTIONS)
        , _predecessorGenerator(_map)
        , _costFunction(_map, _roadmap)
        , _heuristic(_map)
        , _successorGenerator(_map, _roadmap, _bottleneckFinder)
        , _astar(_map, _actionModel, _costFunction, _heuristic, _successorGenerator)
        , _stronglyConnected(_map.getNumberOfTraversableCells())
    {
        _start = Clock::now();
        generateBaseRoadmap();
        addAdditionalRoads();
        _elapsed = std::chrono::duration<double>(Clock::now() - _start).count();
    }

    double getElapsedSeconds() const { return _elapsed; }

    void saveRoadmap()
    {
        _roadmap.save(_map.getName() + ".roadmap");
        Canvas::Options canvasOptions;
        canvasOptions.paintSubcells = false;
        Canvas canvas(_map, _map.getName() + ".pdf", canvasOptions);
        canvas.drawRoadmap(_roadmap);
    }

private:
    void tryAddExtraRoad(TraversableCellIndex cell, Orientation dir)
    {
        static constexpr Cost INF = ~0;
        Orientation opDir = getOppositeOrientation(dir);
        Cost costAddDirRoad = _map.getForwardLocation(cell, dir) == Map::NON_TRAVERSABLE_CELL
                                   || _roadmap.isInDirectionAllowed(cell, opDir)
                                ? INF
                                : _costFunction.getDirectionPenalty(cell, dir);
        if (costAddDirRoad == 0)
        {
            _roadmap.allowDirection(cell, dir);
        }
    }

    void addAdditionalRoads()
    {
        for (TraversableCellIndex cell = 0; cell < _map.getNumberOfTraversableCells(); ++cell)
        {
            for (auto dir : ALL_ORIENTATIONS)
            {
                tryAddExtraRoad(cell, dir);
            }
        }
    }

    void generateBaseRoadmap()
    {
        for (TraversableCellIndex source = 0; source < _map.getNumberOfTraversableCells(); ++source)
        {
            if (!_stronglyConnected[source])
            {
                fillRoadmapFromSource(source);
            }
        }
    }

    std::vector<TraversableCellIndex> getSortedReachableCells(
        const DistanceTransform& distanceTransform) const
    {
        std::vector<TraversableCellIndex> reachable;
        reachable.reserve(_map.getNumberOfTraversableCells());
        for (TraversableCellIndex cell = 0; cell < _map.getNumberOfTraversableCells(); ++cell)
        {
            if (distanceTransform[cell] != DistanceTransform::UNREACHABLE)
            {
                reachable.push_back(cell);
            }
        }
        std::sort(reachable.begin(),
                  reachable.end(),
                  [&](TraversableCellIndex cell1, TraversableCellIndex cell2)
                  { return distanceTransform[cell1] > distanceTransform[cell2]; });
        return reachable;
    }

    void findLoop(TraversableCellIndex source, TraversableCellIndex dst)
    {
        auto sourceToCellSearchResult = _astar.search({source, Orientation::EAST}, dst);
        ASH_TERMINATE_UNLESS(sourceToCellSearchResult == SearchResult::FOUND,
                             "Couldn't find path from source " << _map.unravel(source)
                                                               << " to cell " << _map.unravel(dst));
        auto sourceToCellTrajectory = _astar.getTrajectory();
        _roadmap.allowTrajectory(sourceToCellTrajectory);
        auto cellToSourceSearchResult = _astar.search(_astar.getTerminalPosition(), source);
        ASH_TERMINATE_UNLESS(cellToSourceSearchResult == SearchResult::FOUND,
                             "Couldn't find path from cell " << _map.unravel(
                                 dst) << " back to source " << _map.unravel(source));
        auto cellToSourceTrajectory = _astar.getTrajectory();
        _roadmap.allowTrajectory(cellToSourceTrajectory);
        for (const auto& [position, _] : sourceToCellTrajectory)
        {
            _nStronglyConnected += !_stronglyConnected[position];
            _stronglyConnected[position] = true;
        }
        for (const auto& [position, _] : cellToSourceTrajectory)
        {
            _nStronglyConnected += !_stronglyConnected[position];
            _stronglyConnected[position] = true;
        }
    }

    void fillRoadmapFromSource(TraversableCellIndex source)
    {
        static constexpr unsigned N_ITERATIONS_INFO = 1024;
        unsigned prevNStronglyConnected = _nStronglyConnected;
        DistanceTransform distanceTransform(_map, {source});
        _heuristic.switchGoal(distanceTransform, source);
        _stronglyConnected[source] = true;
        for (auto dst : getSortedReachableCells(distanceTransform))
        {
            if (!_stronglyConnected[dst])
            {
                findLoop(source, dst);
            }
            if (_nStronglyConnected > (prevNStronglyConnected + N_ITERATIONS_INFO - 1)
                                          / N_ITERATIONS_INFO * N_ITERATIONS_INFO)
            {
                double elapsed =
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - _start)
                        .count();
                double timePerIteration = elapsed / _nStronglyConnected;
                unsigned etaSeconds =
                    timePerIteration * (_map.getNumberOfTraversableCells() - _nStronglyConnected);
                unsigned etaMinutes = etaSeconds / 60;
                etaSeconds = etaSeconds % 60;
                unsigned etaHours = etaMinutes / 60;
                etaMinutes = etaMinutes % 60;
                std::cout << _nStronglyConnected << "/" << _map.getNumberOfTraversableCells()
                          << " [ETA: ";
                std::cout << std::setw(2) << std::setfill('0') << etaHours << ":";
                std::cout << std::setw(2) << std::setfill('0') << etaMinutes << ":";
                std::cout << std::setw(2) << std::setfill('0') << etaSeconds << ']' << std::endl;
            }
            prevNStronglyConnected = _nStronglyConnected;
        }
    }

    Clock::time_point _start;
    double _elapsed = 0;
    Map _map;
    Roadmap _roadmap;
    BottleneckFinder _bottleneckFinder;
    ActionModel _actionModel;
    DefaultPredecessorGenerator _predecessorGenerator;
    CustomCostFunction _costFunction;
    CustomHeuristic _heuristic;
    CustomSuccessorGenerator _successorGenerator;
    AStar _astar;
    unsigned _nStronglyConnected = 0;
    std::vector<bool> _stronglyConnected;
};

int main(int argc, char* argv[])
{
    for (int i = 1; i < argc; ++i)
    {
        std::cout << "Generating roadmap for " << argv[i] << std::endl;
        RoadmapGenerator roadmapGenerator(argv[i]);
        std::cout << "Generated roadmap. Took " << roadmapGenerator.getElapsedSeconds()
                  << " s. Saving results..." << std::endl;

        auto start = Clock::now();
        roadmapGenerator.saveRoadmap();
        auto elapsed = std::chrono::steady_clock::now() - start;
        double elapsedS = std::chrono::duration<double>(elapsed).count();
        std::cout << "Done! Saving took " << elapsedS
                  << " s. Total elapsed: " << (elapsedS + roadmapGenerator.getElapsedSeconds())
                  << " s." << std::endl;
    }
}
