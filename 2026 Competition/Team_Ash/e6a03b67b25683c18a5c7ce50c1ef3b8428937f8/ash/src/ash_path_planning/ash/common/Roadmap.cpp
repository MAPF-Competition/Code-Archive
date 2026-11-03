#include "Roadmap.hpp"

#include <fstream>

#include "Utils.hpp"

namespace ash {

Roadmap::Roadmap(const Map& map)
    : _map(map)
    , _roadsAllowed(map.getNumberOfTraversableCells() * N_ORIENTATIONS)
{}

void Roadmap::allowDirection(TraversableCellIndex locationIndex, Orientation orientation)
{
    _roadsAllowed[calculateEdgeIndex(locationIndex, orientation)] = true;
}

bool Roadmap::isOutDirectionAllowed(TraversableCellIndex locationIndex,
                                    Orientation orientation) const
{
    return _roadsAllowed[calculateEdgeIndex(locationIndex, orientation)];
}

bool Roadmap::isInDirectionAllowed(TraversableCellIndex locationIndex,
                                   Orientation orientation) const
{
    TraversableCellIndex next = _map.getBackwardLocation(locationIndex, orientation);
    return _roadsAllowed[calculateEdgeIndex(next, orientation)];
}

bool Roadmap::isBidirectional(TraversableCellIndex locationIndex, Orientation orientation) const
{
    return isOutDirectionAllowed(locationIndex, orientation)
        && isInDirectionAllowed(locationIndex, getOppositeOrientation(orientation));
}

void Roadmap::allowTrajectory(const std::vector<AgentPosition>& trajectory)
{
    for (size_t i = 1; i < trajectory.size(); ++i)
    {
        if (trajectory[i].locationIndex != trajectory[i - 1].locationIndex)
        {
            allowDirection(trajectory[i - 1].locationIndex, trajectory[i].orientation);
        }
    }
}

void Roadmap::save(const std::filesystem::path& path) const
{
    std::ofstream out(path);
    ASH_TERMINATE_UNLESS(out, "Cannot open " << path);
    out << _roadsAllowed.size() << '\n';
    for (bool b : _roadsAllowed)
    {
        out << b << '\n';
    }
}

void Roadmap::load(const std::filesystem::path& path)
{
    std::ifstream in(path);
    ASH_TERMINATE_UNLESS(in, "Cannot open " << path);
    size_t size;
    in >> size;
    ASH_TERMINATE_UNLESS(size == _map.getNumberOfTraversableCells() * N_ORIENTATIONS, "Wrong size");
    _roadsAllowed.resize(size);
    for (size_t i = 0; i < size; ++i)
    {
        bool allowed;
        in >> allowed;
        _roadsAllowed[i] = allowed;
    }
}

void Roadmap::loadFromDomainName(const std::string& domainName)
{
    using path = std::filesystem::path;
    static const auto ROADMAP_DIR = std::getenv("LORR26_ROADMAP_DIR");
    ASH_TERMINATE_UNLESS(ROADMAP_DIR, "Cannot load environment variable EXAMPLES_DIR");
    auto roadmapPath = (path(ROADMAP_DIR) / _map.getName()).replace_extension("roadmap");
    load(roadmapPath);
}

}
