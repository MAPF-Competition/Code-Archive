#pragma once
#include <filesystem>

#include "AgentPosition.hpp"
#include "Map.hpp"

namespace ash {
class Roadmap
{
public:
    Roadmap(const Map& map);
    void allowDirection(TraversableCellIndex locationIndex, Orientation orientation);
    bool isOutDirectionAllowed(TraversableCellIndex locationIndex, Orientation orientation) const;
    bool isInDirectionAllowed(TraversableCellIndex locationIndex, Orientation orientation) const;
    bool isBidirectional(TraversableCellIndex locationIndex, Orientation orientation) const;
    void allowTrajectory(const std::vector<AgentPosition>& trajectory);
    void save(const std::filesystem::path& path) const;
    void load(const std::filesystem::path& path);
    void loadFromDomainName(const std::string& domainName);

private:
    const Map& _map;
    std::vector<bool> _roadsAllowed;
};
}
