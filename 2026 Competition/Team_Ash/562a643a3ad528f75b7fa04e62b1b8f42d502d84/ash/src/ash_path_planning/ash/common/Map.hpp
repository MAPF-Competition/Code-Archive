#pragma once
#include <array>
#include <filesystem>
#include <optional>
#include <ostream>
#include <vector>

#include "Types.hpp"

namespace ash {
class Map
{
public:
    using MaybeCoordinates = std::optional<Coordinates>;

    static constexpr unsigned NON_TRAVERSABLE_CELL = ~0U;

    static Map fromDomainName(const std::string& name);
    static Map fromFile(const std::filesystem::path& path);
    static Map fromString(unsigned width,
                          unsigned height,
                          const std::string& obstacleString,
                          std::string name = "");

    Map(unsigned width,
        unsigned height,
        const std::vector<int>& obstacleMask,
        std::string name = "");
    unsigned getHeight() const;
    unsigned getWidth() const;
    unsigned getSize() const;
    TraversableCellIndex ravel(const Coordinates& coordinates) const;
    TraversableCellIndex linearIndexToTraversableCellIndex(size_t index) const;
    Coordinates unravel(TraversableCellIndex locationIndex) const;
    bool isObstacle(const Coordinates& coordinates) const;
    TraversableCellIndex getForwardLocation(TraversableCellIndex locationIndex,
                                            Orientation orientation) const;
    TraversableCellIndex getBackwardLocation(TraversableCellIndex locationIndex,
                                             Orientation orientation) const;
    MaybeCoordinates getForwardLocation(const Coordinates& cell, Orientation orientation) const;
    MaybeCoordinates getBackwardLocation(const Coordinates& cell, Orientation orientation) const;
    const std::vector<Coordinates>& getTraversableCells() const;
    size_t getNumberOfValidAgentPositions() const;
    size_t getNumberOfTraversableCells() const;
    size_t linearize(const Coordinates& coordinates) const;
    const std::string& getName() const;

private:
    void initializeNeighbors();

    std::string _name;
    std::vector<Coordinates> _traversableCells;
    std::vector<TraversableCellIndex> _data;
    std::vector<TraversableCellIndex> _outgoingNeighbors;
    unsigned _width;
    unsigned _height;
};

std::ostream& operator<<(std::ostream& os, const Map& map);
} // ash
