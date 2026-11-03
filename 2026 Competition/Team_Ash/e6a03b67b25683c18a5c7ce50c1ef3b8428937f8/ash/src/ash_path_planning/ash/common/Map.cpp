#include "Map.hpp"

#include <cctype>
#include <fstream>
#include <string>
#include <unordered_map>

#include "ash/common/Utils.hpp"
#include "AshError.hpp"

namespace {
constexpr const char* INVALID_FORMAT_MSG = "Invalid map format";
}

namespace ash {
Map Map::fromDomainName(const std::string& name)
{
    using path = std::filesystem::path;
    static constexpr const char* VAR_NAME = "LORR26_EXAMPLES_DIR";
    static const auto EXAMPLES_DIR = std::getenv(VAR_NAME);
    ASH_TERMINATE_UNLESS(EXAMPLES_DIR, "Cannot load environment variable " << VAR_NAME);
    static const std::unordered_map<std::string, std::filesystem::path> PATHS_TO_MAP{
        {"city", path(EXAMPLES_DIR) / "city.domain" / "maps" / "Boston_0_256.map"},
        {"game", path(EXAMPLES_DIR) / "game.domain" / "maps" / "orz900d.map"},
        {"iron_harvest",
         path(EXAMPLES_DIR) / "iron_harvest.domain" / "maps" / "scene_mp_2p_01.map"},
        {"maze", path(EXAMPLES_DIR) / "maze.domain" / "maps" / "maze-32-32-2.map"},
        {"random", path(EXAMPLES_DIR) / "random.domain" / "maps" / "random-64-64-10.map"},
        {"room", path(EXAMPLES_DIR) / "room.domain" / "maps" / "room-64-64-16.map"},
        {"warehouse",
         path(EXAMPLES_DIR) / "warehouse.domain" / "maps" / "warehouse_long_corridor_large.map"},
        {"small", path{EXAMPLES_DIR} / "small.domain" / "maps" / "small.map"}};
    auto it = PATHS_TO_MAP.find(name);
    ASH_TERMINATE_UNLESS(it != PATHS_TO_MAP.end(), "Unknown map " << name);
    return fromFile(it->second);
}

Map Map::fromFile(const std::filesystem::path& path)
{
    std::ifstream in(path);
    ASH_TERMINATE_UNLESS(in, "Can't open " << path);
    unsigned height;
    unsigned width;
    std::string token;
    in >> token;
    in >> token;
    in >> token;
    ASH_TERMINATE_UNLESS(token == "height", INVALID_FORMAT_MSG);
    in >> height >> token;
    ASH_TERMINATE_UNLESS(token == "width", INVALID_FORMAT_MSG);
    in >> width >> token;
    ASH_TERMINATE_UNLESS(token == "map", INVALID_FORMAT_MSG);
    in.ignore();
    std::vector<int> obstacleMask(width * height);
    unsigned linearIndex = 0;
    for (Coordinate row = 0; row < height; ++row)
    {
        std::string line;
        ASH_TERMINATE_UNLESS(std::getline(in, line) && line.size() == width, INVALID_FORMAT_MSG);
        for (Coordinate col = 0; col < line.size(); ++col)
        {
            obstacleMask[linearIndex++] = line[col] == '@' || line[col] == 'T' ? 1 : 0;
        }
    }
    auto name = path.filename().string();
    return Map(width, height, obstacleMask, std::move(name));
}

Map Map::fromString(unsigned width,
                    unsigned height,
                    const std::string& obstacleString,
                    std::string name)
{
    std::vector<int> obstacleMask;
    obstacleMask.reserve(obstacleString.size());
    for (char c : obstacleString)
    {
        ASH_TERMINATE_UNLESS(c == '.' || c == '@', "Invalid character: " << c);
        obstacleMask.push_back(c == '@' ? 1 : 0);
    }
    return Map(width, height, obstacleMask, std::move(name));
}

Map::Map(unsigned width, unsigned height, const std::vector<int>& obstacleMask, std::string name)
    : _name(std::move(name))
    , _data(obstacleMask.size(), NON_TRAVERSABLE_CELL)
    , _width(width)
    , _height(height)
{
    _traversableCells.reserve(_data.size());
    ASH_TERMINATE_UNLESS(obstacleMask.size() == width * height, "Wrong size of data");
    for (unsigned i = 0; i < obstacleMask.size(); ++i)
    {
        if (obstacleMask[i] == 0)
        {
            _data[i] = _traversableCells.size();
            _traversableCells.push_back(Coordinates{i / width, i % width});
        }
    }
    initializeNeighbors();
}

unsigned Map::getHeight() const
{
    return _height;
}

unsigned Map::getWidth() const
{
    return _width;
}

unsigned Map::getSize() const
{
    return _data.size();
}

TraversableCellIndex Map::ravel(const Coordinates& coordinates) const
{
    return _data[linearize(coordinates)];
}

TraversableCellIndex Map::linearIndexToTraversableCellIndex(size_t index) const
{
    return _data[index];
}

Coordinates Map::unravel(TraversableCellIndex locationIndex) const
{
    return _traversableCells[locationIndex];
}

bool Map::isObstacle(const Coordinates& coordinates) const
{
    return _data[linearize(coordinates)] == NON_TRAVERSABLE_CELL;
}

TraversableCellIndex Map::getForwardLocation(TraversableCellIndex locationIndex,
                                             Orientation orientation) const
{
    return _outgoingNeighbors[calculateEdgeIndex(locationIndex, orientation)];
}

TraversableCellIndex Map::getBackwardLocation(TraversableCellIndex locationIndex,
                                              Orientation orientation) const
{
    return getForwardLocation(locationIndex, getOppositeOrientation(orientation));
}

Map::MaybeCoordinates Map::getForwardLocation(const Coordinates& cell,
                                              Orientation orientation) const
{
    Coordinates result = cell;
    switch (orientation)
    {
        case Orientation::EAST:
            result.col++;
            break;
        case Orientation::SOUTH:
            result.row++;
            break;
        case Orientation::WEST:
            result.col--;
            break;
        case Orientation::NORTH:
            result.row--;
            break;
        default:
            ASH_TERMINATE_UNLESS(false, "Unknown orientation: " << static_cast<int>(orientation));
    }
    if (result.row < _height && result.col < _width)
    {
        return result;
    }
    return std::nullopt;
}

Map::MaybeCoordinates Map::getBackwardLocation(const Coordinates& cell,
                                               Orientation orientation) const
{
    return getForwardLocation(cell, getOppositeOrientation(orientation));
}

const std::vector<Coordinates>& Map::getTraversableCells() const
{
    return _traversableCells;
}

size_t Map::getNumberOfValidAgentPositions() const
{
    return _traversableCells.size() * N_ORIENTATIONS;
}

size_t Map::getNumberOfTraversableCells() const
{
    return _traversableCells.size();
}

size_t Map::linearize(const Coordinates& coordinates) const
{
    return coordinates.row * _width + coordinates.col;
}

const std::string& Map::getName() const
{
    return _name;
}

void Map::initializeNeighbors()
{
    _outgoingNeighbors.resize(_traversableCells.size() * N_ORIENTATIONS, NON_TRAVERSABLE_CELL);
    for (const auto& traversableCell : _traversableCells)
    {
        for (auto orientation : ALL_ORIENTATIONS)
        {
            if (auto neighbor = getForwardLocation(traversableCell, orientation))
            {
                _outgoingNeighbors[calculateEdgeIndex(ravel(traversableCell), orientation)] =
                    ravel(*neighbor);
            }
        }
    }
}

std::ostream& operator<<(std::ostream& os, const Map& map)
{
    for (Coordinate row = 0; row < map.getHeight(); ++row)
    {
        for (Coordinate column = 0; column < map.getWidth(); ++column)
        {
            os << (map.isObstacle({row, column}) ? '@' : '.');
        }
        os << '\n';
    }
    return os;
}
}
