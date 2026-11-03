#include "Edge.hpp"

#include "Utils.hpp"

namespace ash {

bool Edge::operator==(const Edge& other) const
{
    return cell == other.cell && direction == other.direction;
}
}

size_t std::hash<ash::Edge>::operator()(const ash::Edge& edge) const
{
    return ash::calculateEdgeIndex(edge.cell, edge.direction);
}
