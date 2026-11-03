#pragma once
#include <functional>

#include "Types.hpp"

namespace ash {

struct Edge
{
    TraversableCellIndex cell;
    Orientation direction;

    bool operator==(const Edge& other) const;
};

}

namespace std {

template <>
struct hash<ash::Edge>
{
    size_t operator()(const ash::Edge& edge) const;
};

}
