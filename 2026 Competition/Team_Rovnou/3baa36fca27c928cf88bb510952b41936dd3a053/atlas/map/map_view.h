#pragma once
// atlas::MapView -- an immutable, dimension-validated wrapper around the ONE
// rows/cols/map struct (geom/box_motion.h GridView). It deliberately does NOT
// introduce a second rows/cols/map type: it stores a GridView by value and only
// adds the guarantee every downstream consumer wants -- that
// rows*cols == map.size() (with checked arithmetic), rows/cols are non-negative,
// and the map pointer is non-null -- so that OrientedTopology and the route
// service can index the grid without re-validating.
//
// It is a *view*: like GridView it does not own the underlying vector<int>. The
// caller keeps the vector alive for as long as the MapView (and any topology
// still being *built* from it) is used. Artifacts built from a MapView, such as
// OrientedTopology, copy out their own arrays and do not retain the pointer.
//
// The free-cell convention is byte-identical to src/Grid.cpp / box_motion.h:
// map[loc] != 1 is FREE, 1 == wall. This header is compact and trivial, so it is
// header-only; the nontrivial graph construction lives in oriented_topology.cpp.
#include <cstddef>
#include <stdexcept>
#include <vector>

#include "geom/box_motion.h"  // GridView (rows, cols, const std::vector<int>* map)

namespace atlas {

class MapView {
public:
    // Validate and wrap an existing GridView. Throws std::invalid_argument on a
    // null map, a negative dimension, or a rows*cols != map.size() mismatch. The
    // product rows*cols is computed in 64-bit so int*int cannot overflow before
    // the size comparison.
    static MapView validated(const GridView& grid) {
        if (grid.map == nullptr) {
            throw std::invalid_argument("MapView: null map pointer");
        }
        if (grid.rows < 0 || grid.cols < 0) {
            throw std::invalid_argument("MapView: negative dimension");
        }
        const long long cells =
            static_cast<long long>(grid.rows) * static_cast<long long>(grid.cols);
        if (cells != static_cast<long long>(grid.map->size())) {
            throw std::invalid_argument("MapView: rows*cols != map.size()");
        }
        return MapView(grid);
    }

    // Convenience overload building the GridView from separate dims and a map.
    // The referenced vector must outlive the MapView (a non-owning view).
    static MapView validated(int rows, int cols, const std::vector<int>& map) {
        GridView g;
        g.rows = rows;
        g.cols = cols;
        g.map = &map;
        return validated(g);
    }

    int rows() const { return grid_.rows; }
    int cols() const { return grid_.cols; }

    // rows*cols in 64-bit; equal to map().size() by construction.
    long long cell_count() const {
        return static_cast<long long>(grid_.rows) * static_cast<long long>(grid_.cols);
    }

    const std::vector<int>& map() const { return *grid_.map; }
    const GridView& grid() const { return grid_; }

    // map[cell] != 1 is FREE. Assumes 0 <= cell < cell_count() (guaranteed for a
    // caller iterating the validated range).
    bool is_free(int cell) const { return (*grid_.map)[cell] != 1; }

private:
    explicit MapView(const GridView& grid) : grid_(grid) {}
    GridView grid_;
};

}  // namespace atlas
