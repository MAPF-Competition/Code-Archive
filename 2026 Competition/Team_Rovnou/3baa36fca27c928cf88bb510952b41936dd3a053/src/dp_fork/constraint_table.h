#pragma once

#include "path_table.h"

namespace DPFork {
namespace WLns {

// Thin read-only view over PathTable used by prioritized planning. It keeps the
// hard-constraint checks explicit at call sites while sharing the same compact
// reservation data with the soft objective.
class ConstraintTable {
   public:
    explicit ConstraintTable(const PathTable& paths) : paths_(paths) {}

    bool constrained_vertex(int t, int loc) const {
        return paths_.constrained_vertex(t, loc);
    }

    bool constrained_move(int t, int from, int to) const {
        return paths_.constrained_move(t, from, to);
    }

   private:
    const PathTable& paths_;
};

}  // namespace WLns
}  // namespace DPFork
