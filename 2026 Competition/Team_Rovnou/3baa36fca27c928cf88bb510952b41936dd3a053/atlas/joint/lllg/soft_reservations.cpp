#include "soft_reservations.h"

#include <algorithm>

namespace atlas {

// The time axis is the ACTION SLOT BOUNDARY, not the action: slot index t means "after t
// complete actions". A path's root sits at t=0 and its step k lands at t=k+1, so the two
// halves of an edge (where a robot WAS and where it IS GOING) are always one index apart
// and the swap test is a pair of lookups rather than a special case.
SoftReservationTable SoftReservationTable::build(const std::vector<GuidancePath>& bank,
                                                 int horizon, int cells, int exclude_robot) {
    SoftReservationTable t;
    t.horizon_ = horizon < 0 ? 0 : horizon;
    t.cells_ = cells < 0 ? 0 : cells;
    t.body_.assign(static_cast<std::size_t>(t.horizon_) + 1, {});
    t.claim_.assign(static_cast<std::size_t>(t.horizon_) + 1, {});

    const auto in_range = [&](int cell) { return cell >= 0 && cell < t.cells_; };

    for (const GuidancePath& p : bank) {
        if (p.robot < 0 || p.robot == exclude_robot) continue;
        int cur = p.root.cell();
        if (!in_range(cur)) continue;

        t.body_[0].push_back(Occ{cur, p.robot});

        int slot = 0;
        for (const GuidanceStep& s : p.steps) {
            if (slot >= t.horizon_) break;
            ++slot;
            const std::size_t at = static_cast<std::size_t>(slot);

            // A rotation's claim is the cell it TURNS TOWARD; a forward's claim IS the cell
            // it enters (already in `body`); a wait claims the cell it is standing in. Only
            // the first adds anything, and only it belongs in this ledger.
            if (in_range(s.claimed_cell) && s.claimed_cell != s.resulting_cell) {
                t.claim_[at].push_back(Occ{s.claimed_cell, p.robot});
            }
            if (!in_range(s.resulting_cell)) break;  // a broken step ends the path, never extends it
            t.body_[at].push_back(Occ{s.resulting_cell, p.robot});
            cur = s.resulting_cell;
        }
        t.terminal_.push_back(Term{cur, slot, p.robot});
    }

    const auto by_cell_robot = [](const Occ& a, const Occ& b) {
        if (a.cell != b.cell) return a.cell < b.cell;
        return a.robot < b.robot;
    };
    for (std::vector<Occ>& slice : t.body_) std::sort(slice.begin(), slice.end(), by_cell_robot);
    for (std::vector<Occ>& slice : t.claim_) std::sort(slice.begin(), slice.end(), by_cell_robot);
    std::sort(t.terminal_.begin(), t.terminal_.end(), [](const Term& a, const Term& b) {
        if (a.cell != b.cell) return a.cell < b.cell;
        if (a.last_slot != b.last_slot) return a.last_slot < b.last_slot;
        return a.robot < b.robot;
    });
    return t;
}

int SoftReservationTable::count_at(const std::vector<Occ>& slice, int cell) const {
    const auto lo = std::lower_bound(slice.begin(), slice.end(), cell,
                                     [](const Occ& o, int c) { return o.cell < c; });
    const auto hi = std::upper_bound(slice.begin(), slice.end(), cell,
                                     [](int c, const Occ& o) { return c < o.cell; });
    return static_cast<int>(hi - lo);
}

bool SoftReservationTable::holds(const std::vector<Occ>& slice, int cell, int robot) const {
    const Occ key{cell, robot};
    const auto it = std::lower_bound(slice.begin(), slice.end(), key, [](const Occ& a, const Occ& b) {
        if (a.cell != b.cell) return a.cell < b.cell;
        return a.robot < b.robot;
    });
    return it != slice.end() && it->cell == cell && it->robot == robot;
}

int SoftReservationTable::collisions(int action_slot, int from_cell, int to_cell) const {
    if (action_slot < 0 || action_slot >= horizon_) return 0;
    if (from_cell < 0 || from_cell >= cells_) return 0;
    if (to_cell < 0 || to_cell >= cells_) return 0;

    const std::size_t now = static_cast<std::size_t>(action_slot);
    const std::size_t then = now + 1;

    int total = count_at(body_[then], to_cell) + count_at(claim_[then], to_cell);

    // THE OPPOSITE EDGE. A head-on swap is: somebody who will be standing where I am now,
    // and who is standing where I am going. It is read from `body` alone -- a rotation's
    // claim is not a traversal and may never complete half of a swap that never happened.
    //
    // A transition that does not change cell (a wait, a rotation) has no directed edge at
    // all, so it is skipped: charging it would count a robot standing still TWICE, once as
    // a vertex and once as a "swap" with itself.
    if (from_cell != to_cell) {
        const std::vector<Occ>& incoming = body_[then];
        const auto lo = std::lower_bound(incoming.begin(), incoming.end(), from_cell,
                                         [](const Occ& o, int c) { return o.cell < c; });
        for (auto it = lo; it != incoming.end() && it->cell == from_cell; ++it) {
            if (holds(body_[now], to_cell, it->robot)) ++total;
        }
    }
    return total;
}

int SoftReservationTable::terminal_collisions(int action_slot, int cell) const {
    if (action_slot < 0 || cell < 0 || cell >= cells_) return 0;
    const auto lo = std::lower_bound(terminal_.begin(), terminal_.end(), cell,
                                     [](const Term& t, int c) { return t.cell < c; });
    int total = 0;
    for (auto it = lo; it != terminal_.end() && it->cell == cell; ++it) {
        // The robot's LAST body entry already sits at `last_slot`, so it is counted as a
        // vertex there. It becomes a TERMINAL occupant only strictly afterwards -- which is
        // what keeps a parked robot from being counted twice on the slot it parks.
        if (action_slot + 1 > it->last_slot) ++total;
    }
    return total;
}

}  // namespace atlas
