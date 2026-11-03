#pragma once
// DPFork: combined-track fork of the default_planner DECISION layer
// (planner / pibt / flow / search / default_executor). The DATA layer
// (Types.h, TrajLNS.h, heuristics, utils, heap, Memory, const) stays in
// namespace DefaultPlanner and is shared — heuristic tables are expensive
// (one BFS table per goal cell) and must not be duplicated.
//
// Selective using-declarations (NOT using-namespace: the forked decision
// functions exist in both namespaces and a blanket import would make every
// internal cross-call ambiguous).
#include "Types.h"
#include "TrajLNS.h"
#include "heuristics.h"
#include "utils.h"
#include "const.h"

namespace DPFork {

// ---- types ----
using DefaultPlanner::Traj;
using DefaultPlanner::TrajLNS;
using DefaultPlanner::HeuristicTable;
using DefaultPlanner::Dist2Path;
using DefaultPlanner::d2p;
using DefaultPlanner::HNode;
using DefaultPlanner::s_node;
using DefaultPlanner::Int4;
using DefaultPlanner::FW_Metric;
using DefaultPlanner::Neighbors;
using DefaultPlanner::DCR;
using DefaultPlanner::DONE;
using DefaultPlanner::PIBT_C;

// ---- heuristics / distance tables (shared global state) ----
using DefaultPlanner::init_heuristics;
using DefaultPlanner::init_heuristic;
using DefaultPlanner::get_heuristic;
using DefaultPlanner::get_h;
using DefaultPlanner::init_dist_2_path;
using DefaultPlanner::get_dist_2_path;
using DefaultPlanner::global_heuristictable;
using DefaultPlanner::global_neighbors;

// ---- grid utilities ----
using DefaultPlanner::init_neighbor;
using DefaultPlanner::getNeighborLocs;
using DefaultPlanner::getNeighbors;
using DefaultPlanner::validateMove;
using DefaultPlanner::manhattanDistance;
using DefaultPlanner::is_large_map;
using DefaultPlanner::get_d;

// ---- search infrastructure (Memory.h / heap.h / search_node.h) ----
using DefaultPlanner::MemoryPool;
using DefaultPlanner::pqueue;
using DefaultPlanner::re_f;
using DefaultPlanner::re_of;
using DefaultPlanner::cmp_less_f;
using DefaultPlanner::cmp_less_of;
using DefaultPlanner::pqueue_min_of;
using DefaultPlanner::pqueue_min_f;

// ---- timing constants (const.h) ----
using DefaultPlanner::PIBT_RUNTIME_PER_100_AGENTS;
using DefaultPlanner::MIN_PIBT_TIME;
using DefaultPlanner::TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE;
using DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
using DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;

}  // namespace DPFork
