// atlas::integration -- framework MAPFPlanner entry for the atlas-only build.
//
// In the atlas-only `lifelong-atlas` profile the three participant translation
// units the evaluator overwrites -- src/MAPFPlanner.cpp, src/TaskScheduler.cpp,
// src/Executor.cpp -- are REPLACED by these thin adapters. Each framework class
// method is DEFINED here by delegating to the already-built, process-local Atlas
// bridge free functions (integration/framework_bridge_entry.h). There is NO
// runtime arm gate in this profile: the Atlas controller is the only arm in this
// binary, so the methods call the bridge unconditionally, and no incumbent/other
// solver symbol is referenced.
//
// controller_initialize is idempotent (std::call_once inside the bridge), so it
// is safe to call it from both the planner and executor initialize() entries.
//
// This file matches the standalone/dependency-scan exemption glob
// integration/framework_*_entry.cpp, so the framework-free library build
// excludes it and the dependency scanner exempts its framework includes.
#include "MAPFPlanner.h"

#include "integration/framework_bridge_entry.h"

void MAPFPlanner::initialize(int preprocess_time_limit) {
    atlas::integration::controller_initialize(env, preprocess_time_limit);
}

void MAPFPlanner::plan(int time_limit, Plan& plan) {
    atlas::integration::controller_plan(env, time_limit, plan);
}
