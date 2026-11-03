// atlas::integration -- framework TaskScheduler entry for the atlas-only build.
//
// Companion to framework_planner_entry.cpp: in the `lifelong-atlas` profile this
// TU DEFINES the framework TaskScheduler methods by delegating to the Atlas
// bridge free functions. No runtime arm gate, no incumbent/other solver symbol.
//
// controller_initialize is idempotent, so calling it here as well as from the
// planner/executor initialize() entries is safe.
//
// File name matches integration/framework_*_entry.cpp so the framework-free
// library build excludes it and the dependency scanner exempts its includes.
#include "TaskScheduler.h"

#include "integration/framework_bridge_entry.h"

void TaskScheduler::initialize(int preprocess_time_limit) {
    atlas::integration::controller_initialize(env, preprocess_time_limit);
}

void TaskScheduler::plan(int time_limit, std::vector<int>& proposed_schedule) {
    atlas::integration::controller_schedule(env, time_limit, proposed_schedule);
}
