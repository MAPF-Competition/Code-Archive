#pragma once
// ---------------------------------------------------------------------------
// lever_config — the single source of every LORR_* lever value, per map.
//
// WHY: the planner used to bake per-map behavior in C++ (classify() -> bucket ->
// set_orz_closure_defaults()/enable_room_defaults()/set_opw()/... with hardcoded
// literals) and fall back to compiled `env_knob(name, default)` literals. That
// made "what actually ran on this map" invisible: you had to read the code to
// reconstruct it. Now every lever lives in an explicit per-map file
// (config/maps/<map>.json), the binary loads the file for env->map_name, and rr
// records/displays the exact resolved set. No behavioral default lives in C++.
//
// PRECEDENCE (highest first):
//   1. environment variable  LORR_X   (farm A/B override; still works)
//   2. the per-map file      config/maps/<map_stem>.json
//   3. config/maps/default.json       (explicit baseline for unconfigured maps)
//   A key present in NONE of these is a configuration error (logged loudly).
//
// CONDITIONALS: a value may be a scalar, or an object resolved at load() time
// against the live fleet size / traversable-cell count:
//   {"frac": 0.30, "min": 1200}        -> max(min, round(frac * num_agents))
//   {"frac_trav": 0.104}               -> round(frac_trav * traversable)
//   {"value": 6, "when_agents_gte": 7500, "else": 1}
// so the per-map file stays explicit ("0.30 of the fleet, floor 1200") rather
// than hiding the formula in C++.
// ---------------------------------------------------------------------------
#include <string>

namespace lever_config {

// Load the config for `map_name` (e.g. "orz900d.map" or "orz900d"); resolve
// agent-count-conditional values against num_agents / traversable. `track` is
// "combined" | "sched" | "exec" (selects the per-track block when a lever
// differs by track). Call ONCE from MAPFPlanner::initialize() before any get_*.
void load(const std::string& map_name, int num_agents, int traversable,
          const std::string& track);

bool        has(const char* key);
int         get_int(const char* key);
double      get_double(const char* key);
bool        get_bool(const char* key);
std::string get_str(const char* key);

// The resolved (key -> value) set as pretty JSON — what rr records and what
// LORR_CONFIG_DUMP prints (for parity verification). Includes a per-key source
// tag (env / map / default / MISSING).
std::string dump_json();

// Which file was actually loaded (absolute path), or "" if only defaults.
const std::string& loaded_path();

}  // namespace lever_config
