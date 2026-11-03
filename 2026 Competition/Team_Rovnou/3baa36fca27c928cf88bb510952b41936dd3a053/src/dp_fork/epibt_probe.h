#pragma once
// USER-COMMANDED PROBE (2026-07-04): submit "both plans fully implemented" to
// eval regardless of the dev verdict. The OP-track op-generation stack
// (EPIBT + op-SA + tierot + compounding acceptance) is env-gated (eval sets no
// env), so this settable map ref lets the planner turn it ON as a per-map
// DEFAULT on the plan-target maps (rand/room/maze/fulfill), leaving
// iron/orz/bos on the incumbent path (no plan proposed generation there).
// Set at planner init from MapConfig::epibt_probe. Env override still wins.
// KNOWN REGRESSION: remote A/B measured -13%..-40% vs incumbent — this is an
// empirical eval datapoint by explicit user command, not a ship candidate.
namespace DPFork::EpibtProbe {
inline bool& map_ref() { static bool v = false; return v; }
}  // namespace DPFork::EpibtProbe
