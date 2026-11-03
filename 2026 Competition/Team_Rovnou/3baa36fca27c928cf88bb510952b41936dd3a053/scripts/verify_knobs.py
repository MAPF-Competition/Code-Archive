#!/usr/bin/env python3
"""Verify a run log's [Knobs] banner against the env configuration an A/B
arm intended to set. Exits nonzero on mismatch — making silently-inert
ablations (the 2026-06-11 incident: missing docker -e passthrough turned a
day of A/Bs into identical-config noise) structurally impossible.

Usage: verify_knobs.py <run.log> "<ENV assignments or empty>"
       verify_knobs.py --expect <run.log> "banner_key=value,..."
       verify_knobs.py --build-stamp <run.log> <expected-git-hash-prefix>
Self-test: verify_knobs.py --self-test
"""
import re
import sys

# env var -> (banner key, code default, semantics)
# semantics "opt-out": default ON, env off/0 disables.
# semantics "opt-in":  default OFF, env on/1 enables.
# semantics "fork":    default ON, env value "default" disables.
# MUST mirror the code defaults (delay_state.h / TaskScheduler.cpp / fork
# dispatch); commit 17b69f9 flipped planner_delay/frozen_sched to opt-in after
# the ablation evidence. rot_rank is now map-default capable after the maze gate.
KNOB_MAP = {
    "LORR_REASSIGN": ("reassign", True, "opt-out"),
    "LORR_FROZEN_SCHED": ("frozen_sched", False, "opt-in"),
    "LORR_WAREHOUSE_CUSTOM": ("warehouse_custom", False, "opt-in"),
    "LORR_DELAY_AWARE": ("delay_aware", False, "opt-in"),
    # Safe congestion-bypass (the re-engineered I1 executor bypass,
    # src/dp_fork/default_executor.cpp PASS 2, gated by the L6 invalid-action
    # checker src/dp_fork/action_check.h). A FRESH knob, NOT the tainted
    # LORR_DELAY_AWARE: opt-in, default OFF (R2). The banner prints the ENV
    # INTENT (TaskScheduler.cpp, same pattern as delay_aware), so "opt-in"
    # semantics verify LORR_EXEC_BYPASS=on/off strictly.
    "LORR_EXEC_BYPASS": ("exec_bypass", False, "opt-in"),
    "LORR_BTPG_SWITCH": ("btpg_switch", False, "opt-in"),
    # Stall-triggered LaCAM deadlock rescue valve (src/dp_fork/rescue_valve.h
    # enabled() is the single gate; the banner calls it directly). Opt-in,
    # default OFF (R3): no map arms it, so the unset arm always shows OFF.
    # LORR_RESCUE_BUDGET/MAXN/MIN/WINDOW are value knobs (bench passthrough
    # only, not banner-verified, like LORR_CONG_W).
    "LORR_RESCUE": ("rescue", False, "opt-in"),
    # Cross-map guidance-transfer feature diagnostic (src/dp_fork/guide_transfer.h
    # enabled() is the single gate; the banner calls it directly). Opt-in,
    # default OFF: no map arms it, so the unset arm always shows OFF. The actual
    # transfer is an OFFLINE CMA warm-start (scripts/ggo/transfer.py); this knob
    # only turns on a once-at-init [GTRANSFER] feature summary for validation.
    "LORR_GUIDE_TRANSFER": ("guide_transfer", False, "opt-in"),
    # Articulation-point hierarchical decomposition diagnostic
    # (src/dp_fork/hier_decomp.h enabled() is the single gate; the banner calls
    # it directly). Opt-in, default OFF: no map arms it. The knob only turns on
    # a once-at-init [HIER] region/portal summary; it steers no decision.
    "LORR_HIER": ("hier", False, "opt-in"),
    # Space-time junction reservation scheduler (src/dp_fork/junction_reservation.h
    # enabled() is the single gate; the banner calls it directly). Opt-in,
    # default OFF: no map arms it. LORR_JUNC_HORIZON is a value knob (bench
    # passthrough only, not banner-verified, like LORR_CONG_W).
    "LORR_JUNC_RESERVE": ("junc_reserve", False, "opt-in"),
    "LORR_DOOR_DETOUR": ("door_detour", False, "opt-in"),
    # Per-candidate first-portal reassignment inside the room anytime arm
    # (src/dp_fork/map_config.h portal_reseed_requested is the single gate the
    # banner prints; the planner's portal snapshot additionally requires
    # guidance_mode=local — assert that via the [MapConfig] banner token).
    # Opt-in, default OFF: no map arms it, separate from LORR_ANNEAL_EXEC so
    # A/Bs can flip the reseed while holding the portal-phase arm fixed.
    "LORR_PORTAL_RESEED": ("portal_reseed", False, "opt-in"),
    # ERRAND LOOK-THROUGH steer: opt-in, default OFF. The banner prints the ENV
    # INTENT (TaskScheduler.cpp onoff, same pattern as door_detour).
    "LORR_ERRAND_LOOKTHROUGH": ("errand_lt", False, "opt-in"),
    "LORR_PLANNER_DELAY": ("planner_delay", False, "opt-in"),
    # Rotation-aware PIBT ranking is map-default capable: off globally, on for
    # maze after the 2026-06-25 12-seed gate. Explicit on/off still verifies.
    "LORR_ROT_RANK": ("rot_rank", None, "map"),
    "LORR_FW_CAP": ("fw_cap", True, "opt-out"),
    "LORR_FW": ("fw", None, "map"),
    "LORR_FW_NOPRICE": ("fw_noprice", False, "opt-in"),
    "LORR_FW_JACOBI": ("fw_jacobi", False, "opt-in"),
    "LORR_FW_MULTISTART": ("fw_multistart", False, "opt-in"),
    "LORR_ORACLE": ("oracle", True, "opt-out"),
    # S1-M1 ALT subset selection. Opt-in default OFF; the banner calls the
    # same gate dist_oracle.h dispatches on.
    "LORR_ALT_SUBSET": ("alt_subset", False, "opt-in"),
    # Orientation-aware exact h over (pos, dir) nodes
    # (src/dp_fork/orient_h.h enabled() is the single gate; the banner
    # calls it directly). LORR_ORIENT_MB is a value knob (like
    # LORR_DIST_MB) and is not banner-verified.
    "LORR_ORIENT": ("orient", False, "opt-in"),
    # SM2(b) local guidance (src/dp_fork/local_phi.h enabled() is the single
    # gate; the banner calls it directly). Map-default capable: random ships it
    # ON, other maps can stay OFF, and explicit LORR_PHI=on/off still verifies
    # strictly. LORR_PHI_W/M/H/KEY/FROZEN are value knobs (like LORR_CONG_W),
    # not banner-verified.
    "LORR_PHI": ("phi", None, "map"),
    # Production PIBT regret tie-break (src/dp_fork/pibt_regret.h, Phase R).
    "LORR_PIBT_REGRET": ("pibt_regret", False, "opt-in"),
    # Exact all-pairs distance tier (src/dp_fork/allpairs_oracle.h, orz P0).
    "LORR_ALLPAIRS": ("allpairs", False, "opt-in"),
    # BTPG v2 ghost switch (btpg_switch.h, executor order-wait fix).
    "LORR_BTPG_V2": ("btpg_v2", False, "opt-in"),
    # Rotation-aware PICKUP cost in the custom task scheduler
    # (src/dp_fork/sched_orient.h enabled() is the single gate; the banner
    # calls it directly). Opt-in, default OFF (R3): no map flips it yet, so
    # the unset arm always shows OFF (the LORR_TRAFFIC precedent, not "map").
    "LORR_SCHED_ORIENT": ("sched_orient", False, "opt-in"),
    # EPIBT(3) action sampler in the fork planner (src/dp_fork/epibt_core.h
    # enabled() is the single gate; the banner calls it directly).
    "LORR_EPIBT": ("epibt", False, "opt-in"),
    "LORR_EPIBT_SA": ("epibt_sa", False, "opt-in"),
    "LORR_EPIBT_COMMIT1": ("epibt_commit1", False, "opt-in"),
    "LORR_EPIBT_FLOW_OP": ("epibt_flow_op", False, "opt-in"),
    "LORR_EPIBT_STRAIGHT_OP": ("epibt_straight_op", False, "opt-in"),
    # OP2 tie-level rotation-aware objective (src/dp_fork/epibt_tierot.h
    # enabled() is the single gate; the banner calls it directly).
    "LORR_EPIBT_TIEROT": ("epibt_tierot", False, "opt-in"),
    # OP3 op-assignment anneal + compounding acceptance (epibt_core.h gates).
    # LORR_EPIBT_OPSA_FLIPS is a value knob (not banner-verified).
    "LORR_EPIBT_OPSA": ("epibt_opsa", False, "opt-in"),
    "LORR_EPIBT_OPSA_TPUT": ("epibt_opsa_tput", False, "opt-in"),
    "LORR_EPIBT_AGE": ("epibt_age", False, "opt-in"),
    "LORR_EPIBT_RACE": ("epibt_race", False, "opt-in"),
    "LORR_RACE_MEM_LOG": ("race_mem_log", False, "opt-in"),
    # EPIBT opt-in extensions (src/dp_fork/epibt_ext.h dr_enabled() /
    # jam_enabled() are the single gates; the banner calls them directly):
    # delay-robust reservations + jam-aware h term.
    "LORR_EPIBT_DR": ("epibt_dr", False, "opt-in"),
    "LORR_EPIBT_JAM": ("epibt_jam", False, "opt-in"),
    # Directed lane fields (src/dp_fork/lane_field.h enabled() is the
    # single gate; the banner calls it directly).
    # "map" semantics: the effective default is per-map (MapConfig), so an
    # UNSET env means the verifier cannot know the expectation — skip.
    # Explicit on/off still verifies strictly (the incident class this
    # tool exists for is env-intent vs binary mismatch).
    "LORR_LANES": ("lanes", None, "map"),
    # Restart racing over PIBT rollouts (src/dp_fork/restart_racing.h
    # enabled() is the single gate; the banner calls it directly).
    "LORR_RESTARTS": ("restarts", None, "map"),
    "LORR_RACE_TPUT": ("race_tput", False, "opt-in"),
    "LORR_ACCEPT_LOG": ("accept_log", False, "opt-in"),
    "LORR_OPGEN_SCORE_LOG": ("opgen_score_log", False, "opt-in"),
    "LORR_ROUTE_EFF": ("route_eff", False, "opt-in"),
    "LORR_FLOWSUM": ("flowsum", False, "opt-in"),
    "LORR_BASE_DIVERSITY": ("base_diversity", False, "opt-in"),
    # FW budget reallocation experiment: skips Frank-Wolfe and implicitly
    # runs restart racing with base diversity (fw_realloc.h is the single gate).
    "LORR_FW_REALLOC": ("fw_realloc", False, "opt-in"),
    # Flow-aware destroy-repair refine (src/dp_fork/refine.h enabled() is the
    # single gate; K/PAR/THREADS/NBR are value knobs printed in [Refine]).
    "LORR_REFINE": ("refine", False, "opt-in"),
    # AE-1 realized-domain annealing (src/dp_fork/anneal_exec.h enabled() is
    # the single gate; ITERS is a value knob printed in [ANNEAL]).
    "LORR_ANNEAL_EXEC": ("anneal_exec", False, "opt-in"),
    # P1 dynamic priority cap (src/dp_fork/dyn_fleet.h enabled() is the
    # single gate; ALPHA is a value knob, not banner-verified).
    "LORR_DYN_FLEET": ("dyn_fleet", False, "opt-in"),
    # Parallel restart racing (src/dp_fork/restart_racing.h
    # restarts_par_enabled() is the single gate; the banner calls it
    # directly). Opt-in, default OFF (R3): spreads the K plain best-of-K
    # rollouts across threads. LORR_RESTARTS_THREADS and LORR_RESTARTS_K are
    # value knobs (like LORR_CONG_W) and are not banner-verified.
    "LORR_RESTARTS_PAR": ("restarts_par", False, "opt-in"),
    # SA acceptance inside restart racing (restart_racing.h sa_override()
    # is the single three-state gate; the banner calls it directly). The
    # banner prints "sa=auto" when the env is unset — the per-map
    # MapConfig.sa_anneal default applies in the planner — and the on/off
    # verifier below deliberately skips non-on/off tokens, so only
    # explicit overrides are checked (the guidance precedent).
    "LORR_SA": ("sa", False, "opt-in"),
    # Live congestion counter (src/dp_fork/congestion.h enabled() is the
    # single three-state gate; the banner calls it directly AFTER the map
    # default is applied, so it prints the EFFECTIVE state). "map"
    # semantics like LORR_LANES: unset env -> per-map default
    # (MapConfig.cong_w, ships 0 everywhere), so the verifier skips unset;
    # explicit on/off still verifies strictly. LORR_CONG_W is a value knob
    # (like LORR_GUIDE_P) and is not banner-verified.
    "LORR_CONG": ("cong", None, "map"),
    # Unified traffic signal (src/dp_fork/traffic_signal.h enabled() is the
    # single three-state gate; the banner calls it directly). Opt-in, default
    # OFF: it has NO MapConfig default yet (no map flips it), so the env on/1
    # arm enables and the unset arm shows OFF — "opt-in" semantics, not "map".
    # LORR_TRAFFIC_WS/WE are value knobs (not banner-verified, like
    # LORR_CONG_W).
    "LORR_TRAFFIC": ("traffic", False, "opt-in"),
    # Heap-greedy global task assignment (src/dp_fork/global_assign.h
    # enabled() is the single gate; the banner calls it directly). Opt-in,
    # default OFF (R3): the L5 bench (tools/bench_sched.cpp) measured the
    # default custom path's arbitrary agent order leaving 8.8-11.2% regret vs
    # Hungarian; global-greedy order recovers ~70% of it.
    "LORR_GLOBAL_ASSIGN": ("global_assign", None, "map"),
    # Per-map idle-agent dwell dispersal (src/dp_fork/idle_dwell.h). "map"
    # semantics like LORR_GLOBAL_ASSIGN: env on/off wins, unset follows
    # MapConfig.idle_dwell (ships false everywhere). Printed to the [Knobs]
    # banner (TaskScheduler.cpp onoff("idle_dwell", ...)), so it must be
    # verifiable here (R2 invariant — every banner knob is checkable).
    "LORR_IDLE_DWELL": ("idle_dwell", None, "map"),
    # Production anytime-LNS-over-EPIBT gate (src/dp_fork/lns_gate.h).
    # Map semantics: current map default is OFF everywhere, but the gate is
    # explicitly map-default capable; unset env is skipped while explicit
    # on/off overrides are verified strictly.
    "LORR_LNS": ("lns", None, "map"),
    "LORR_LNS_PUSHINT": ("lns_pushint", False, "opt-in"),
    # Parallel guide-path build (src/dp_fork/parallel_guide.h). Map semantics:
    # iron ships it on after the deterministic guide-A* tie-break fixed the
    # race-confounded regression; explicit on/off still verifies strictly.
    "LORR_GUIDE_PAR": ("guide_par", None, "map"),
    # Idle guide pruning (src/dp_fork/guide_budget.h). Opt-in after the
    # 2026-06-25 remote A/B reduced wall time but regressed tasks on orz and
    # iron_mini at 1000 ticks.
    "LORR_SKIP_IDLE_GUIDE": ("skip_idle_guide", False, "opt-in"),
    # Keep a rebuild-required old-task trajectory in FW flow, but prevent
    # PIBT from ranking cells with its stale distance-to-path field.
    "LORR_STALE_GUIDE_BYPASS": ("stale_guide_bypass", False, "opt-in"),
    # S1-M1 hybrid guide admission: the only activating token is "stuck".
    "LORR_GUIDE_ADMIT": ("guide_admit", False, "stuck"),
    # O1-D(ii) guide admission fill. Map semantics because orz can ship it
    # with guide_share while explicit on/off arms still verify strictly.
    "LORR_GUIDE_ADMIT_FILL": ("guide_admit_fill", None, "map"),
    # O1-C per-goal exact BFS prewarm for guide A*. Default OFF; explicit on
    # prewarms unique guide goals into DistOracle's LRU before the A* loop.
    "LORR_GOAL_BFS": ("goal_bfs", False, "opt-in"),
    # O1C v3 background BFS prefetch (docs/O1C_V3_BG_PREFETCH_PLAN.md). Default
    # OFF; requires LORR_GOAL_BFS=on (a no-op + one warning line otherwise --
    # see DistOracle::goal_bfs_prefetch_enabled()). The banner prints the ENV
    # INTENT the same way goal_bfs above does, so explicit on/off still
    # verifies strictly even though the EFFECTIVE state also depends on
    # goal_bfs. LORR_GOAL_BFS_PREFETCH_THREADS is a value knob (bench
    # passthrough only, not banner-verified, like LORR_ALT_K).
    "LORR_GOAL_BFS_PREFETCH": ("goal_bfs_prefetch", False, "opt-in"),
    "LORR_PROG_LOG": ("prog_log", False, "opt-in"),
    "LORR_ANTI_OSC": ("anti_osc", False, "opt-in"),
    # guidance banner reports the ENV OVERRIDE only (map default applies
    # later in planner init); expected state mirrors the override or "auto".

    # 2024 Code-Archive audit scheduler levers (src/dp_fork/sched_extras.h and
    # the steal-all path in src/reassignment.h), ALL opt-in default OFF (R3),
    # each banner-printed via its REAL gate. cost_shape uses "shape" semantics
    # (on whenever LORR_COST_SHAPE is a non-"makespan" token); percell_cap uses
    # "count" semantics (on whenever LORR_PERCELL_CAP > 0); mincost_flow and
    # steal_all are plain opt-in on/off gates. LORR_COST_K and the numeric
    # LORR_PERCELL_CAP value itself are value knobs (like LORR_CONG_W), not
    # banner on/off keys.
    "LORR_COST_SHAPE": ("cost_shape", False, "shape"),
    "LORR_SCHED_CONG": ("sched_cong", False, "opt-in"),
    "LORR_NARROW_PENALTY": ("narrow", False, "count"),
    "LORR_EARLY_FINISH": ("early_finish", False, "opt-in"),
    "LORR_TASK_AGE": ("task_age", False, "opt-in"),
    "LORR_PERCELL_CAP": ("percell_cap", False, "count"),
    "LORR_MINCOST_FLOW": ("mincost_flow", False, "opt-in"),
    "LORR_STEAL_ALL": ("steal_all", False, "opt-in"),

    # GPU multi-source BFS distance backbone (src/dp_fork/gpu_dist.h
    # enabled() is the single gate; the banner calls it directly). Opt-in,
    # default OFF: it ships OFF everywhere until a diagnostic submission proves
    # the eval-box GPU path is byte-correct vs the CPU twin (CPU-only builds —
    # local/remote/default eval image — are byte-identical to today). The
    # banner prints enabled() (the ENV INTENT, like every other opt-in gate),
    # so "opt-in" semantics verify LORR_GPU_DIST=on/off strictly. Whether a
    # device is actually present is reported by a SEPARATE informational
    # "gpu=on/off" token (not a KNOB_MAP key); the GPU path runs only when both
    # gpu_dist=on AND gpu=on (gpu_path_active = enabled && available).
    "LORR_GPU_DIST": ("gpu_dist", False, "opt-in"),

    # Winner parallel/cooperative + LaCAM-seed refine path
    # (src/dp_fork/winner_gate.h). All opt-in default OFF: the env-only gates
    # plan() dispatches on (WGate enabled / plns_enabled / coop_enabled /
    # async_enabled / lacam_seed_enabled), each banner-printed via its REAL gate
    # (TaskScheduler.cpp) so an A/B verifies strictly. Production sets no env ->
    # the whole winner path is DORMANT (the binary falls back to PIBT), which is
    # exactly why these tokens exist: to PROVE activation in a scored run,
    # independent of the separate LORR_WLNS_LOG trace gate.
    "LORR_WLNS": ("wlns", False, "opt-in"),
    "LORR_PLNS": ("plns", False, "opt-in"),
    "LORR_PLNS_COOP": ("coop", False, "opt-in"),
    "LORR_ASYNC": ("async", False, "opt-in"),
    "LORR_WLNS_LACAM": ("wlns_lacam", False, "opt-in"),
    # Static lane edge-penalty in the LNS objective (winner_gate.h
    # mw_edge_enabled(), default ON, effective only when MW weights are active).
    # Opt-out: set off/0 to drop it. The FW-free anti-gridlock lever;
    # whitelisting LORR_WLNS_MW_EDGE into bench.sh (this change set) stops a
    # Docker -e strip from silently forcing the default-ON path on an OFF arm.
    "LORR_WLNS_MW_EDGE": ("mw_edge", True, "opt-out"),

    "LORR_PLANNER": ("fork_planner", True, "fork"),
    "LORR_EXEC": ("fork_exec", True, "fork"),

    # rovnou from-scratch stack (rovnou/IMPLEMENTATION_PLAN.md M0).
    # These are dev env gates only; shipping remains per-map pin based.
    "LORR_ROVNOU": ("rovnou", False, "opt-in"),
    # Hierarchical portal routing kernel (rovnou/static/portal_graph.h +
    # fast/portal_heuristic.h). Replaces per-goal full-map fields; default OFF.
    "LORR_ROVNOU_EXEC_COMPAT": ("rovnou_exec_compat", True, "opt-out"),
    "LORR_ROVNOU_ROT_COMMIT": ("rovnou_rot_commit", False, "opt-in"),
    "LORR_ROVNOU_HEAT": ("rovnou_heat", False, "dev-only"),
    "LORR_ROVNOU_ORI_H": ("ori_h", False, "opt-in"),
    # V5 P1: dp_fork's faithful soft path score (d2p + togo). Owner-wired ahead
    # of the mechanism so the worker's node cannot fail four-point lint (b).
    "LORR_ROVNOU_PATH_SCORE": ("path_score", False, "opt-in"),
    # P0.5 platoon-tax diagnostic: reads agent_command, never writes it.
    "LORR_ATLAS_TAX": ("atlas_tax", False, "dev-only"),
    "LORR_ROVNOU_DEADLINE": ("rovnou_deadline", False, "opt-in"),
    "LORR_ROVNOU_GUIDE_COMMIT": ("rovnou_guide_commit", False, "opt-in"),
    "LORR_ROVNOU_HEAD_ONLY": ("rovnou_head_only", False, "opt-in"),
    "LORR_ROVNOU_TURN_COST": ("rovnou_turn_cost", False, "opt-in"),
    "LORR_STAGE_TRACE": ("stage_trace", False, "dev-only"),
    "LORR_ROVNOU_PORTAL": ("rovnou_portal", False, "opt-in"),
    "LORR_ROVNOU_PORTAL_PRICE": ("rovnou_portal_price", False, "opt-in"),
    "LORR_ROVNOU_SLOW": ("rovnou_slow", False, "opt-in"),
    "LORR_ROVNOU_MID": ("rovnou_mid", False, "opt-in"),
    "LORR_ROVNOU_FAST": ("rovnou_fast", False, "opt-in"),
    "LORR_ROVNOU_EXEC": ("rovnou_exec", False, "opt-in"),
    "LORR_ROVNOU_WINDOW": ("rovnou_window", False, "opt-in"),
    # A-lite: the DEFAULT-OFF decision/observation shadow cross-tab. Pure observability -- it
    # changes no classification, no fleet gate, no GO/STOP and no published action (byte-identical
    # ON vs OFF, 3/3 matched pairs on maze). It belongs in KNOB_MAP and not VALUE_KNOB_MAP because
    # the banner token is `atlas_shadow=on|off`: parse_banner() keeps only `on`/`off` values, so a
    # VALUE_KNOB_MAP entry would be dropped from the banner dict and verify nothing forever.
    "LORR_ATLAS_SHADOW": ("atlas_shadow", False, "opt-in"),
    # The FILL-ONLY scheduler arm: the greedy is handed the robots and tasks SchedulePatch can
    # actually publish (unassigned free robots, Available tasks) instead of every unlocked robot and
    # every unlocked task. DEFAULT-OFF; the banner token is `atlas_fill_only=on|off`, so it belongs
    # in KNOB_MAP and not VALUE_KNOB_MAP.
    "LORR_ATLAS_FILL_ONLY": ("atlas_fill_only", False, "opt-in"),
}

VALUE_KNOB_MAP = {
    # Frank-Wolfe wall slice cap in milliseconds. The unset default is
    # map-dependent; every map now pins -1 (uncapped) after the ms-cap caused
    # the 2026-06-26 production -32% regression. A negative/invalid env value
    # falls back to that map default (-1); explicit nonnegative arms verify exact.
    "LORR_FW_MS": ("fw_ms", "-1", "map-nonnegative-int"),
    # Frank-Wolfe deterministic per-cycle replan cap. 0 means unbounded full
    # pass; explicit nonnegative env arms verify exact.
    "LORR_FW_REPLAN_CAP": ("fw_replan_cap", "0", "map-nonnegative-int"),
    # Guide-path wall slice cap in milliseconds. Unset/negative keeps the
    # planner's existing flow deadline; explicit nonnegative env arms are
    # verified exactly through the [Knobs] banner.
    "LORR_GUIDE_MS": ("guide_ms", "-1", "map-nonnegative-int"),
    # Guide/FW episode-budget split. Unset follows the map pin and is skipped
    # by the verifier; explicit 0..100 arms and the off kill switch verify
    # exactly against the [Knobs] banner.
    "LORR_GUIDE_SHARE": ("guide_share", "off", "map-share"),
    # Number of ALT landmarks for S1-M1. Code default is 16; positive values
    # clamp to the dist_oracle.h guardrail 128.
    "LORR_ALT_K": ("alt_k", "16", "alt-k"),
    "LORR_ALT_SEL": ("alt_sel", "fp", "alt-sel"),
    # LNS init-rollout priority mode. Unset/unknown preserves the legacy
    # static order; "stuck" includes per-step recompute plus stuck-boost.
    "LORR_LNS_PRIO": ("lns_prio", "static", "lns-prio"),
    # Restart/refine candidate acceptance score. Unknown tokens fall back to
    # the historical block_score arm; the legacy LORR_RACE_TPUT boolean is
    # still verified through KNOB_MAP as race_tput.
    "LORR_RACE_SCORE": ("race_score", "block", "race-score"),
    "LORR_RACE_WRITEBACK": ("race_writeback", "off", "race-writeback"),
    # Repair-plan Phase 2.2: move only the final replay safety checkpoint.
    # Unknown values preserve the historical full-horizon evaluation.
    "LORR_ANNEAL_EVAL_HORIZON": (
        "anneal_eval_horizon", "full", "anneal-eval-horizon"),
    # Admission ranker: historical p90, near-commit realized area, or the
    # executor-stage chain-ETA proxy. Unknown stays historical.
    "LORR_ANNEAL_ADMISSION": (
        "anneal_admission", "p90", "anneal-admission"),
    # Room-only A0 record/inject diagnostic. Structured record/inject payloads
    # resolve to their explicit mode; malformed values fail closed as error.
    "LORR_A0_PROBE": ("a0_probe", "off", "a0-probe"),
    "LORR_EPIBT_RACE_K": ("epibt_race_k", "0", "epibt-race-k"),
    "LORR_ROVNOU_KSTAR_INIT": ("rovnou_kstar_init", "0", "nonnegative-int"),
    "LORR_ROVNOU_PUSH_BOUND": ("rovnou_push_bound", "4000", "nonnegative-int"),
    "LORR_ROVNOU_STAGED_DEPTH": ("rovnou_staged_depth", "3", "nonnegative-int"),
    "LORR_ROVNOU_BURST_THREADS": ("rovnou_burst_threads", "1", "nonnegative-int"),
    "LORR_ROVNOU_FLOW_THREADS": ("rovnou_flow_threads", "1", "nonnegative-int"),
    "LORR_ROVNOU_DEADLINE_UNITS_PER_MS": (
        "rovnou_deadline_units_per_ms", "20000", "nonnegative-int"),
    "LORR_ROVNOU_FLOW_BATCH": ("rovnou_flow_batch", "0", "nonnegative-int"),
    "LORR_ATLAS_TAX_EVERY": ("atlas_tax_every", "1", "nonnegative-int"),
    # --- atlas controller (LORR_CONTROLLER=atlas) S6 four-point knobs --------
    # Token source is the [ATLAS:CONFIG] banner (parse_banner_tokens also reads
    # it; atlas_* names cannot collide with the legacy [Knobs] tokens). All use
    # map- kinds: the banner prints the RESOLVED per-map/per-run value, so the
    # expectation is checked only when an A/B arm explicitly sets the env var.
    "LORR_ATLAS_CAND_CAP": ("atlas_cand_cap", "-1", "map-nonnegative-int"),
    "LORR_ATLAS_REPAIR": ("atlas_repair", "map", "map-onoff"),
    "LORR_ATLAS_REROUTE": ("atlas_reroute", "-1", "map-nonnegative-int"),
    "LORR_ATLAS_HORIZON": ("atlas_horizon", "-1", "map-nonnegative-int"),
    "LORR_ATLAS_STALL_RELEASE": (
        "atlas_stall_release", "-1", "map-nonnegative-int"),
}


def expected_states(env_string):
    """Start from code defaults; apply env assignments per knob semantics."""
    states = {banner: default for banner, default, _ in KNOB_MAP.values()
              if default is not None}
    for assign in env_string.split():
        if "=" not in assign:
            continue
        var, val = assign.split("=", 1)
        if var not in KNOB_MAP:
            continue
        banner, _, kind = KNOB_MAP[var]
        if kind == "map":
            if val in ("on", "1"):
                states[banner] = True
            elif val in ("off", "0"):
                states[banner] = False
            continue
        if kind == "fork":
            states[banner] = val != "default"
        elif kind == "opt-out":
            states[banner] = val not in ("off", "0")
        elif kind == "shape":
            # LORR_COST_SHAPE: on for any non-default ("makespan") token;
            # unknown tokens fall back to makespan in code, so they are off.
            states[banner] = val in ("pickup", "pickupk")
        elif kind == "count":
            # LORR_PERCELL_CAP: numeric; on when > 0 (the cap is active).
            try:
                states[banner] = int(val) > 0
            except ValueError:
                states[banner] = False
        elif kind == "stuck":
            states[banner] = val == "stuck"
        else:  # opt-in
            states[banner] = val in ("on", "1")
    return states


def normalize_value(kind, value, default):
    if kind == "alt-sel":
        return "mix" if value == "mix" else default
    if kind == "alt-k":
        try:
            n = int(value)
        except ValueError:
            return default
        if n <= 0:
            return default
        return str(min(n, 128))
    if kind == "lns-prio":
        if value in ("step", "on", "1"):
            return "step"
        if value in ("stuck", "boost", "stuck-boost"):
            return "stuck"
        return default
    if kind == "race-score":
        return value if value in ("block", "tput", "tput2") else default
    if kind == "race-writeback":
        return value if value in ("off", "traj", "commit") else default
    if kind == "anneal-eval-horizon":
        return value if value in ("full", "p90", "commit_mult") else default
    if kind == "anneal-admission":
        return value if value in (
            "p90", "near_commit", "chain_eta") else default
    if kind == "a0-probe":
        if value in ("off", "0"):
            return "off"
        if value.startswith("a0_record:"):
            return "record"
        if value.startswith("a0_inject:"):
            return "inject"
        return "error"
    if kind == "epibt-race-k":
        try:
            n = int(value)
        except ValueError:
            return default
        if n < 0:
            return default
        return str(min(n, 64))
    if kind == "map-onoff":
        # A per-map on/off gate (atlas_repair): the env arm may force on/off;
        # anything else keeps the per-map resolution (not verified when unset).
        return value if value in ("on", "off") else default
    if kind in ("nonnegative-int", "map-nonnegative-int"):
        try:
            n = int(value)
        except ValueError:
            return default
        return str(n) if n >= 0 else default
    if kind == "map-share":
        if value == "off":
            return "off"
        try:
            n = int(value)
        except ValueError:
            return default
        if n < 0:
            return default
        return str(min(n, 100))
    return value


def expected_values(env_string):
    values = {
        banner: default for banner, default, kind in VALUE_KNOB_MAP.values()
        if not kind.startswith("map-")
    }
    legacy_a0_prefix = False
    for assign in env_string.split():
        if "=" not in assign:
            continue
        var, val = assign.split("=", 1)
        if var == "LORR_ANNEAL_ADMISSION" and val.startswith("a0_"):
            legacy_a0_prefix = True
        if var not in VALUE_KNOB_MAP:
            continue
        banner, default, kind = VALUE_KNOB_MAP[var]
        values[banner] = normalize_value(kind, val, default)
    if legacy_a0_prefix:
        values["a0_probe"] = "error"
    return values


def requested_value_keys(env_string):
    keys = set()
    for assign in env_string.split():
        if "=" not in assign:
            continue
        var, _ = assign.split("=", 1)
        if var in VALUE_KNOB_MAP:
            keys.add(VALUE_KNOB_MAP[var][0])
    return keys


def parse_banner_tokens(text):
    # The legacy planner prints [Knobs]; the atlas controller prints its
    # four-point banner as [ATLAS:CONFIG] (atlas_* token names, disjoint from
    # the legacy set). Merge both so an atlas arm's knobs are verified with the
    # same machinery; a run with NEITHER banner still fails loudly.
    tokens = {}
    m = re.search(r"\[Knobs\]((?: \w+=\S+)+)", text)
    if m:
        tokens.update(re.findall(r"(\w+)=(\S+)", m.group(1)))
    a = re.search(r"\[ATLAS:CONFIG\]((?: \S+=\S+)+)", text)
    if a:
        tokens.update(re.findall(r"(\w+)=(\S+)", a.group(1)))
    # [MapConfig] <name> key=value...: planner-side per-map wiring (e.g.
    # guidance_mode=local, repair-plan Phase 1). Merged WITHOUT overwriting:
    # the [Knobs] "guidance" token reports ENV INTENT while [MapConfig]
    # prints the applied state — the legacy checks must keep seeing the
    # former, so only keys absent from [Knobs]/[ATLAS:CONFIG] land here.
    mc = re.search(r"\[MapConfig\] \S+((?: \w+=\S+)+)", text)
    if mc:
        for key, value in re.findall(r"(\w+)=(\S+)", mc.group(1)):
            tokens.setdefault(key, value)
    return tokens if tokens else None


def parse_build_stamp(text):
    m = re.search(r"\[BUILD\]\s+stamp=([^\s]+)", text)
    return m.group(1) if m else None


def parse_expectations(expect_string):
    out = {}
    if not expect_string:
        return out
    for raw in re.split(r"[,\s]+", expect_string.strip()):
        if not raw:
            continue
        if "=" not in raw:
            raise ValueError(f"bad expectation token {raw!r}; use key=value")
        key, value = raw.split("=", 1)
        if not key or not value:
            raise ValueError(f"bad expectation token {raw!r}; use key=value")
        out[key] = value
    return out


def parse_banner(text):
    # Accept any key=value token inside the banner (the real banner embeds
    # value knobs like " cap=1200" mid-line; the old on|off-only token run
    # stopped there and silently dropped every knob printed after it), then
    # verify only the on/off pairs.
    tokens = parse_banner_tokens(text)
    if tokens is None:
        return None
    return {k: v == "on" for k, v in tokens.items() if v in ("on", "off")}


def verify(log_path, env_string):
    text = open(log_path, errors="replace").read()
    banner = parse_banner(text)
    if banner is None:
        print(f"KNOB-VERIFY FAIL: no [Knobs] banner in {log_path}")
        return 1
    exp = expected_states(env_string)
    bad = [(k, exp[k], banner.get(k))
           for k in exp if k in banner and banner[k] != exp[k]]
    if bad:
        for k, e, g in bad:
            print(f"KNOB-VERIFY FAIL: {k} expected {'on' if e else 'off'}, "
                  f"log says {'on' if g else 'off'}")
        return 1
    tokens = parse_banner_tokens(text)
    value_exp = expected_values(env_string)
    value_keys = requested_value_keys(env_string)
    value_bad = []
    for k in value_exp:
        if k not in value_keys and k not in tokens:
            continue
        if tokens.get(k) != value_exp[k]:
            value_bad.append((k, value_exp[k], tokens.get(k)))
    if value_bad:
        for k, e, g in value_bad:
            print(f"KNOB-VERIFY FAIL: {k} expected {e}, "
                  f"log says {g if g is not None else '<missing>'}")
        return 1
    print(f"knob-verify ok ({log_path})")
    return 0


def verify_expect(log_path, expect_string):
    try:
        expected = parse_expectations(expect_string)
    except ValueError as exc:
        print(f"EXPECT-VERIFY FAIL: {exc}")
        return 1
    text = open(log_path, errors="replace").read()
    tokens = parse_banner_tokens(text)
    if tokens is None:
        print(f"EXPECT-VERIFY FAIL: no [Knobs] banner in {log_path}")
        return 1
    bad = [(k, v, tokens.get(k)) for k, v in expected.items()
           if tokens.get(k) != v]
    if bad:
        for k, expected_value, got_value in bad:
            print(f"EXPECT-VERIFY FAIL: {k} expected {expected_value}, "
                  f"log says {got_value if got_value is not None else '<missing>'}")
        return 1
    print(f"expect-verify ok ({log_path})")
    return 0


def verify_build_stamp(log_path, expected_hash_prefix):
    text = open(log_path, errors="replace").read()
    stamp = parse_build_stamp(text)
    if stamp is None:
        print(f"BUILD-VERIFY FAIL: no [BUILD] stamp in {log_path}")
        return 1
    if not expected_hash_prefix:
        print(f"BUILD-VERIFY FAIL: empty expected hash prefix")
        return 1
    if stamp != expected_hash_prefix and not stamp.startswith(expected_hash_prefix + "-"):
        print(f"BUILD-VERIFY FAIL: expected {expected_hash_prefix}, "
              f"log says {stamp}")
        return 1
    print(f"build-verify ok ({log_path})")
    return 0


def self_test():
    banner = parse_banner(
        "noise [Knobs] reassign=on frozen_sched=off delay_aware=on "
        "planner_delay=off rot_rank=on fw_cap=on fork_planner=on "
        "fork_exec=on more noise")
    assert banner["reassign"] and not banner["frozen_sched"]
    assert not banner["planner_delay"] and banner["rot_rank"]

    # Code defaults: empty env => opt-ins OFF, opt-outs ON.
    # delay_aware became opt-in after the 2026-06-11 Invalid Actions
    # production incident (submission 34e1bff).
    base = expected_states("")
    assert base["reassign"] and base["fw_cap"]
    assert "fw_ms" not in expected_values("")
    assert expected_values("LORR_FW_MS=100000")["fw_ms"] == "100000"
    # A negative env value falls back to the map default, which is now -1
    # (uncapped) on every map after the FW-cap regression revert.
    assert expected_values("LORR_FW_MS=-1")["fw_ms"] == "-1"
    assert parse_banner_tokens("[Knobs] fw_cap=on fw_ms=-1")["fw_ms"] == "-1"
    assert parse_banner_tokens("[Knobs] fw_replan_cap=64")["fw_replan_cap"] == "64"
    assert expected_values("LORR_GUIDE_MS=7")["guide_ms"] == "7"
    assert expected_values("LORR_GUIDE_MS=-1")["guide_ms"] == "-1"
    assert parse_banner_tokens("[Knobs] guide_ms=7")["guide_ms"] == "7"
    assert "guide_share" not in expected_values("")
    assert expected_values("LORR_GUIDE_SHARE=80")["guide_share"] == "80"
    assert expected_values("LORR_GUIDE_SHARE=1000")["guide_share"] == "100"
    assert expected_values("LORR_GUIDE_SHARE=off")["guide_share"] == "off"
    assert parse_banner_tokens("[Knobs] guide_share=80")["guide_share"] == "80"
    assert expected_values("LORR_ALT_K=64")["alt_k"] == "64"
    assert expected_values("LORR_ALT_K=999")["alt_k"] == "128"
    assert expected_values("LORR_ALT_K=0")["alt_k"] == "16"
    assert parse_banner_tokens("[Knobs] alt_k=64")["alt_k"] == "64"
    assert expected_values("LORR_ALT_SEL=mix")["alt_sel"] == "mix"
    assert expected_values("LORR_ALT_SEL=bogus")["alt_sel"] == "fp"
    assert parse_banner_tokens("[Knobs] alt_sel=mix")["alt_sel"] == "mix"
    assert expected_values("")["anneal_eval_horizon"] == "full"
    assert expected_values(
        "LORR_ANNEAL_EVAL_HORIZON=p90")["anneal_eval_horizon"] == "p90"
    assert expected_values(
        "LORR_ANNEAL_EVAL_HORIZON=commit_mult"
    )["anneal_eval_horizon"] == "commit_mult"
    assert expected_values(
        "LORR_ANNEAL_EVAL_HORIZON=invalid"
    )["anneal_eval_horizon"] == "full"
    assert parse_banner_tokens(
        "[Knobs] anneal_eval_horizon=p90"
    )["anneal_eval_horizon"] == "p90"
    assert expected_values("")["anneal_admission"] == "p90"
    assert expected_values(
        "LORR_ANNEAL_ADMISSION=near_commit"
    )["anneal_admission"] == "near_commit"
    assert expected_values(
        "LORR_ANNEAL_ADMISSION=chain_eta"
    )["anneal_admission"] == "chain_eta"
    assert expected_values(
        "LORR_ANNEAL_ADMISSION=invalid"
    )["anneal_admission"] == "p90"
    assert parse_banner_tokens(
        "[Knobs] anneal_admission=near_commit"
    )["anneal_admission"] == "near_commit"
    assert expected_values("")["a0_probe"] == "off"
    assert expected_values("LORR_A0_PROBE=off")["a0_probe"] == "off"
    assert expected_values(
        "LORR_A0_PROBE=a0_record:120:3:9:0123456789abcdef"
    )["a0_probe"] == "record"
    assert expected_values(
        "LORR_A0_PROBE=a0_inject:payload"
    )["a0_probe"] == "inject"
    assert expected_values("LORR_A0_PROBE=on")["a0_probe"] == "error"
    assert expected_values(
        "LORR_ANNEAL_ADMISSION=a0_record:legacy"
    )["a0_probe"] == "error"
    assert parse_banner_tokens(
        "[Knobs] a0_probe=inject"
    )["a0_probe"] == "inject"
    assert expected_values("LORR_LNS_PRIO=step")["lns_prio"] == "step"
    assert expected_values("LORR_LNS_PRIO=stuck")["lns_prio"] == "stuck"
    assert expected_values("LORR_LNS_PRIO=boost")["lns_prio"] == "stuck"
    assert expected_values("LORR_LNS_PRIO=bogus")["lns_prio"] == "static"
    assert parse_banner_tokens("[Knobs] lns_prio=stuck")["lns_prio"] == "stuck"
    # [MapConfig] banner merge (repair-plan Phase 1): fresh keys such as
    # guidance_mode land, but the [Knobs] "guidance" token (ENV INTENT) is
    # never clobbered by MapConfig's applied-state token of the same name.
    merged = parse_banner_tokens(
        "[Knobs] guidance=on\n"
        "[MapConfig] room guidance=off guidance_mode=local")
    assert merged["guidance"] == "on"
    assert merged["guidance_mode"] == "local"
    # Room reseed knob (repair-plan §4.6): opt-in, default OFF, verified
    # strictly when an arm sets the env either way.
    assert not expected_states("")["portal_reseed"]
    assert expected_states("LORR_PORTAL_RESEED=on")["portal_reseed"]
    assert not expected_states("LORR_PORTAL_RESEED=off")["portal_reseed"]
    assert parse_banner_tokens("[Knobs] portal_reseed=on")["portal_reseed"] == "on"
    assert parse_banner_tokens(
        "[MapConfig] room guidance=off guidance_mode=local"
    )["guidance_mode"] == "local"
    assert not base["delay_aware"]
    assert not base["frozen_sched"] and not base["planner_delay"]
    assert "rot_rank" not in base
    assert expected_states("LORR_ROT_RANK=on")["rot_rank"]
    assert not expected_states("LORR_ROT_RANK=off")["rot_rank"]
    assert not base["fw_multistart"]
    assert not base["fw_noprice"]
    assert expected_states("LORR_FW_NOPRICE=on")["fw_noprice"]
    assert not expected_states("LORR_FW_NOPRICE=off")["fw_noprice"]
    assert parse_banner("[Knobs] fw_noprice=on")["fw_noprice"] is True
    assert expected_states("LORR_FW_MULTISTART=on")["fw_multistart"]
    assert not expected_states("LORR_FW_MULTISTART=off")["fw_multistart"]
    assert parse_banner("[Knobs] fw_multistart=on")["fw_multistart"] is True
    assert not base["epibt"] and not base["epibt_age"]
    assert "guide_par" not in base
    assert not base["skip_idle_guide"]
    assert not base["stale_guide_bypass"]
    assert base["fork_planner"] and base["fork_exec"]
    assert not base["rovnou"]
    assert not base["rovnou_slow"]
    assert not base["rovnou_mid"]
    assert not base["rovnou_fast"]
    assert not base["rovnou_exec"]
    assert not base["rovnou_window"]
    assert not base["ori_h"]
    assert not base["rovnou_deadline"]
    assert expected_states("LORR_ROVNOU=on")["rovnou"]
    assert expected_states("LORR_ROVNOU_SLOW=on")["rovnou_slow"]
    assert expected_states("LORR_ROVNOU_MID=on")["rovnou_mid"]
    assert expected_states("LORR_ROVNOU_FAST=on")["rovnou_fast"]
    assert expected_states("LORR_ROVNOU_EXEC=on")["rovnou_exec"]
    assert expected_states("LORR_ROVNOU_WINDOW=on")["rovnou_window"]
    assert expected_states("LORR_ROVNOU_ORI_H=on")["ori_h"]
    assert not base["path_score"]
    assert expected_states("LORR_ROVNOU_PATH_SCORE=on")["path_score"]
    assert not base["atlas_tax"]
    assert expected_states("LORR_ATLAS_TAX=on")["atlas_tax"]
    assert expected_states("LORR_ROVNOU_DEADLINE=on")["rovnou_deadline"]
    assert parse_banner("[Knobs] rovnou=on rovnou_fast=off")["rovnou"] is True
    assert parse_banner("[Knobs] rovnou=on rovnou_fast=off")["rovnou_fast"] is False
    assert expected_values("LORR_ROVNOU_KSTAR_INIT=1200")["rovnou_kstar_init"] == "1200"
    assert expected_values("LORR_ROVNOU_PUSH_BOUND=3000")["rovnou_push_bound"] == "3000"
    assert expected_values("LORR_ROVNOU_STAGED_DEPTH=4")["rovnou_staged_depth"] == "4"
    assert expected_values("LORR_ROVNOU_BURST_THREADS=24")["rovnou_burst_threads"] == "24"
    assert expected_values("LORR_ROVNOU_FLOW_THREADS=8")["rovnou_flow_threads"] == "8"
    assert expected_values("LORR_ROVNOU_DEADLINE_UNITS_PER_MS=5000")[
        "rovnou_deadline_units_per_ms"] == "5000"
    assert expected_values("LORR_ROVNOU_FLOW_BATCH=128")[
        "rovnou_flow_batch"] == "128"
    assert expected_values("LORR_ATLAS_TAX_EVERY=10")["atlas_tax_every"] == "10"

    exp = expected_states("LORR_FROZEN_SCHED=on LORR_PLANNER_DELAY=on")
    assert exp["frozen_sched"] and exp["planner_delay"]

    exp2 = expected_states("LORR_PLANNER=default LORR_EXEC=default")
    assert not exp2["fork_planner"] and not exp2["fork_exec"]
    assert exp2["reassign"]

    exp3 = expected_states("LORR_DELAY_AWARE=on LORR_REASSIGN=off")
    assert exp3["delay_aware"] and not exp3["reassign"]

    # Safe congestion-bypass (LORR_EXEC_BYPASS): opt-in, default OFF, and a
    # SEPARATE knob from the tainted LORR_DELAY_AWARE (toggling one must not
    # move the other). Verifies the re-engineered bypass's env-intent banner.
    assert not base["exec_bypass"]
    assert expected_states("LORR_EXEC_BYPASS=on")["exec_bypass"]
    assert expected_states("LORR_EXEC_BYPASS=1")["exec_bypass"]
    assert not expected_states("LORR_EXEC_BYPASS=off")["exec_bypass"]
    sep = expected_states("LORR_EXEC_BYPASS=on")
    assert sep["exec_bypass"] and not sep["delay_aware"]  # independent knobs
    sep2 = expected_states("LORR_DELAY_AWARE=on")
    assert sep2["delay_aware"] and not sep2["exec_bypass"]
    assert parse_banner("[Knobs] exec_bypass=on")["exec_bypass"] is True

    assert not base["btpg_switch"]
    assert expected_states("LORR_BTPG_SWITCH=on")["btpg_switch"]
    assert expected_states("LORR_BTPG_SWITCH=1")["btpg_switch"]
    assert not expected_states("LORR_BTPG_SWITCH=off")["btpg_switch"]
    sep3 = expected_states("LORR_BTPG_SWITCH=on")
    assert sep3["btpg_switch"] and not sep3["exec_bypass"]
    assert parse_banner("[Knobs] btpg_switch=on")["btpg_switch"] is True

    # Orientation-aware h: opt-in, default OFF.
    assert not base["orient"]
    assert expected_states("LORR_ORIENT=on")["orient"]
    assert expected_states("LORR_ORIENT=1")["orient"]
    assert not expected_states("LORR_ORIENT=off")["orient"]
    assert parse_banner("[Knobs] orient=on")["orient"] is True

    assert expected_states("LORR_SCHED_ORIENT=on")["sched_orient"]
    assert expected_states("LORR_SCHED_ORIENT=1")["sched_orient"]
    assert not expected_states("LORR_SCHED_ORIENT=off")["sched_orient"]
    assert not expected_states("LORR_SCHED_ORIENT=0")["sched_orient"]
    assert parse_banner("[Knobs] sched_orient=on")["sched_orient"] is True

    exp4 = expected_states("LORR_EPIBT=on")
    assert exp4["epibt"] and not exp4["planner_delay"]
    assert expected_states("LORR_EPIBT=1")["epibt"]
    assert not expected_states("LORR_EPIBT=off")["epibt"]
    assert parse_banner("[Knobs] epibt=on")["epibt"] is True
    assert expected_states("LORR_EPIBT_AGE=on")["epibt_age"]
    assert not expected_states("LORR_EPIBT_AGE=off")["epibt_age"]
    assert not base["epibt_race"] and not base["race_mem_log"]
    assert expected_states("LORR_EPIBT_RACE=on")["epibt_race"]
    assert expected_states("LORR_EPIBT_RACE=1")["epibt_race"]
    assert not expected_states("LORR_EPIBT_RACE=off")["epibt_race"]
    assert expected_states("LORR_RACE_MEM_LOG=on")["race_mem_log"]
    assert not expected_states("LORR_RACE_MEM_LOG=off")["race_mem_log"]
    assert parse_banner("[Knobs] epibt_race=on race_mem_log=off epibt_race_k=3")["epibt_race"] is True
    assert expected_values("LORR_EPIBT_RACE_K=3")["epibt_race_k"] == "3"
    assert expected_values("LORR_EPIBT_RACE_K=99")["epibt_race_k"] == "64"
    assert expected_values("LORR_EPIBT_RACE_K=-1")["epibt_race_k"] == "0"
    assert expected_states("LORR_GUIDE_PAR=on")["guide_par"]
    assert not expected_states("LORR_GUIDE_PAR=off")["guide_par"]
    assert parse_banner("[Knobs] guide_par=on")["guide_par"] is True
    assert "phi" not in base
    assert expected_states("LORR_PHI=on")["phi"]
    assert not expected_states("LORR_PHI=off")["phi"]
    assert parse_banner("[Knobs] phi=on")["phi"] is True
    assert expected_states("LORR_SKIP_IDLE_GUIDE=on")["skip_idle_guide"]
    assert not expected_states("LORR_SKIP_IDLE_GUIDE=off")["skip_idle_guide"]
    assert parse_banner("[Knobs] skip_idle_guide=on")["skip_idle_guide"] is True
    assert expected_states("LORR_STALE_GUIDE_BYPASS=on")["stale_guide_bypass"]
    assert not expected_states("LORR_STALE_GUIDE_BYPASS=off")["stale_guide_bypass"]
    assert parse_banner("[Knobs] stale_guide_bypass=on")["stale_guide_bypass"] is True
    assert not base["alt_subset"]
    assert expected_states("LORR_ALT_SUBSET=on")["alt_subset"]
    assert expected_states("LORR_ALT_SUBSET=1")["alt_subset"]
    assert not expected_states("LORR_ALT_SUBSET=off")["alt_subset"]
    assert parse_banner("[Knobs] alt_subset=on")["alt_subset"] is True
    assert not base["guide_admit"] and not base["prog_log"]
    assert expected_states("LORR_GUIDE_ADMIT=stuck")["guide_admit"]
    assert not expected_states("LORR_GUIDE_ADMIT=off")["guide_admit"]
    assert "guide_admit_fill" not in expected_states("")
    assert expected_states("LORR_GUIDE_ADMIT_FILL=on")["guide_admit_fill"]
    assert not expected_states("LORR_GUIDE_ADMIT_FILL=off")["guide_admit_fill"]
    assert expected_states("LORR_GOAL_BFS=on")["goal_bfs"]
    assert not expected_states("LORR_GOAL_BFS=off")["goal_bfs"]
    assert expected_states("LORR_GOAL_BFS_PREFETCH=on")["goal_bfs_prefetch"]
    assert not expected_states("LORR_GOAL_BFS_PREFETCH=off")["goal_bfs_prefetch"]
    assert expected_states("LORR_PROG_LOG=on")["prog_log"]
    assert not expected_states("LORR_PROG_LOG=off")["prog_log"]
    assert expected_states("LORR_ANTI_OSC=on")["anti_osc"]
    assert not expected_states("LORR_ANTI_OSC=off")["anti_osc"]
    b_m1 = parse_banner("[Knobs] oracle=on alt_k=64 alt_subset=on "
                        "guide_admit=on guide_admit_fill=on goal_bfs=on "
                        "goal_bfs_prefetch=on prog_log=on anti_osc=off")
    assert b_m1["alt_subset"] is True and b_m1["guide_admit"] is True
    assert b_m1["guide_admit_fill"] is True
    assert b_m1["goal_bfs"] is True
    assert b_m1["goal_bfs_prefetch"] is True
    assert b_m1["prog_log"] is True and b_m1["anti_osc"] is False

    # EPIBT extensions: opt-in, independent of each other and of LORR_EPIBT.
    assert not base["epibt_sa"] and not base["epibt_commit1"]
    assert not base["epibt_flow_op"]
    assert not base["epibt_straight_op"]
    assert not base["epibt_dr"] and not base["epibt_jam"]
    assert not exp4["epibt_sa"] and not exp4["epibt_commit1"]
    assert not exp4["epibt_flow_op"]
    assert not exp4["epibt_straight_op"]
    assert not exp4["epibt_dr"] and not exp4["epibt_jam"]
    exp5 = expected_states("LORR_EPIBT=on LORR_EPIBT_SA=1 LORR_EPIBT_COMMIT1=on LORR_EPIBT_FLOW_OP=1 LORR_EPIBT_STRAIGHT_OP=1 LORR_EPIBT_DR=on LORR_EPIBT_JAM=1")
    assert exp5["epibt"] and exp5["epibt_sa"] and exp5["epibt_commit1"]
    assert exp5["epibt_flow_op"]
    assert exp5["epibt_straight_op"]
    assert exp5["epibt_dr"] and exp5["epibt_jam"]
    assert not expected_states("LORR_EPIBT_SA=off")["epibt_sa"]
    assert not expected_states("LORR_EPIBT_COMMIT1=off")["epibt_commit1"]
    assert not expected_states("LORR_EPIBT_FLOW_OP=off")["epibt_flow_op"]
    assert not expected_states("LORR_EPIBT_STRAIGHT_OP=off")["epibt_straight_op"]
    assert not expected_states("LORR_EPIBT_DR=off")["epibt_dr"]
    assert not expected_states("LORR_EPIBT_JAM=off")["epibt_jam"]
    b2 = parse_banner("[Knobs] epibt=on epibt_sa=on epibt_commit1=on epibt_flow_op=on epibt_straight_op=on epibt_dr=on epibt_jam=off")
    assert b2["epibt_sa"] is True and b2["epibt_commit1"] is True
    assert b2["epibt_flow_op"] is True
    assert b2["epibt_straight_op"] is True
    assert b2["epibt_dr"] is True and b2["epibt_jam"] is False

    # Directed lane fields: opt-in, default OFF.
    assert expected_states("LORR_LANES=on")["lanes"]
    assert expected_states("LORR_LANES=1")["lanes"]
    assert not expected_states("LORR_LANES=off")["lanes"]
    assert parse_banner("[Knobs] lanes=on")["lanes"] is True
    # Knobs printed AFTER a value token (" cap=N") must still be verified —
    # the on|off-only regex dropped them (latent gap found registering
    # lanes; it silently exempted every epibt knob in real logs).
    b3 = parse_banner("[Knobs] oracle=on lanes=on cap=1200 epibt=off "
                      "epibt_dr=on")
    assert b3["lanes"] is True and b3["oracle"] is True
    assert b3["epibt"] is False and b3["epibt_dr"] is True

    # Restart racing: opt-in, default OFF.
    assert expected_states("LORR_RESTARTS=on")["restarts"]
    assert expected_states("LORR_RESTARTS=1")["restarts"]
    assert not expected_states("LORR_RESTARTS=off")["restarts"]
    assert parse_banner("[Knobs] restarts=on")["restarts"] is True
    # restarts is printed after the " cap=N" value token (same placement
    # class as the epibt knobs the old regex silently exempted).
    b4 = parse_banner("[Knobs] fw_cap=on cap=1200 restarts=on epibt=off")
    assert b4["restarts"] is True and b4["epibt"] is False
    assert not base["race_tput"]
    assert expected_states("LORR_RACE_TPUT=on")["race_tput"]
    assert expected_states("LORR_RACE_TPUT=1")["race_tput"]
    assert not expected_states("LORR_RACE_TPUT=off")["race_tput"]
    assert parse_banner("[Knobs] restarts=on race_tput=on")["race_tput"] is True
    assert not base["accept_log"] and not base["opgen_score_log"]
    assert not base["route_eff"] and not base["flowsum"]
    assert expected_states("LORR_ACCEPT_LOG=on")["accept_log"]
    assert not expected_states("LORR_ACCEPT_LOG=off")["accept_log"]
    assert expected_states("LORR_OPGEN_SCORE_LOG=on")["opgen_score_log"]
    assert not expected_states("LORR_OPGEN_SCORE_LOG=off")["opgen_score_log"]
    assert expected_states("LORR_ROUTE_EFF=on")["route_eff"]
    assert not expected_states("LORR_ROUTE_EFF=off")["route_eff"]
    assert expected_states("LORR_FLOWSUM=on")["flowsum"]
    assert not expected_states("LORR_FLOWSUM=off")["flowsum"]
    b_score = parse_banner("[Knobs] accept_log=on opgen_score_log=off route_eff=on flowsum=off")
    assert b_score["accept_log"] is True and b_score["opgen_score_log"] is False
    assert b_score["route_eff"] is True and b_score["flowsum"] is False
    assert not base["refine"]
    assert expected_states("LORR_REFINE=on")["refine"]
    assert expected_states("LORR_REFINE=1")["refine"]
    assert not expected_states("LORR_REFINE=off")["refine"]
    assert parse_banner("[Knobs] refine=on")["refine"] is True

    # SA acceptance inside restart racing: opt-in env override. The banner
    # prints "sa=auto" when LORR_SA is unset (MapConfig.sa_anneal applies
    # in the planner); "auto" is not an on/off token, so parse_banner
    # skips it and the unset arm stays verifiable on sa_anneal maps.
    assert not base["sa"]
    assert expected_states("LORR_SA=on")["sa"]
    assert expected_states("LORR_SA=1")["sa"]
    assert not expected_states("LORR_SA=off")["sa"]
    assert parse_banner("[Knobs] restarts=on sa=on")["sa"] is True
    assert parse_banner("[Knobs] restarts=on sa=off")["sa"] is False
    assert "sa" not in parse_banner("[Knobs] restarts=on sa=auto")
    # sa=auto must not stop token matching for knobs printed after it.
    b5 = parse_banner("[Knobs] restarts=on sa=auto epibt=off")
    assert b5["restarts"] is True and b5["epibt"] is False

    # Live congestion counter: map semantics (per-map default cong_w ships
    # 0 everywhere -> unset is skipped, explicit overrides verify).
    assert "cong" not in expected_states("")
    assert expected_states("LORR_CONG=on")["cong"]
    assert expected_states("LORR_CONG=1")["cong"]
    assert not expected_states("LORR_CONG=off")["cong"]
    assert not expected_states("LORR_CONG=0")["cong"]
    assert parse_banner("[Knobs] cong=on")["cong"] is True
    # cong is printed after the " cap=N" and "sa=auto" value tokens (the
    # placement class the old on|off-only regex silently exempted).
    b6 = parse_banner("[Knobs] fw_cap=on cap=800 restarts=on sa=auto "
                      "cong=on epibt=off")
    assert b6["cong"] is True and b6["epibt"] is False

    # Heap-greedy global task assignment: opt-in, default OFF.
    assert expected_states("LORR_GLOBAL_ASSIGN=on")["global_assign"]
    assert expected_states("LORR_GLOBAL_ASSIGN=1")["global_assign"]
    assert not expected_states("LORR_GLOBAL_ASSIGN=off")["global_assign"]
    assert not expected_states("LORR_GLOBAL_ASSIGN=0")["global_assign"]
    assert parse_banner("[Knobs] global_assign=on")["global_assign"] is True
    # global_assign is printed after the " cap=N"/"sa=auto" value tokens (the
    # placement class the old on|off-only regex silently exempted).
    b7 = parse_banner("[Knobs] fw_cap=on cap=800 sa=auto cong=on "
                      "global_assign=on epibt=off")
    assert b7["global_assign"] is True and b7["epibt"] is False

    # Production anytime-LNS: map semantics, explicit overrides verify.
    assert "lns" not in expected_states("")
    assert expected_states("LORR_LNS=on")["lns"]
    assert expected_states("LORR_LNS=1")["lns"]
    assert not expected_states("LORR_LNS=off")["lns"]
    assert not expected_states("LORR_LNS=0")["lns"]
    assert parse_banner("[Knobs] lns=on")["lns"] is True
    assert parse_banner("[Knobs] lns_pushint=on")["lns_pushint"] is True
    assert expected_states("LORR_LNS_PUSHINT=on")["lns_pushint"]
    assert not expected_states("LORR_LNS_PUSHINT=off")["lns_pushint"]
    b_lns = parse_banner("[Knobs] fw_cap=on cap=800 sa=auto global_assign=on "
                         "lns=on lns_pushint=on lns_prio=stuck epibt=off")
    assert b_lns["lns"] is True and b_lns["lns_pushint"] is True
    assert b_lns["epibt"] is False

    # GPU multi-source BFS distance backbone: opt-in, default OFF. The banner
    # prints enabled() (the ENV intent), so on/off verify strictly here; the
    # separate availability token (gpu=on/off) reports whether a device is
    # actually present and is NOT an on/off KNOB_MAP key (like cap=/sa=auto).
    assert not base["gpu_dist"]
    assert expected_states("LORR_GPU_DIST=on")["gpu_dist"]
    assert expected_states("LORR_GPU_DIST=1")["gpu_dist"]
    assert not expected_states("LORR_GPU_DIST=off")["gpu_dist"]
    assert not expected_states("LORR_GPU_DIST=0")["gpu_dist"]
    assert parse_banner("[Knobs] gpu_dist=on")["gpu_dist"] is True
    # gpu_dist is printed after value tokens (cap=/sa=auto/gpu=off); confirm
    # those do not stop token matching for it.
    b8 = parse_banner("[Knobs] fw_cap=on cap=800 sa=auto gpu=off "
                      "gpu_dist=on epibt=off")
    assert b8["gpu_dist"] is True and b8["epibt"] is False
    # The availability token (gpu=on/off) is informational and must NOT be a
    # knob key — only gpu_dist is verified.
    assert "gpu" not in [v[0] for v in KNOB_MAP.values()]

    # 2024 audit scheduler levers: all opt-in, default OFF.
    # cost_shape — "shape" semantics: on for non-"makespan" tokens only.
    assert not base["cost_shape"]
    assert expected_states("LORR_COST_SHAPE=pickup")["cost_shape"]
    assert expected_states("LORR_COST_SHAPE=pickupk")["cost_shape"]
    assert not expected_states("LORR_COST_SHAPE=makespan")["cost_shape"]
    assert not expected_states("LORR_COST_SHAPE=bogus")["cost_shape"]
    assert parse_banner("[Knobs] cost_shape=on")["cost_shape"] is True
    # percell_cap — "count" semantics: on when the numeric cap is > 0.
    assert not base["percell_cap"]
    assert expected_states("LORR_PERCELL_CAP=3")["percell_cap"]
    assert not expected_states("LORR_PERCELL_CAP=0")["percell_cap"]
    assert not expected_states("LORR_PERCELL_CAP=-1")["percell_cap"]
    assert not expected_states("LORR_PERCELL_CAP=x")["percell_cap"]
    assert parse_banner("[Knobs] percell_cap=on")["percell_cap"] is True
    # mincost_flow / steal_all — plain opt-in.
    assert not base["mincost_flow"] and not base["steal_all"]
    assert expected_states("LORR_MINCOST_FLOW=on")["mincost_flow"]
    assert expected_states("LORR_MINCOST_FLOW=1")["mincost_flow"]
    assert not expected_states("LORR_MINCOST_FLOW=off")["mincost_flow"]
    assert expected_states("LORR_STEAL_ALL=on")["steal_all"]
    assert expected_states("LORR_STEAL_ALL=1")["steal_all"]
    assert not expected_states("LORR_STEAL_ALL=off")["steal_all"]
    # All four are printed after value tokens (cap=/sa=auto); confirm the
    # regex still matches them (the placement class the old regex dropped).
    b9 = parse_banner("[Knobs] fw_cap=on cap=800 sa=auto global_assign=on "
                      "cost_shape=on percell_cap=off mincost_flow=on "
                      "steal_all=off epibt=off")
    assert b9["cost_shape"] is True and b9["percell_cap"] is False
    assert b9["mincost_flow"] is True and b9["steal_all"] is False
    assert b9["epibt"] is False
    # LORR_COST_K is a value knob, never an on/off banner key.
    assert "cost_k" not in [v[0] for v in KNOB_MAP.values()]

    # Warehouse/sortation custom-route probe: opt-in, default OFF.
    assert not base["warehouse_custom"]
    assert expected_states("LORR_WAREHOUSE_CUSTOM=on")["warehouse_custom"]
    assert expected_states("LORR_WAREHOUSE_CUSTOM=1")["warehouse_custom"]
    assert not expected_states("LORR_WAREHOUSE_CUSTOM=off")["warehouse_custom"]
    assert parse_banner("[Knobs] warehouse_custom=on")["warehouse_custom"] is True

    # Scheduler-side pickup congestion: opt-in, default OFF.
    assert not base["sched_cong"]
    assert expected_states("LORR_SCHED_CONG=on")["sched_cong"]
    assert expected_states("LORR_SCHED_CONG=1")["sched_cong"]
    assert not expected_states("LORR_SCHED_CONG=off")["sched_cong"]
    assert parse_banner("[Knobs] sched_cong=on")["sched_cong"] is True

    # Narrow pickup penalty: count semantics, default OFF.
    assert not base["narrow"]
    assert expected_states("LORR_NARROW_PENALTY=100")["narrow"]
    assert not expected_states("LORR_NARROW_PENALTY=0")["narrow"]
    assert not expected_states("LORR_NARROW_PENALTY=-1")["narrow"]
    assert not expected_states("LORR_NARROW_PENALTY=x")["narrow"]
    assert parse_banner("[Knobs] narrow=on")["narrow"] is True

    # Early-finish reservation: opt-in, default OFF.
    assert not base["early_finish"]
    assert expected_states("LORR_EARLY_FINISH=on")["early_finish"]
    assert expected_states("LORR_EARLY_FINISH=1")["early_finish"]
    assert not expected_states("LORR_EARLY_FINISH=off")["early_finish"]
    assert parse_banner("[Knobs] early_finish=on")["early_finish"] is True

    # Task urgency/age: opt-in, default OFF.
    assert not base["task_age"]
    assert expected_states("LORR_TASK_AGE=on")["task_age"]
    assert expected_states("LORR_TASK_AGE=1")["task_age"]
    assert not expected_states("LORR_TASK_AGE=off")["task_age"]
    assert parse_banner("[Knobs] task_age=on")["task_age"] is True

    # The incident pattern: arm wanted on, banner says off -> mismatch.
    assert parse_banner("[Knobs] planner_delay=off")["planner_delay"] is False
    assert expected_states("LORR_PLANNER_DELAY=on")["planner_delay"] is True
    base_map = expected_states("")
    assert "lanes" not in base_map  # map-dependent default: skipped when unset
    assert expected_states("LORR_LANES=on")["lanes"] is True
    assert expected_states("LORR_LANES=off")["lanes"] is False
    assert parse_expectations("lns=on,wlns_lacam=on") == {
        "lns": "on",
        "wlns_lacam": "on",
    }
    expect_banner = "[BUILD] stamp=abc123-20260707T000000Z\n[Knobs] lns=on cap=1200"
    assert parse_build_stamp(expect_banner) == "abc123-20260707T000000Z"
    assert parse_banner_tokens(expect_banner)["cap"] == "1200"
    print("verify_knobs self-test: ok")


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--self-test":
        self_test()
    elif len(sys.argv) == 4 and sys.argv[1] == "--expect":
        sys.exit(verify_expect(sys.argv[2], sys.argv[3]))
    elif len(sys.argv) == 4 and sys.argv[1] == "--build-stamp":
        sys.exit(verify_build_stamp(sys.argv[2], sys.argv[3]))
    elif len(sys.argv) == 3:
        sys.exit(verify(sys.argv[1], sys.argv[2]))
    else:
        raise SystemExit(__doc__)
