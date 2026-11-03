#!/usr/bin/env python3
"""Source-level contract for the a36-packv4 eleven-cell counted pack."""

from __future__ import annotations

import re
import subprocess
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCHEDULER = ROOT / "src" / "TaskScheduler.cpp"
PLANNER = ROOT / "src" / "MAPFPlanner.cpp"
SHARED_ENV = ROOT / "inc" / "SharedEnv.h"
COMPETITION_SYSTEM = ROOT / "src" / "CompetitionSystem.cpp"
DEFAULT_SCHEDULER = ROOT / "default_planner" / "scheduler.cpp"
BASE = "ed7cfcdac4b6be4a76f2ad118ac2257d78b35cbc"


def extract_function(source: str, signature: str) -> str:
    start = source.find(signature)
    if start < 0:
        raise AssertionError(f"missing function signature: {signature}")
    brace = source.find("{", start)
    if brace < 0:
        raise AssertionError(f"missing function body: {signature}")
    depth = 0
    for index in range(brace, len(source)):
        char = source[index]
        if char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return source[start : index + 1]
    raise AssertionError(f"unterminated function body: {signature}")


def round_nearest_signed(x: int, d: int) -> int:
    return (x + d // 2) // d if x >= 0 else -((-x + d // 2) // d)


def ceil_div_nonneg(a: int, b: int) -> int:
    return a // b + int(a % b != 0)


class PackV4Contract(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.scheduler = SCHEDULER.read_text()
        cls.planner = PLANNER.read_text()
        cls.shared_env = SHARED_ENV.read_text()
        cls.competition_system = COMPETITION_SYSTEM.read_text()
        cls.default_scheduler = DEFAULT_SCHEDULER.read_text()

    def test_resolved_compile_time_cells_are_on(self) -> None:
        self.assertIn("static constexpr int PACKV2_MAZE_A_FORCE_RL = 1;", self.scheduler)
        self.assertIn("static constexpr int PACKV2_BOS_W5 = 1;", self.scheduler)
        self.assertEqual(self.scheduler.count("PACKV2_MAZE_A_FORCE_RL ="), 1)
        self.assertEqual(self.scheduler.count("PACKV2_BOS_W5 ="), 1)
        self.assertNotRegex(self.scheduler, r'getenv\("PACKV2_(?:MAZE_A_FORCE_RL|BOS_W5)"')

    def test_classifier_has_all_eleven_exact_cells(self) -> None:
        classifier = extract_function(
            self.scheduler,
            "static CrownPackV2Fp crown_packv2_classify(const SharedEnvironment* env)",
        )
        required = (
            "CrownPackV2Fp fp = {ROW_UNKNOWN, ARM_FULFILL_STOCK, 0}",
            "agents == 5000 && mc >= 0 && mc < 1200",
            "ROW_FULFILL_B, ARM_FULFILL_STOCK, 20000",
            "agents == 10000 && mc >= 0 && mc < 1200",
            "ROW_FULFILL_A, ARM_FULFILL_STOCK, 30000",
            "agents == 10000 && mc >= 1200 && mx == 10",
            "ROW_FULFILL_C, ARM_FULFILL_CHAIN_HEDGE, 25000",
            "agents == 200 && mc >= 500 && mc < 2000",
            "ROW_ROOM_A, ARM_ROOM_WIDTH2, 3000",
            "agents == 200 && mc >= 2000",
            "ROW_ROOM_B, ARM_ROOM_WIDTH1_SHORTTAIL, 10000",
            "agents == 1500 && mc >= 0 && mc < 500",
            "ROW_RAND_A, ARM_RAND_ORDER, 25000",
            "mc >= 1500",
            "ROW_MAZE_A, CrownScheduler::PACKV2_MAZE_A_FORCE_RL ? ARM_MAZE_RLPOL : ARM_MAZE_TWINTUNE, 5000",
            "mc >= 0 && mc < 1500",
            "ROW_MAZE_B, ARM_MAZE_TWINTUNE, 4000",
            "ROW_IRON, ARM_IRON_ALT_CAP025_W8, 60000",
            "ROW_ORZ, ARM_ORZ_CONWIP_K1, 40000",
            "ARM_BOS_W5 : ARM_BOS_PLAIN, 10000",
        )
        for text in required:
            self.assertIn(text, classifier)
        self.assertNotIn("simulation_horizon", classifier)
        self.assertNotIn("horizon ==", classifier)
        self.assertEqual(classifier.count("mx =="), 1)
        self.assertTrue(classifier.rstrip().endswith("return fp;\n}"))

    def test_no_diag_gate_concede_or_value_encoding_remains(self) -> None:
        for source in (self.scheduler, self.planner):
            self.assertNotIn("crown_diag15", source)
            self.assertNotIn("CROWN_FP_DIAG15", source)
            self.assertNotIn("latched_concede", source)
        self.assertNotIn("ARM_CONCEDE", self.scheduler)
        self.assertNotIn("PRED_TRUE", self.scheduler)
        self.assertNotIn("PRED_FALSE", self.scheduler)
        self.assertNotIn("maxDelay", extract_function(
            self.scheduler,
            "static CrownPackV2Fp crown_packv2_classify(const SharedEnvironment* env)",
        ))

    def test_mapf_planner_is_always_live(self) -> None:
        planner_init = extract_function(
            self.planner, "void MAPFPlanner::initialize(int preprocess_time_limit)"
        )
        planner_plan = extract_function(
            self.planner, "void MAPFPlanner::plan(int time_limit, Plan & plan)"
        )
        self.assertIn("DefaultPlanner::initialize(limit, env);", planner_init)
        self.assertIn("DefaultPlanner::plan(limit, plan.actions, env,min_plan_steps);", planner_plan)
        self.assertNotIn("Action::W", planner_plan)
        self.assertNotIn("return;\n    }", planner_plan)

    def test_fulfill_c_uses_hedge_and_a_b_use_stock(self) -> None:
        init = extract_function(
            self.scheduler, "void TaskScheduler::initialize(int preprocess_time_limit)"
        )
        plan = extract_function(
            self.scheduler,
            "void TaskScheduler::plan(int time_limit, std::vector<int>& proposed_schedule)",
        )
        self.assertIn("Diag17Fulfill::reset();", init)
        self.assertIn("g_packv2_fp.arm == ARM_FULFILL_CHAIN_HEDGE", init)
        self.assertIn("g_packv2_fp.arm == ARM_FULFILL_CHAIN_HEDGE", plan)
        self.assertIn(
            "Diag17Fulfill::plan(limit, proposed_schedule, env, g_packv2_fp.horizon);",
            plan,
        )
        self.assertIn("g_packv2_fp.arm == ARM_FULFILL_STOCK", plan)
        self.assertNotIn("StockPlus::sp_prewarm", init)
        self.assertNotIn("StockPlus::sp_plan", plan)
        self.assertNotIn("StockPlus::sp_oracle_full", plan)
        self.assertIn("DefaultPlanner::schedule_plan(limit, proposed_schedule, env);", plan)
        self.assertIn("time_limit / 2", plan)
        self.assertNotIn("time_limit / 8", plan)
        self.assertEqual(plan.count("Diag17Fulfill::plan("), 1)

    def test_maze_a_forces_gen03_and_flag_off_selects_twintune(self) -> None:
        init = extract_function(
            self.scheduler, "void TaskScheduler::initialize(int preprocess_time_limit)"
        )
        self.assertRegex(
            init,
            r"g_packv2_fp\.row == ROW_MAZE_A && CrownScheduler::PACKV2_MAZE_A_FORCE_RL",
        )
        self.assertIn("CrownScheduler::tt_chosen = CrownScheduler::TT_CROWN;", init)
        self.assertIn("CrownScheduler::tt_force_order = 0;", init)
        self.assertIn("CrownScheduler::tt_tune(env, preprocess_time_limit);", init)
        self.assertIn(
            "CrownScheduler::set_packv2_rlpol(CrownScheduler::PACKV2_MAZE_A_FORCE_RL != 0);",
            init,
        )
        self.assertNotIn("ARM_MAZE_ORDERCHAIN", self.scheduler)
        self.assertNotIn("force_chain_on = true", init)

    def test_gen03_rl_block_is_baked_and_used_at_every_score_site(self) -> None:
        weights_match = re.search(
            r"static const double baked_rl_weights\[33\] = \{(.*?)\};",
            self.scheduler,
            re.S,
        )
        self.assertIsNotNone(weights_match)
        weights = re.findall(r"[-+]?\d+\.\d+", weights_match.group(1))
        self.assertEqual(len(weights), 33)
        self.assertIn("static inline int64_t rl_score", self.scheduler)
        self.assertEqual(self.scheduler.count("rl_score("), 12)
        self.assertIn("return base + (int64_t)std::llround(16.0 * residual);", self.scheduler)
        self.assertIn("static void set_packv2_rlpol(bool active)", self.scheduler)
        self.assertIn("if (rl_on && rl_nonzero) earlyexit_on = false;", self.scheduler)

    def test_bos_w5_is_exact_scoped_and_flagged(self) -> None:
        init = extract_function(
            self.scheduler, "static void crown_initialize(SharedEnvironment* env)"
        )
        self.assertIn(
            "rows == 256 && cols == 256 && env->num_of_agents == 2000", init
        )
        self.assertIn(
            "deadhead_w = PACKV2_BOS_W5 ? 5 : 1;",
            init,
        )
        self.assertNotIn("DIAG15_BOS_DEADHEAD_W", self.scheduler)
        self.assertNotIn("CROWN_DIAG15_BOS", self.scheduler)

    def test_iron_keeps_exact_diag14_arm(self) -> None:
        init = extract_function(
            self.scheduler, "static void crown_initialize(SharedEnvironment* env)"
        )
        self.assertRegex(
            init,
            r"rows == 1912 && cols == 1800 && env->num_of_agents == 10000\)\s*\{ cap_frac = 0\.25; cap_on = true; \}",
        )
        self.assertRegex(
            init,
            r"rows == 1912 && cols == 1800 && env->num_of_agents == 10000\) \{\s*deadhead_w = 8;",
        )

    def test_rand_order_uses_init_readable_communication_band(self) -> None:
        init = extract_function(
            self.scheduler, "static void crown_initialize(SharedEnvironment* env)"
        )
        exact = (
            "rows == 64 && cols == 64 && env->num_of_agents == 1500 && "
            "env->min_planner_communication_time >= 0 && env->min_planner_communication_time < 500"
        )
        self.assertIn(exact, init)
        self.assertNotIn("env->max_counter == 5", init)

    def test_room_width_is_exact_fingerprint_routed(self) -> None:
        init = extract_function(
            self.scheduler, "static void crown_initialize(SharedEnvironment* env)"
        )
        self.assertIn(
            "rows == 64 && cols == 64 && env->num_of_agents == 200 && env->min_planner_communication_time >= 2000",
            init,
        )
        self.assertIn("room_batchw = 1;", init)
        lazy = extract_function(self.scheduler, "static void room_lazy_init(SharedEnvironment* env)")
        self.assertNotIn("room_win_ticks >= 20", lazy)

    def test_orz_conwip_k1_is_exact_fingerprint_routed(self) -> None:
        init = extract_function(
            self.scheduler, "static void crown_initialize(SharedEnvironment* env)"
        )
        self.assertIn(
            "env->rows == 656 && env->cols == 1491 && env->num_of_agents == 4000",
            init,
        )
        self.assertIn("conwip_k = 1.0;", init)

    def test_pack_receipt_is_single_line_and_called_for_every_cell(self) -> None:
        receipt = extract_function(
            self.scheduler,
            "static void crown_packv2_receipt(const SharedEnvironment* env)",
        )
        self.assertIn("[CROWN_PACKV4]", receipt)
        self.assertIn("row=%s arm=%s", receipt)
        self.assertIn("mx=%d horizon=%d mc=%d agents=%d rows=%d cols=%d deadheadW=%ld", receipt)
        self.assertIn("lambda=%lld hedge=%s greedyShort=%d", receipt)
        for line in receipt.splitlines():
            if "[CROWN_PACKV4]" in line:
                self.assertIn(r'\n"', line)
                self.assertEqual(line.count('"') % 2, 0)
        init = extract_function(
            self.scheduler, "void TaskScheduler::initialize(int preprocess_time_limit)"
        )
        self.assertEqual(init.count("crown_packv2_receipt(env);"), 2)


    def test_stock_headers_have_no_custom_horizon_metadata(self) -> None:
        self.assertNotIn("simulation_horizon", self.shared_env)
        self.assertNotIn("simulation_horizon", self.competition_system)
        self.assertNotIn("simulation_horizon", self.scheduler)

    def test_fulfill_c_predicate_cannot_fire_on_a_or_b(self) -> None:
        classifier = extract_function(
            self.scheduler,
            "static CrownPackV2Fp crown_packv2_classify(const SharedEnvironment* env)",
        )
        self.assertEqual(classifier.count("ARM_FULFILL_CHAIN_HEDGE"), 1)
        self.assertRegex(
            classifier,
            r"agents == 10000 && mc >= 1200 && mx == 10\)\s*return \{ROW_FULFILL_C, ARM_FULFILL_CHAIN_HEDGE, 25000\};",
        )
        self.assertRegex(
            classifier,
            r"agents == 5000 && mc >= 0 && mc < 1200\)\s*return \{ROW_FULFILL_B, ARM_FULFILL_STOCK, 20000\};",
        )
        self.assertRegex(
            classifier,
            r"agents == 10000 && mc >= 0 && mc < 1200\)\s*return \{ROW_FULFILL_A, ARM_FULFILL_STOCK, 30000\};",
        )

    def test_hedge_uses_real_system_clock(self) -> None:
        plan = extract_function(
            self.scheduler,
            "static void plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env, int horizon)",
        )
        self.assertIn("const int now = env->system_timestep;", plan)
        self.assertIn("compute_term(task, base_cost, now, horizon, env->max_counter)", plan)
        self.assertEqual(plan.count("env->system_timestep"), 1)
        self.assertNotIn("env->curr_timestep", plan)

    def test_hedge_progress_age_and_horizon_terms_match_diag17(self) -> None:
        term = extract_function(
            self.scheduler,
            "static Diag17Term compute_term(const Task& task, int64_t base_cost, int curr_timestep, int horizon, int max_counter)",
        )
        required = (
            "completed_stops = task.idx_next_loc",
            "remaining_stops = total_stops - completed_stops",
            "age_ticks = std::max(0, curr_timestep - task.t_revealed)",
            "remaining_ticks = std::max<int64_t>(0, horizon - curr_timestep)",
            "need_ticks = remaining_stops * est_leg_ticks",
            "out.can_finish = need_ticks <= remaining_ticks",
            "out.progress_q = -penalty_q",
            "completed_stops * 8 * out.horizon_factor_q / 4",
            "std::min<int64_t>(DIAG17_AGE_CAP_Q",
        )
        for text in required:
            self.assertIn(text, term)
        self.assertRegex(term, r"total_stops\s*<\s*2")
        self.assertRegex(term, r"std::clamp(?:<int64_t>)?\([^;]+,\s*4LL,\s*8LL\)")

    def test_hedge_lifecycle_is_progress_defensive(self) -> None:
        plan = extract_function(
            self.scheduler,
            "static void plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env, int horizon)",
        )
        self.assertIn("free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());", plan)
        self.assertIn("free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());", plan)
        self.assertIn("free_tasks.erase(best_task);", plan)
        self.assertNotIn("free_tasks.insert(task_it", plan)

    def test_single_baked_diag17_lambda_and_adjusted_cost_sign(self) -> None:
        self.assertIn("static constexpr int64_t DIAG17_LAMBDA = 24;", self.scheduler)
        self.assertEqual(self.scheduler.count("DIAG17_LAMBDA ="), 1)
        self.assertNotRegex(self.scheduler, r'getenv\("(?:CROWN_)?DIAG17')
        adjust = extract_function(
            self.scheduler,
            "static int64_t adjusted_cost(int64_t base_cost, const Diag17Term& term)",
        )
        self.assertIn("base_cost - DIAG17_LAMBDA * term.progress_q / 4", adjust)

    def test_hedge_receipt_literals_are_single_line(self) -> None:
        receipt = extract_function(
            self.scheduler, "static void crown_packv2_receipt(const SharedEnvironment* env)"
        )
        sample = extract_function(
            self.scheduler,
            "static void maybe_receipt_sample(const SharedEnvironment* env, const Task& task, const Diag17Term& term, int64_t base_cost, int64_t score)",
        )
        for text in (
            "horizon=%d",
            "lambda=%lld hedge=%s",
            '"ACTIVE" : "INERT"',
        ):
            self.assertIn(text, receipt)
        self.assertIn("horizonFactorQ=%lld", sample)
        self.assertIn("sample=%s t=%d", sample)
        self.assertIn("dynamic_receipt_done", sample)
        for function, marker in ((receipt, "[CROWN_PACKV4]"), (sample, "[CROWN_DIAG17]")):
            lines = [line for line in function.splitlines() if marker in line]
            self.assertEqual(len(lines), 1)
            self.assertIn(r'\n"', lines[0])
            self.assertEqual(lines[0].count('"') % 2, 0)

    def test_diag17_is_scheduler_only_and_default_sources_stay_clean(self) -> None:
        self.assertNotIn("Diag17Fulfill", self.planner)
        self.assertNotIn("DIAG17", self.planner)
        self.assertNotIn("DIAG17", self.default_scheduler)

    def test_arm_inventory_contains_only_packv2_choices(self) -> None:
        required = (
            "ARM_FULFILL_STOCK",
            "ARM_FULFILL_CHAIN_HEDGE",
            "ARM_ROOM_WIDTH2",
            "ARM_ROOM_WIDTH1_SHORTTAIL",
            "ARM_RAND_ORDER",
            "ARM_MAZE_RLPOL",
            "ARM_MAZE_TWINTUNE",
            "ARM_IRON_ALT_CAP025_W8",
            "ARM_ORZ_CONWIP_K1",
            "ARM_BOS_W5",
            "ARM_BOS_PLAIN",
        )
        for arm in required:
            self.assertIn(arm, self.scheduler)
        for removed in ("ARM_FULFILL_SPP", "ARM_MAZE_ORDERCHAIN", "ARM_CONCEDE"):
            self.assertNotIn(removed, self.scheduler)

    def test_room_b_route_replaces_width1_without_touching_room_a(self) -> None:
        classifier = extract_function(
            self.scheduler,
            "static CrownPackV2Fp crown_packv2_classify(const SharedEnvironment* env)",
        )
        self.assertIn("ROW_ROOM_A, ARM_ROOM_WIDTH2, 3000", classifier)
        self.assertIn("ROW_ROOM_B, ARM_ROOM_WIDTH1_SHORTTAIL, 10000", classifier)
        self.assertNotRegex(classifier, r"\bARM_ROOM_WIDTH1\b")
        self.assertNotIn("ARM_ROOM_WIDTH2_HORIZON", self.scheduler)
        init = extract_function(
            self.scheduler, "void TaskScheduler::initialize(int preprocess_time_limit)"
        )
        self.assertIn("g_packv2_fp.arm == ARM_ROOM_WIDTH1_SHORTTAIL", init)
        self.assertIn("CrownScheduler::b2_configure(env, CrownScheduler::B2_MODE_ROOM_SHORT);", init)
        self.assertNotIn("B2_MODE_ROOM_HORIZON", self.scheduler)

    def test_room_b_exact_integer_helpers_and_golden_vectors(self) -> None:
        helper = extract_function(
            self.scheduler, "static int64_t b2_round_nearest_signed(int64_t x, int64_t d)"
        )
        ceil = extract_function(
            self.scheduler, "static int64_t b2_ceil_div_nonneg(int64_t a, int64_t b)"
        )
        sat_add = extract_function(
            self.scheduler, "static int64_t b2_sat_add(int64_t a, int64_t b)"
        )
        sat_mul = extract_function(
            self.scheduler, "static int64_t b2_sat_mul(int64_t a, int64_t b)"
        )
        self.assertIn("x + d / 2", helper)
        self.assertIn("-((-x + d / 2) / d)", helper)
        self.assertIn("a / b + (a % b != 0)", ceil)
        self.assertIn("B2_SAT", sat_add)
        self.assertIn("B2_SAT", sat_mul)
        self.assertEqual(
            [round_nearest_signed(x, 4) for x in (0, 1, 2, 3, -1, -2, -3)],
            [0, 0, 1, 1, 0, -1, -1],
        )
        self.assertEqual([ceil_div_nonneg(x, 4) for x in (0, 1, 4, 5)], [0, 1, 1, 2])

    def test_room_region_substrate_is_room_b_only(self) -> None:
        build = extract_function(
            self.scheduler, "static void b2_build_room_regions(SharedEnvironment* env)"
        )
        strict = extract_function(self.scheduler, "static int b2_room_strict_region(int cell)")
        required = (
            "ROOMA_NREG = 16",
            "ROOMA_WALL_PERIOD = 16",
            "std::priority_queue",
            "region < rooma_door_owner[next]",
            "rooma_region_free[r] != 225",
            "room_regions_valid = false",
        )
        for text in required:
            self.assertIn(text, self.scheduler if text.startswith("ROOMA_") else build)
        self.assertIn(
            "row % ROOMA_WALL_PERIOD == 0 || col % ROOMA_WALL_PERIOD == 0", strict
        )
        self.assertIn(
            "4 * (row / ROOMA_WALL_PERIOD) + col / ROOMA_WALL_PERIOD", strict
        )
        for prohibited in (
            "rooma_target",
            "rooma_agent_sticky",
            "rooma_pickup_projected",
            "rooma_h_",
            "b2_room_a_",
        ):
            self.assertNotIn(prohibited, self.scheduler)

    def test_room_b_work_finishability_and_boundaries(self) -> None:
        work = extract_function(
            self.scheduler,
            "static B2RoomWork b2_room_work(SharedEnvironment* env, int cell, const Task& task)",
        )
        score = extract_function(self.scheduler, "static int64_t b2_room_short_score(")
        for text in (
            "ROOMB_DMAX = 16",
            "ROOMB_RAMP_SLACK = 32",
            "ROOMB_TERMINAL_SLACK = 96",
            "ROOMB_CROSS_ACTIONS = 12",
            "ROOMB_NEED_FACTOR = 2",
            "ROOMB_TERMINAL_TICKS = 2500",
            "ROOMB_TERMINAL_BASE_PEN = 384",
            "ROOMB_TERMINAL_EXTRA_CAP = 384",
            "ROOMB_FINISHABLE_BONUS_CAP = 64",
        ):
            self.assertIn(text, self.scheduler)
        self.assertIn("const int64_t invalid = b2_horizon_ticks + 1;", work)
        self.assertIn("out.work_actions = invalid", work)
        self.assertIn("task.idx_next_loc", work)
        self.assertIn("12 * crossings", work)
        self.assertIn("t < 2500 ? 2 : (t < 5000 ? 1 : 0)", score)
        self.assertIn("remaining_ticks > ROOMB_TERMINAL_TICKS", score)

    def test_room_b_rerank_fallback_and_terminal_receipts(self) -> None:
        choose = extract_function(
            self.scheduler,
            "static int b2_room_short_choose(int agent, int cell, const std::vector<std::pair<int64_t, int>>& legal",
        )
        self.assertIn("ROOMB_DMAX", choose)
        self.assertIn("terminal ? ROOMB_TERMINAL_SLACK : ROOMB_RAMP_SLACK", choose)
        self.assertIn(
            "std::make_tuple(effective, work.need_ticks, base, cand_tid[j])", choose
        )
        self.assertIn("return baseline", choose)
        self.assertIn("[B2_ROOM_SHORT] row=room-B horizon=10000 mx=10", self.scheduler)
        self.assertIn("sample=TAIL_ENTER", self.scheduler)
        self.assertIn("sample=TAIL_CLOSE", self.scheduler)
        self.assertIn("const int64_t terminal_term = total_adjust - short_term;", choose)
        self.assertIn("(long long)short_term, (long long)terminal_term", choose)
        self.assertIn("countParity=%d", self.scheduler)
        self.assertIn("total == roomb_committed_assignments", self.scheduler)
        self.assertNotIn("total >= 0 ? 1 : 0", self.scheduler)

    def test_room_b_deadline_fallback_preserves_assignment_parity(self) -> None:
        note = extract_function(self.scheduler, "static void b2_note_deadline_baseline()")
        common = extract_function(
            self.scheduler,
            "static int b2_choose_from_legal(int agent, int cell, const std::vector<std::pair<int64_t, int>>& legal",
        )
        room_b = extract_function(
            self.scheduler,
            "static int b2_room_short_choose(int agent, int cell, const std::vector<std::pair<int64_t, int>>& legal",
        )
        self.assertIn("roomb_ramp_assignments++", note)
        self.assertIn("roomb_tail_assignments++", note)
        self.assertNotIn("std::chrono::steady_clock::now() > deadline", common)
        self.assertIn(
            "if (std::chrono::steady_clock::now() > deadline) { b2_note_deadline_baseline(); return baseline; }",
            room_b,
        )

    def test_room_b_overlay_is_integrated_after_incumbent_order_and_before_assign(self) -> None:
        plan = extract_function(
            self.scheduler,
            "static void crown_plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env)",
        )
        self.assertNotIn("b2_room_disp_begin_call(env, proposed_schedule);", plan)
        self.assertNotIn("b2_bos_", plan)
        self.assertIn("b2_choose_from_legal", plan)
        self.assertIn("b2_after_assign(agent, j, cand_cell, cand_last", plan)
        self.assertIn("b2_finalize_call(env);", plan)

    def test_room_b_baked_arm_ignores_mechanism_environment_dials(self) -> None:
        configure = extract_function(
            self.scheduler, "static void b2_configure(SharedEnvironment* env, int mode)"
        )
        init = extract_function(
            self.scheduler, "void TaskScheduler::initialize(int preprocess_time_limit)"
        )
        self.assertIn("room_batchw = 1;", configure)
        self.assertIn("deadhead_w = 1;", configure)
        self.assertNotIn("room_batchw = 2;", configure)
        self.assertNotIn("deadhead_w = 5;", configure)
        guard = (
            "CrownPackV4RoomEnvGuard baked_room_b_env("
            "g_packv2_fp.arm == ARM_ROOM_WIDTH1_SHORTTAIL);"
        )
        self.assertIn(guard, init)
        self.assertLess(init.index(guard), init.index("CrownScheduler::crown_initialize(env);"))
        self.assertIn('name.rfind("CROWN_", 0) == 0', self.scheduler)
        self.assertIn("unsetenv(kv.first.c_str());", self.scheduler)
        self.assertIn("setenv(kv.first.c_str(), kv.second.c_str(), 1);", self.scheduler)
        self.assertNotRegex(self.scheduler, r'getenv\("(?:CROWN_)?B2_')
        self.assertNotRegex(self.scheduler, r'getenv\("(?:CROWN_)?BUNDLE2')

    def test_room_b_reset_and_source_prohibitions(self) -> None:
        reset = extract_function(self.scheduler, "static void b2_reset()")
        configure = extract_function(
            self.scheduler, "static void b2_configure(SharedEnvironment* env, int mode)"
        )
        classifier = extract_function(
            self.scheduler,
            "static CrownPackV2Fp crown_packv2_classify(const SharedEnvironment* env)",
        )
        init = extract_function(
            self.scheduler, "void TaskScheduler::initialize(int preprocess_time_limit)"
        )
        for text in (
            "rooma_cell_region.clear()",
            "rooma_door_owner.clear()",
            "room_regions_valid = false",
        ):
            self.assertIn(text, reset)
        self.assertLess(init.index("b2_reset();"), init.index("crown_packv2_classify(env)"))
        self.assertNotIn("inDelay", configure)
        self.assertNotIn("maxDelay", classifier)
        self.assertNotIn("minDelay", classifier)
        self.assertNotIn("CROWN_BUNDLE2", self.scheduler)
        self.assertNotIn("BUNDLE2", self.default_scheduler)
        self.assertNotIn("ARM_CONCEDE", self.scheduler)
        self.assertNotIn("PRED_TRUE", self.scheduler)
        self.assertNotIn("PRED_FALSE", self.scheduler)

    def test_room_b_middle_phase_is_exact_width1(self) -> None:
        choose = extract_function(
            self.scheduler,
            "static int b2_room_short_choose(int agent, int cell, const std::vector<std::pair<int64_t, int>>& legal",
        )
        self.assertIn(
            "b2_call_t >= 5000 && b2_remaining_ticks > ROOMB_TERMINAL_TICKS", choose
        )
        self.assertIn("roomb_middle_assignments++", choose)
        self.assertIn("return baseline", choose)
        self.assertIn("if (b2_call_t < 5000)", choose)
        self.assertNotIn(
            "if (b2_call_t < 2500) { roomb_ramp_assignments++", choose
        )

    def test_protected_runtime_sources_are_byte_exact_to_packv3_base(self) -> None:
        for rel in (
            "inc/SharedEnv.h",
            "src/CompetitionSystem.cpp",
            "src/TaskManager.cpp",
            "src/MAPFPlanner.cpp",
        ):
            expected = subprocess.check_output(
                ["git", "-C", str(ROOT), "show", f"{BASE}:{rel}"]
            )
            self.assertEqual((ROOT / rel).read_bytes(), expected, rel)
        diff = subprocess.run(
            ["git", "-C", str(ROOT), "diff", "--quiet", BASE, "--", "default_planner"],
            check=False,
        )
        self.assertEqual(diff.returncode, 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
